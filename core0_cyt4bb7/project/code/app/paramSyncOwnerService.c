#include "paramSyncOwnerService.h"

#include <stddef.h>
#include <string.h>

#include "crc32Ieee.h"
#include "menuParamSlots.h"
#include "paramSyncMailbox.h"

#define CORE0_PARAM_SYNC_TARGET       (0u)
#define CORE0_PARAM_SCHEMA_HASH       (0xFC40993Au)
#define CORE0_PARAM_FLASH_VERSION     (42u)
#define CORE0_PARAM_BLOB_MAGIC        (0x4D314B30u)
#define CORE0_PARAM_BLOB_BYTES        (648u)
#define CORE0_PARAM_BLOB_CRC_OFFSET   (644u)
#define CORE0_ACTIVATE_ROLLBACK_MAGIC (0xA0B20000u)
#define PARAM_STAGE_NONE              (0u)
#define PARAM_STAGE_LIBRARY           (1u)
#define PARAM_STAGE_RUNTIME           (2u)

typedef char core0ParamBlobSizeAssert[(MENU_PARAM_SLOT_BLOB_BYTES == CORE0_PARAM_BLOB_BYTES) ? 1 : -1];

typedef struct
{
    uint32_t transactionId;
    uint32_t expectedBlobCrc;
    uint16_t expectedBytes;
    uint16_t receivedBytes;
    uint8_t slot;
    uint8_t active;
    uint8_t prepared;
    uint8_t committed;
    uint8_t activated;
    uint8_t kind;
    uint8_t applied;
    uint8_t blob[CORE0_PARAM_BLOB_BYTES];
} ownerPrepareContext;

static ownerPrepareContext g_prepare;
static uint32_t g_lastRequestBoot;
static uint32_t g_lastRequestSequence;
static uint32_t g_responseSequence;
static uint32_t g_ownerBootGeneration;
static uint32_t g_lastFinishedTransaction;
static uint32_t g_lastAbortedTransaction;
static paramSyncMailboxResponse g_lastResponse;
static uint8_t g_lastResponseValid;
static uint8_t g_activationRecoveryChecked;
static uint8_t g_syncMutationLocked;
static uint8_t g_syncLockedSlot;
static uint32_t g_syncLockedTransaction;
#if defined(__ICCARM__)
__no_init uint32_t core0ParamSyncOwnerBootRetained;
__no_init uint32_t core0ParamSyncOwnerBootInverseRetained;
__no_init uint32_t core0ParamSyncActivationRollbackRetained;
__no_init uint32_t core0ParamSyncActivationRollbackInverseRetained;
#else
static uint32_t core0ParamSyncOwnerBootRetained;
static uint32_t core0ParamSyncOwnerBootInverseRetained;
static uint32_t core0ParamSyncActivationRollbackRetained;
static uint32_t core0ParamSyncActivationRollbackInverseRetained;
#endif

static uint8_t activationContext(uint8_t *oldSlot, uint8_t *newSlot)
{
    uint32_t word = core0ParamSyncActivationRollbackRetained;
    if (core0ParamSyncActivationRollbackInverseRetained != ~word ||
        (word & 0xFFFF0000u) != CORE0_ACTIVATE_ROLLBACK_MAGIC)
        return 0u;
    *oldSlot = (uint8_t) word;
    *newSlot = (uint8_t) (word >> 8);
    return (uint8_t) (*oldSlot >= 1u && *oldSlot <= MENU_PARAM_SLOT_COUNT &&
                      *newSlot >= 1u && *newSlot <= MENU_PARAM_SLOT_COUNT);
}

static void setActivationContext(uint8_t oldSlot, uint8_t newSlot)
{
    uint32_t word = CORE0_ACTIVATE_ROLLBACK_MAGIC |
                    (uint32_t) oldSlot | ((uint32_t) newSlot << 8);
    core0ParamSyncActivationRollbackRetained = word;
    core0ParamSyncActivationRollbackInverseRetained = ~word;
}

static void clearActivationContext(void)
{
    core0ParamSyncActivationRollbackRetained = 0u;
    core0ParamSyncActivationRollbackInverseRetained = UINT32_MAX;
}

static uint8_t rollbackActivation(void)
{
    uint8_t oldSlot, newSlot;
    (void) activationContext(&oldSlot, &newSlot);
    if (menuParamSlotsAbortPendingActivation() == 0u) return 0u;
    clearActivationContext();
    return 1u;
}

static uint8_t recoverActivationAfterOwnerBoot(void)
{
    if (g_activationRecoveryChecked != 0u) return 1u;
    g_activationRecoveryChecked = 1u;
    return 1u;
}

static uint16_t readU16(const uint8_t *data)
{
    return (uint16_t) (data[0] | ((uint16_t) data[1] << 8));
}

static uint32_t readU32(const uint8_t *data)
{
    return (uint32_t) data[0] |
           ((uint32_t) data[1] << 8) |
           ((uint32_t) data[2] << 16) |
           ((uint32_t) data[3] << 24);
}

static void writeU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t) value;
    data[1] = (uint8_t) (value >> 8);
}

static void writeU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t) value;
    data[1] = (uint8_t) (value >> 8);
    data[2] = (uint8_t) (value >> 16);
    data[3] = (uint8_t) (value >> 24);
}

static uint32_t getOwnerBootGeneration(void)
{
    uint32_t previous;
    if (g_ownerBootGeneration != 0u) return g_ownerBootGeneration;
    previous = core0ParamSyncOwnerBootRetained;
    if ((previous == 0u) ||
        (core0ParamSyncOwnerBootInverseRetained != ~previous)) previous = 0u;
    previous++;
    if (previous == 0u) previous = 1u;
    core0ParamSyncOwnerBootRetained = previous;
    core0ParamSyncOwnerBootInverseRetained = ~previous;
    g_ownerBootGeneration = previous;
    return g_ownerBootGeneration;
}

static void clearMutationLock(void)
{
    g_syncMutationLocked = 0u;
    g_syncLockedSlot = 0u;
    g_syncLockedTransaction = 0u;
}

static uint8_t decodeGlobalTransaction(const paramSyncMailboxRequest *request,
    uint8_t allowDefaultSlot, uint8_t *slot, uint32_t *transactionId)
{
    if (request->dataLength != 5u) return 0u;
    *slot = request->data[0];
    *transactionId = readU32(&request->data[1]);
    return (uint8_t) ((*transactionId != 0u) &&
        (*transactionId != UINT32_MAX) &&
        ((*slot >= 1u && *slot <= MENU_PARAM_SLOT_COUNT) ||
         (allowDefaultSlot != 0u && *slot == 0u)));
}

static uint8_t transactionLocked(uint8_t slot, uint32_t transactionId)
{
    return (uint8_t) (g_syncMutationLocked != 0u &&
        g_syncLockedSlot == slot &&
        g_syncLockedTransaction == transactionId);
}

static uint8_t producerBootChangeAllowed(
    const paramSyncMailboxRequest *request)
{
    menuParamRuntimeMeta runtimeMeta;
    uint8_t oldSlot, newSlot;
    uint8_t activationPending;
    uint8_t transactionPending;
    uint32_t transactionId;

    if (menuParamRuntimeGetMeta(&runtimeMeta) == 0u) return 0u;
    activationPending = (uint8_t) (activationContext(&oldSlot, &newSlot) ||
        (runtimeMeta.pending != 0u &&
         runtimeMeta.transactionId == UINT32_MAX));
    transactionPending = (uint8_t) (g_syncMutationLocked ||
        g_prepare.active || g_prepare.prepared || g_prepare.committed ||
        runtimeMeta.pending);
    if ((activationPending == 0u) && (transactionPending == 0u)) return 1u;
    if ((request->op != PARAM_SYNC_OP_FINISH &&
         request->op != PARAM_SYNC_OP_ABORT) ||
        (request->dataLength != 4u)) return 0u;

    transactionId = readU32(request->data);
    if (activationPending != 0u)
    {
        if ((transactionId != 0u) || g_prepare.active ||
            g_prepare.prepared || g_prepare.committed) return 0u;
        return 1u;
    }
    if ((g_syncMutationLocked != 0u) &&
        (transactionId != g_syncLockedTransaction)) return 0u;
    if ((g_prepare.active || g_prepare.prepared || g_prepare.committed) &&
        (transactionId != g_prepare.transactionId)) return 0u;
    if ((runtimeMeta.pending != 0u) &&
        (transactionId != runtimeMeta.transactionId)) return 0u;
    return 1u;
}

uint8_t paramSyncOwnerServiceMutationLocked(void)
{
    return (uint8_t) (g_syncMutationLocked || g_prepare.active ||
        g_prepare.prepared || g_prepare.committed ||
        menuParamSlotsHasPending());
}

static void publishResponse(const paramSyncMailboxRequest *request,
    uint8_t status, const uint8_t *data, uint16_t length, uint32_t payloadCrc)
{
    paramSyncMailboxResponse response;

    memset(&response, 0, sizeof(response));
    g_responseSequence++;
    if (g_responseSequence == 0u) g_responseSequence = 1u;
    response.producerBootGeneration = getOwnerBootGeneration();
    response.sequence = g_responseSequence;
    response.transactionId = request->transactionId;
    response.offset = request->offset;
    response.payloadCrc32 = payloadCrc;
    response.dataLength = length;
    response.op = request->op;
    response.slot = request->slot;
    response.target = request->target;
    response.status = status;
    if ((data != NULL) && (length != 0u)) memcpy(response.data, data, length);
    g_lastResponse = response;
    g_lastResponseValid = 1u;
    (void) paramSyncMailboxPublishResponse(&response);
}

static uint8_t blobValid(const uint8_t *blob, uint32_t expectedBlobCrc)
{
    uint32_t internalStored = readU32(&blob[CORE0_PARAM_BLOB_CRC_OFFSET]);
    uint32_t internalComputed = crc32IeeeCalc(blob,
        CORE0_PARAM_BLOB_CRC_OFFSET);

    return (uint8_t) ((readU32(&blob[0]) == CORE0_PARAM_BLOB_MAGIC) &&
                      (readU32(&blob[4]) == CORE0_PARAM_FLASH_VERSION) &&
                      (readU32(&blob[8]) == CORE0_PARAM_BLOB_BYTES) &&
                      (internalStored == internalComputed) &&
                      (internalStored == expectedBlobCrc));
}

static void handleReadMeta(const paramSyncMailboxRequest *request)
{
    menuParamLibraryMeta meta;
    uint8_t output[26u];
    uint8_t blob[CORE0_PARAM_BLOB_BYTES];
    uint32_t blobCrc = 0u;
    uint8_t slot;

    if (request->dataLength != 1u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    slot = request->data[0];
    memset(&meta, 0, sizeof(meta));
    if ((slot < 1u) || (slot > MENU_PARAM_SLOT_COUNT) ||
        (menuParamSlotsInspect(slot, &meta) == 0u))
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (meta.state == MENU_PARAM_SLOT_VALID)
    {
        if (menuParamSlotsRead(slot, blob, sizeof(blob)) == 0u)
        {
            publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        blobCrc = readU32(&blob[CORE0_PARAM_BLOB_CRC_OFFSET]);
    }
    memset(output, 0, sizeof(output));
    output[0] = CORE0_PARAM_SYNC_TARGET;
    output[1] = slot;
    output[2] = meta.state;
    output[3] = 0u;
    writeU32(&output[4], CORE0_PARAM_FLASH_VERSION);
    writeU32(&output[8], meta.generation);
    writeU32(&output[12], blobCrc);
    writeU32(&output[16], meta.transactionId);
    writeU32(&output[20], CORE0_PARAM_SCHEMA_HASH);
    writeU16(&output[24], CORE0_PARAM_BLOB_BYTES);
    publishResponse(request, PARAM_SYNC_STATUS_OK, output, sizeof(output), 0u);
}

static void handleReadRuntimeMeta(const paramSyncMailboxRequest *request)
{
    menuParamRuntimeMeta meta;
    uint8_t output[32u];
    uint8_t blob[CORE0_PARAM_BLOB_BYTES];

    if (request->dataLength != 0u || menuParamRuntimeGetMeta(&meta) == 0u ||
        menuParamRuntimeRead(blob, sizeof(blob)) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    memset(output, 0, sizeof(output));
    output[0] = CORE0_PARAM_SYNC_TARGET;
    output[1] = meta.valid;
    output[2] = meta.bank;
    output[3] = meta.pending;
    output[4] = menuParamRuntimeIsDirty();
    output[5] = meta.sourceSlot;
    output[6] = meta.diagnosticFlags;
    writeU32(&output[8], CORE0_PARAM_FLASH_VERSION);
    writeU32(&output[12], meta.generation);
    writeU32(&output[16], readU32(&blob[CORE0_PARAM_BLOB_CRC_OFFSET]));
    writeU32(&output[20], meta.transactionId);
    writeU32(&output[24], CORE0_PARAM_SCHEMA_HASH);
    writeU16(&output[28], CORE0_PARAM_BLOB_BYTES);
    publishResponse(request, PARAM_SYNC_STATUS_OK, output, sizeof(output), 0u);
}

static void handleReadRuntimeChunk(const paramSyncMailboxRequest *request)
{
    uint8_t blob[CORE0_PARAM_BLOB_BYTES];
    uint8_t output[PARAM_SYNC_MAILBOX_DATA_MAX];
    uint16_t offset;
    uint16_t length;

    if (request->dataLength != 4u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    offset = readU16(&request->data[0]);
    length = readU16(&request->data[2]);
    if (length == 0u || length > (PARAM_SYNC_MAILBOX_DATA_MAX - 4u) ||
        (uint32_t) offset + length > sizeof(blob) ||
        menuParamRuntimeRead(blob, sizeof(blob)) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    writeU16(&output[0], offset);
    writeU16(&output[2], sizeof(blob));
    memcpy(&output[4], &blob[offset], length);
    publishResponse(request, PARAM_SYNC_STATUS_OK, output,
        (uint16_t) (4u + length),
        readU32(&blob[CORE0_PARAM_BLOB_CRC_OFFSET]));
}

static void handleReadChunk(const paramSyncMailboxRequest *request)
{
    uint8_t blob[CORE0_PARAM_BLOB_BYTES];
    uint8_t output[PARAM_SYNC_MAILBOX_DATA_MAX];
    menuParamSlotMeta meta;
    uint16_t offset;
    uint16_t length;
    uint8_t slot;

    if (request->dataLength != 5u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    slot = request->data[0];
    offset = readU16(&request->data[1]);
    length = readU16(&request->data[3]);
    if ((slot < 1u) || (slot > MENU_PARAM_SLOT_COUNT) || (length == 0u) ||
        (length > (PARAM_SYNC_MAILBOX_DATA_MAX - 5u)) ||
        ((uint32_t) offset + length > CORE0_PARAM_BLOB_BYTES) ||
        (menuParamSlotsGetMeta(slot, &meta) == 0u) || (meta.valid == 0u) ||
        (menuParamSlotsRead(slot, blob, sizeof(blob)) == 0u))
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    output[0] = slot;
    writeU16(&output[1], offset);
    writeU16(&output[3], CORE0_PARAM_BLOB_BYTES);
    memcpy(&output[5], &blob[offset], length);
    publishResponse(request, PARAM_SYNC_STATUS_OK, output,
        (uint16_t) (length + 5u), readU32(&blob[CORE0_PARAM_BLOB_BYTES - 4u]));
}

static void clearPrepare(void)
{
    memset(&g_prepare, 0, sizeof(g_prepare));
}

static uint8_t abortPrepare(uint32_t transactionId)
{
    if (g_prepare.active == 0u) return 0u;
    if ((transactionId != 0u) &&
        (transactionId != g_prepare.transactionId)) return 0u;
    if ((g_prepare.prepared != 0u) &&
        (menuParamSlotsAbort(g_prepare.transactionId) == 0u)) return 0u;
    g_lastAbortedTransaction = g_prepare.transactionId;
    clearPrepare();
    return 1u;
}

static void handlePrepareLibraryFromLive(
    const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    uint32_t blobCrc;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_prepare.active != 0u)
    {
        publishResponse(request, (g_prepare.kind == PARAM_STAGE_LIBRARY &&
            g_prepare.slot == slot &&
            g_prepare.transactionId == transactionId) ? PARAM_SYNC_STATUS_OK :
            PARAM_SYNC_STATUS_BUSY, NULL, 0u, g_prepare.expectedBlobCrc);
        return;
    }
    blobCrc = menuParamCurrentBlobCrc();
    if (menuParamSlotsPrepareCurrent(slot, transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearPrepare();
    g_prepare.slot = slot;
    g_prepare.transactionId = transactionId;
    g_prepare.expectedBlobCrc = blobCrc;
    g_prepare.expectedBytes = CORE0_PARAM_BLOB_BYTES;
    g_prepare.receivedBytes = CORE0_PARAM_BLOB_BYTES;
    g_prepare.active = 1u;
    g_prepare.prepared = 1u;
    g_prepare.kind = PARAM_STAGE_LIBRARY;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, blobCrc);
}

static void handlePrepareRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    uint8_t ok;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        slot == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_prepare.active != 0u)
    {
        publishResponse(request, (g_prepare.kind == PARAM_STAGE_RUNTIME &&
            g_prepare.slot == slot &&
            g_prepare.transactionId == transactionId) ? PARAM_SYNC_STATUS_OK :
            PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    ok = menuParamRuntimePrepareFromSlot(slot, transactionId);
    if (ok == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearPrepare();
    g_prepare.slot = slot;
    g_prepare.transactionId = transactionId;
    g_prepare.active = 1u;
    g_prepare.prepared = 1u;
    g_prepare.kind = PARAM_STAGE_RUNTIME;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleCommitRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        g_prepare.active == 0u || g_prepare.prepared == 0u ||
        g_prepare.kind != PARAM_STAGE_RUNTIME || g_prepare.slot != slot ||
        g_prepare.transactionId != transactionId)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_prepare.committed == 0u &&
        menuParamRuntimeCommit(transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_prepare.committed = 1u;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleApplyRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        g_prepare.active == 0u || g_prepare.committed == 0u ||
        g_prepare.kind != PARAM_STAGE_RUNTIME || g_prepare.slot != slot ||
        g_prepare.transactionId != transactionId)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_prepare.applied == 0u &&
        menuParamRuntimeApplyPrepared(transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_prepare.applied = 1u;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareBegin(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;

    if (request->dataLength != 19u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    slot = request->data[0];
    transactionId = readU32(&request->data[1]);
    if ((slot < 1u) || (slot > MENU_PARAM_SLOT_COUNT) ||
        (transactionId == 0u) || (transactionId == UINT32_MAX) ||
        (readU32(&request->data[5]) != CORE0_PARAM_FLASH_VERSION) ||
        (readU32(&request->data[9]) != CORE0_PARAM_SCHEMA_HASH) ||
        (readU16(&request->data[17]) != CORE0_PARAM_BLOB_BYTES))
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if ((g_prepare.active != 0u) && (slot == g_prepare.slot) &&
        (transactionId == g_prepare.transactionId) &&
        (readU32(&request->data[13]) == g_prepare.expectedBlobCrc) &&
        (readU16(&request->data[17]) == g_prepare.expectedBytes))
    {
        publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((g_prepare.active != 0u) && abortPrepare(g_prepare.transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearPrepare();
    g_prepare.slot = slot;
    g_prepare.transactionId = transactionId;
    g_prepare.expectedBlobCrc = readU32(&request->data[13]);
    g_prepare.expectedBytes = CORE0_PARAM_BLOB_BYTES;
    g_prepare.active = 1u;
    g_prepare.kind = PARAM_STAGE_LIBRARY;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareChunk(const paramSyncMailboxRequest *request)
{
    uint16_t offset;
    uint16_t length;

    if ((g_prepare.active == 0u) || (request->dataLength < 5u))
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    offset = readU16(&request->data[1]);
    length = readU16(&request->data[3]);
    if ((request->data[0] == g_prepare.slot) &&
        ((uint32_t) offset + length <= g_prepare.receivedBytes) &&
        (length == (uint16_t) (request->dataLength - 5u)) &&
        (memcmp(&g_prepare.blob[offset], &request->data[5], length) == 0))
    {
        publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((request->data[0] != g_prepare.slot) ||
        (offset != g_prepare.receivedBytes) ||
        (length != (uint16_t) (request->dataLength - 5u)) ||
        ((uint32_t) offset + length > g_prepare.expectedBytes))
    {
        (void) abortPrepare(g_prepare.transactionId);
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    memcpy(&g_prepare.blob[offset], &request->data[5], length);
    g_prepare.receivedBytes = (uint16_t) (g_prepare.receivedBytes + length);
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareFinish(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    uint32_t crc;

    if ((g_prepare.prepared != 0u) && (request->dataLength == 1u) &&
        (request->data[0] == g_prepare.slot))
    {
        publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u,
            g_prepare.expectedBlobCrc);
        return;
    }
    if ((g_prepare.active == 0u) || (request->dataLength != 1u) ||
        (request->data[0] != g_prepare.slot) ||
        (g_prepare.receivedBytes != g_prepare.expectedBytes) ||
        (blobValid(g_prepare.blob, g_prepare.expectedBlobCrc) == 0u))
    {
        transactionId = g_prepare.transactionId;
        if (transactionId != 0u) (void) abortPrepare(transactionId);
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (menuParamSlotsPrepare(g_prepare.slot, g_prepare.blob,
            sizeof(g_prepare.blob), g_prepare.transactionId) == 0u)
    {
        transactionId = g_prepare.transactionId;
        (void) abortPrepare(transactionId);
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_prepare.prepared = 1u;
    crc = g_prepare.expectedBlobCrc;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, crc);
}

static uint8_t decodeSlotTransaction(const paramSyncMailboxRequest *request,
    uint8_t *slot, uint32_t *transactionId)
{
    if (request->dataLength != 5u) return 0u;
    *slot = request->data[0];
    *transactionId = readU32(&request->data[1]);
    return (uint8_t) ((*slot >= 1u) && (*slot <= MENU_PARAM_SLOT_COUNT));
}

static void handleCommit(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    if ((decodeSlotTransaction(request, &slot, &transactionId) != 0u) &&
        (g_prepare.committed != 0u) && (slot == g_prepare.slot) &&
        (transactionId == g_prepare.transactionId))
    {
        publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((decodeSlotTransaction(request, &slot, &transactionId) == 0u) ||
        (g_prepare.kind != PARAM_STAGE_LIBRARY) ||
        (g_prepare.prepared == 0u) || (slot != g_prepare.slot) ||
        (transactionId != g_prepare.transactionId))
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (menuParamSlotsCommit(slot, transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_prepare.committed = 1u;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleActivate(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint8_t oldSlot, pendingSlot;
    uint32_t transactionId;
    if (decodeSlotTransaction(request, &slot, &transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if ((transactionId != 0u) && ((g_prepare.committed == 0u) ||
                                     (slot != g_prepare.slot) || (transactionId != g_prepare.transactionId)))
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (transactionId == 0u)
    {
        if (!g_syncMutationLocked || g_syncLockedSlot != slot ||
            g_prepare.active || g_prepare.prepared ||
            g_prepare.committed)
        {
            publishResponse(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
            return;
        }
        if (activationContext(&oldSlot, &pendingSlot))
        {
            publishResponse(request, pendingSlot == slot ? PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
            return;
        }
        oldSlot = menuParamSlotsGetActive();
        if (oldSlot < 1u || oldSlot > MENU_PARAM_SLOT_COUNT)
        {
            publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        setActivationContext(oldSlot, slot);
    }
    if ((transactionId == 0u ? menuParamSlotsActivatePending(slot) :
            menuParamSlotsActivatePrepared(slot, transactionId)) == 0u)
    {
        if (transactionId == 0u) (void) rollbackActivation();
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (transactionId != 0u) g_prepare.activated = 1u;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleAbort(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    if (request->dataLength != 4u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = readU32(request->data);
    if (transactionId == 0u)
    {
        uint8_t ok = rollbackActivation();
        if (ok) clearMutationLock();
        publishResponse(request, ok ? PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if ((g_prepare.active == 0u) &&
        (transactionId == g_lastAbortedTransaction))
    {
        publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if (((g_prepare.active != 0u) && (abortPrepare(transactionId) == 0u)) ||
        ((g_prepare.active == 0u) && (menuParamSlotsAbort(transactionId) == 0u)))
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearMutationLock();
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleFinish(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    if (request->dataLength != 4u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = readU32(request->data);
    if (transactionId == 0u)
    {
        if (menuParamSlotsFinishPendingActivation() == 0u)
        {
            publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        clearActivationContext();
        clearMutationLock();
        publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((g_prepare.active == 0u) &&
        (transactionId == g_lastFinishedTransaction))
    {
        publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((g_prepare.active != 0u) &&
        (((g_prepare.kind == PARAM_STAGE_LIBRARY) &&
          (g_prepare.committed == 0u)) ||
         ((g_prepare.kind == PARAM_STAGE_RUNTIME) &&
          ((g_prepare.committed == 0u) || (g_prepare.applied == 0u))) ||
         (transactionId != g_prepare.transactionId)))
    {
        publishResponse(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (menuParamSlotsFinish(transactionId) == 0u)
    {
        publishResponse(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_lastFinishedTransaction = transactionId;
    clearPrepare();
    clearMutationLock();
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleLock(const paramSyncMailboxRequest *request)
{
    uint8_t oldSlot, newSlot;
    uint32_t transactionId = (request->dataLength == 5u) ?
        readU32(&request->data[1]) : 0u;
    if (request->dataLength != 5u || request->data[0] > 5u ||
        transactionId == 0u || transactionId == UINT32_MAX ||
        (g_syncMutationLocked && (g_syncLockedSlot != request->data[0] ||
         g_syncLockedTransaction != transactionId)) ||
        g_prepare.active || menuParamSlotsHasPending() ||
        activationContext(&oldSlot, &newSlot))
    {
        publishResponse(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    g_syncMutationLocked = 1u;
    g_syncLockedSlot = request->data[0];
    g_syncLockedTransaction = transactionId;
    publishResponse(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static uint8_t retainedRequestMayResume(
    const paramSyncMailboxRequest *request)
{
    if (request->target != CORE0_PARAM_SYNC_TARGET) return 0u;
    return (uint8_t) (request->op == PARAM_SYNC_OP_QUERY ||
        request->op == PARAM_SYNC_OP_READ_META ||
        request->op == PARAM_SYNC_OP_READ_CHUNK ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_META ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_CHUNK ||
        request->op == PARAM_SYNC_OP_RECOVERY ||
        request->op == PARAM_SYNC_OP_ABORT ||
        request->op == PARAM_SYNC_OP_FINISH);
}

void paramSyncOwnerServiceInit(void)
{
    paramSyncMailboxRequest retainedRequest;
    g_lastRequestBoot = 0u;
    g_lastRequestSequence = 0u;
    g_responseSequence = 0u;
    g_lastResponseValid = 0u;
    (void) getOwnerBootGeneration();
    if (paramSyncMailboxTryReadRequest(&retainedRequest) != 0u &&
        retainedRequestMayResume(&retainedRequest) == 0u)
    {
        g_lastRequestBoot = retainedRequest.producerBootGeneration;
        g_lastRequestSequence = retainedRequest.sequence;
        if (retainedRequest.target == CORE0_PARAM_SYNC_TARGET)
            publishResponse(&retainedRequest, PARAM_SYNC_STATUS_BUSY,
                NULL, 0u, 0u);
    }
}

void paramSyncOwnerServicePoll(void)
{
    paramSyncMailboxRequest request;

    if (paramSyncMailboxTryReadRequest(&request) == 0u) return;
    if ((request.producerBootGeneration == g_lastRequestBoot) &&
        (request.sequence == g_lastRequestSequence))
    {
        if (g_lastResponseValid != 0u)
            (void) paramSyncMailboxPublishResponse(&g_lastResponse);
        return;
    }
    if (request.producerBootGeneration == g_lastRequestBoot &&
        (int32_t) (request.sequence - g_lastRequestSequence) <= 0) return;
    if ((g_lastRequestBoot != 0u) &&
        (request.producerBootGeneration != g_lastRequestBoot))
    {
        if (producerBootChangeAllowed(&request) == 0u)
        {
            if (request.target == CORE0_PARAM_SYNC_TARGET)
                publishResponse(&request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
            return;
        }
    }
    g_lastRequestBoot = request.producerBootGeneration;
    g_lastRequestSequence = request.sequence;
    if (request.target != CORE0_PARAM_SYNC_TARGET) return;
    if (recoverActivationAfterOwnerBoot() == 0u)
    {
        publishResponse(&request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    switch (request.op)
    {
        case PARAM_SYNC_OP_READ_META: handleReadMeta(&request); break;
        case PARAM_SYNC_OP_READ_CHUNK: handleReadChunk(&request); break;
        case PARAM_SYNC_OP_READ_RUNTIME_META:
            handleReadRuntimeMeta(&request); break;
        case PARAM_SYNC_OP_READ_RUNTIME_CHUNK:
            handleReadRuntimeChunk(&request); break;
        case PARAM_SYNC_OP_PREPARE_LIBRARY_FROM_LIVE:
            handlePrepareLibraryFromLive(&request); break;
        case PARAM_SYNC_OP_PREPARE_RUNTIME_FROM_SLOT:
            handlePrepareRuntime(&request); break;
        case PARAM_SYNC_OP_COMMIT_RUNTIME:
            handleCommitRuntime(&request); break;
        case PARAM_SYNC_OP_APPLY_RUNTIME:
            handleApplyRuntime(&request); break;
        case PARAM_SYNC_OP_PREPARE_BEGIN: handlePrepareBegin(&request); break;
        case PARAM_SYNC_OP_PREPARE_CHUNK: handlePrepareChunk(&request); break;
        case PARAM_SYNC_OP_PREPARE_VERIFY: handlePrepareFinish(&request); break;
        case PARAM_SYNC_OP_COMMIT: handleCommit(&request); break;
        case PARAM_SYNC_OP_ACTIVATE: handleActivate(&request); break;
        case PARAM_SYNC_OP_ABORT: handleAbort(&request); break;
        case PARAM_SYNC_OP_FINISH: handleFinish(&request); break;
        case PARAM_SYNC_OP_LOCK: handleLock(&request); break;
        default:
            publishResponse(&request, PARAM_SYNC_STATUS_REJECTED, NULL, 0u, 0u);
            break;
    }
}
