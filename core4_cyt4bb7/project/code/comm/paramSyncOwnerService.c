#include "paramSyncOwnerService.h"

#include <string.h>

#include "core4CoreDataTransfer.h"
#include "core4VisionParams.h"
#include "core4VisionParamsBlob.h"
#include "core4VisionParamsPersistence.h"
#include "crc32Ieee.h"
#include "paramSyncMailbox.h"

#define CORE4_PARAM_SYNC_TARGET       (4u)
#define CORE4_PARAM_SYNC_SCHEMA_HASH  (0xE30FC075u)
#define CORE4_ACTIVATE_ROLLBACK_MAGIC (0xA4B20000u)
#define PARAM_STAGE_NONE              (0u)
#define PARAM_STAGE_LIBRARY           (1u)
#define PARAM_STAGE_RUNTIME           (2u)

static uint32_t g_lastBootGeneration;
static uint32_t g_lastRequestSequence;
static uint32_t g_responseSequence;
static uint32_t g_ownerBootGeneration;
static core4VisionParamsFlashBlob g_stagedBlob;
static uint32_t g_stagedTransactionId;
static uint32_t g_stagedExpectedCrc;
static uint16_t g_stagedBytes;
static uint16_t g_stagedReceived;
static uint8_t g_stagedSlot;
static uint8_t g_stagedValid;
static uint8_t g_flashPrepared;
static uint8_t g_flashCommitted;
static uint8_t g_stageKind;
static uint8_t g_runtimeApplied;
static uint8_t g_activationRecoveryChecked;
static uint8_t g_syncMutationLocked;
static uint8_t g_syncLockedSlot;
static uint32_t g_syncLockedTransaction;
static uint32_t g_lastFinishedTransaction;
static uint32_t g_lastAbortedTransaction;
#if defined(__ICCARM__)
__no_init uint32_t core4ParamSyncActivationRollbackRetained;
__no_init uint32_t core4ParamSyncActivationRollbackInverseRetained;
#else
static uint32_t core4ParamSyncActivationRollbackRetained;
static uint32_t core4ParamSyncActivationRollbackInverseRetained;
#endif

static uint8_t activationContext(uint8_t *oldSlotExternal,
    uint8_t *newSlotExternal)
{
    uint32_t word = core4ParamSyncActivationRollbackRetained;
    if (core4ParamSyncActivationRollbackInverseRetained != ~word ||
        (word & 0xFFFF0000u) != CORE4_ACTIVATE_ROLLBACK_MAGIC)
        return 0u;
    *oldSlotExternal = (uint8_t) word;
    *newSlotExternal = (uint8_t) (word >> 8);
    return (uint8_t) (*oldSlotExternal >= 1u &&
                      *oldSlotExternal <= CORE4_VISION_PARAMS_SLOT_COUNT &&
                      *newSlotExternal >= 1u &&
                      *newSlotExternal <= CORE4_VISION_PARAMS_SLOT_COUNT);
}

static void setActivationContext(uint8_t oldSlotExternal,
    uint8_t newSlotExternal)
{
    uint32_t word = CORE4_ACTIVATE_ROLLBACK_MAGIC |
                    (uint32_t) oldSlotExternal |
                    ((uint32_t) newSlotExternal << 8);
    core4ParamSyncActivationRollbackRetained = word;
    core4ParamSyncActivationRollbackInverseRetained = ~word;
}

static void clearActivationContext(void)
{
    core4ParamSyncActivationRollbackRetained = 0u;
    core4ParamSyncActivationRollbackInverseRetained = UINT32_MAX;
}

static uint8_t activatePreparedRuntimeSlot(uint8_t slotExternal,
    uint32_t transactionId)
{
    core4VisionParamsStruct params;
    if (core4VisionParamsFlashActivatePrepared((uint8_t) (slotExternal - 1u),
            transactionId, &params) != CORE4_VISION_PARAMS_LOAD_VALID)
        return 0u;
    core4VisionParamsCommit(&params);
    return 1u;
}

static uint8_t activateRuntimeSlotPending(uint8_t slotExternal)
{
    core4VisionParamsStruct params;
    if (core4VisionParamsFlashActivateSlotPending((uint8_t) (slotExternal - 1u),
            &params) != CORE4_VISION_PARAMS_LOAD_VALID) return 0u;
    core4VisionParamsCommit(&params);
    return 1u;
}

static uint8_t rollbackActivation(void)
{
    uint8_t oldSlotExternal, newSlotExternal;
    (void) activationContext(&oldSlotExternal, &newSlotExternal);
    {
        core4VisionParamsStruct params;
        (void) oldSlotExternal;
        (void) newSlotExternal;
        if (core4VisionParamsFlashAbortPendingActivation(&params) !=
            CORE4_VISION_PARAMS_LOAD_VALID) return 0u;
        core4VisionParamsCommit(&params);
    }
    clearActivationContext();
    return 1u;
}

static uint8_t recoverActivationAfterOwnerBoot(void)
{
    if (g_activationRecoveryChecked != 0u) return 1u;
    g_activationRecoveryChecked = 1u;
    return 1u;
}

static void putU16(uint8_t *output, uint16_t value)
{
    output[0] = (uint8_t) value;
    output[1] = (uint8_t) (value >> 8);
}

static void putU32(uint8_t *output, uint32_t value)
{
    output[0] = (uint8_t) value;
    output[1] = (uint8_t) (value >> 8);
    output[2] = (uint8_t) (value >> 16);
    output[3] = (uint8_t) (value >> 24);
}

static uint16_t getU16(const uint8_t *input)
{
    return (uint16_t) (input[0] | ((uint16_t) input[1] << 8));
}

static uint32_t getU32(const uint8_t *input)
{
    return (uint32_t) input[0] | ((uint32_t) input[1] << 8) |
           ((uint32_t) input[2] << 16) | ((uint32_t) input[3] << 24);
}

static uint8_t externalSlotValid(uint8_t slot)
{
    return (uint8_t) ((slot >= 1u) &&
                      (slot <= CORE4_VISION_PARAMS_SLOT_COUNT));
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
    *transactionId = getU32(&request->data[1]);
    return (uint8_t) ((*transactionId != 0u) &&
        (*transactionId != UINT32_MAX) &&
        (externalSlotValid(*slot) != 0u ||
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
    core4VisionParamsRuntimeMeta runtimeMeta;
    uint8_t oldSlot, newSlot;
    uint8_t activationPending;
    uint8_t transactionPending;
    uint32_t transactionId;

    if (core4VisionParamsFlashGetRuntimeMeta(&runtimeMeta) !=
        CORE4_VISION_PARAMS_LOAD_VALID) return 0u;
    activationPending = (uint8_t) (activationContext(&oldSlot, &newSlot) ||
        (runtimeMeta.pending != 0u &&
         runtimeMeta.transactionId == UINT32_MAX));
    transactionPending = (uint8_t) (g_syncMutationLocked || g_stagedValid ||
        g_flashPrepared || g_flashCommitted || runtimeMeta.pending);
    if ((activationPending == 0u) && (transactionPending == 0u)) return 1u;
    if ((request->op != PARAM_SYNC_OP_FINISH &&
         request->op != PARAM_SYNC_OP_ABORT) ||
        (request->dataLength != 4u)) return 0u;

    transactionId = getU32(request->data);
    if (activationPending != 0u)
    {
        if ((transactionId != 0u) || g_stagedValid || g_flashPrepared ||
            g_flashCommitted) return 0u;
        return 1u;
    }
    if ((g_syncMutationLocked != 0u) &&
        (transactionId != g_syncLockedTransaction)) return 0u;
    if ((g_stagedValid || g_flashPrepared || g_flashCommitted) &&
        (transactionId != g_stagedTransactionId)) return 0u;
    if ((runtimeMeta.pending != 0u) &&
        (transactionId != runtimeMeta.transactionId)) return 0u;
    return 1u;
}

uint8_t core4ParamSyncOwnerServiceMutationLocked(void)
{
    return (uint8_t) (g_syncMutationLocked || g_stagedValid ||
        g_flashPrepared || g_flashCommitted ||
        core4VisionParamsFlashMutationPending());
}

static void clearStaging(void)
{
    memset(&g_stagedBlob, 0, sizeof(g_stagedBlob));
    g_stagedTransactionId = 0u;
    g_stagedExpectedCrc = 0u;
    g_stagedBytes = 0u;
    g_stagedReceived = 0u;
    g_stagedSlot = 0u;
    g_stagedValid = 0u;
    g_flashPrepared = 0u;
    g_flashCommitted = 0u;
    g_stageKind = PARAM_STAGE_NONE;
    g_runtimeApplied = 0u;
}

static uint8_t rollbackTransaction(uint32_t transactionId)
{
    core4VisionParamsStruct params;
    if (core4VisionParamsFlashAbortTransaction(transactionId) !=
        CORE4_VISION_PARAMS_SAVE_VERIFIED) return 0u;
    if (core4VisionParamsFlashReadRuntime(&params) !=
            CORE4_VISION_PARAMS_LOAD_VALID) return 0u;
    core4VisionParamsCommit(&params);
    return 1u;
}

static void publish(const paramSyncMailboxRequest *request, uint8_t status,
    const uint8_t *data, uint16_t length, uint32_t crc)
{
    paramSyncMailboxResponse response;
    memset(&response, 0, sizeof(response));
    g_responseSequence++;
    if (g_responseSequence == 0u) g_responseSequence = 1u;
    response.producerBootGeneration = g_ownerBootGeneration;
    response.sequence = g_responseSequence;
    response.transactionId = request->transactionId;
    response.offset = request->offset;
    response.payloadCrc32 = crc;
    response.dataLength = length;
    response.op = request->op;
    response.slot = request->slot;
    response.target = request->target;
    response.status = status;
    if ((data != NULL) && (length != 0u)) memcpy(response.data, data, length);
    (void) paramSyncMailboxPublishResponse(&response);
}

static void handleReadMeta(const paramSyncMailboxRequest *request)
{
    uint8_t output[26];
    uint8_t externalSlot;
    uint8_t internalSlot;
    core4VisionParamsLibraryMeta meta;
    core4VisionParamsStruct params;
    core4VisionParamsFlashBlob blob;
    uint32_t blobCrc = 0u;

    if ((request->dataLength != 1u) ||
        (externalSlotValid(request->data[0]) == 0u))
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    externalSlot = request->data[0];
    internalSlot = (uint8_t) (externalSlot - 1u);
    memset(&meta, 0, sizeof(meta));
    if (core4VisionParamsFlashInspectSlot(internalSlot, &meta) !=
        CORE4_VISION_PARAMS_LOAD_VALID)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (meta.state == CORE4_VISION_PARAMS_LIBRARY_VALID)
    {
        if (core4VisionParamsFlashReadSlot(internalSlot, &params, NULL) !=
            CORE4_VISION_PARAMS_LOAD_VALID)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        core4VisionParamsBlobEncode(&params, &blob);
        blobCrc = getU32(&blob.bytes[CORE4_VISION_PARAMS_BLOB_CRC_BYTES]);
    }
    memset(output, 0, sizeof(output));
    output[0] = CORE4_PARAM_SYNC_TARGET;
    output[1] = externalSlot;
    output[2] = meta.state;
    output[3] = 0u;
    putU32(&output[4], CORE4_VISION_PARAMS_FLASH_VERSION);
    putU32(&output[8], meta.generation);
    putU32(&output[12], blobCrc);
    putU32(&output[16], meta.transactionId);
    putU32(&output[20], CORE4_PARAM_SYNC_SCHEMA_HASH);
    putU16(&output[24], CORE4_VISION_PARAMS_BLOB_BYTES);
    publish(request, PARAM_SYNC_STATUS_OK, output, sizeof(output), 0u);
}

static void handleReadRuntimeMeta(const paramSyncMailboxRequest *request)
{
    uint8_t output[32];
    core4VisionParamsStruct runtime;
    core4VisionParamsRuntimeMeta meta;
    core4VisionParamsPersistenceStatus persistence;
    core4VisionParamsFlashBlob blob;
    uint32_t blobCrc;

    if (request->dataLength != 0u ||
        core4VisionParamsFlashReadRuntime(&runtime) !=
            CORE4_VISION_PARAMS_LOAD_VALID ||
        core4VisionParamsFlashGetRuntimeMeta(&meta) !=
            CORE4_VISION_PARAMS_LOAD_VALID)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    core4VisionParamsBlobEncode(&runtime, &blob);
    core4VisionParamsPersistenceGetStatus(&persistence);
    blobCrc = getU32(&blob.bytes[CORE4_VISION_PARAMS_BLOB_CRC_BYTES]);
    memset(output, 0, sizeof(output));
    output[0] = CORE4_PARAM_SYNC_TARGET;
    output[1] = meta.valid;
    output[2] = meta.bank;
    output[3] = meta.pending;
    output[4] = (uint8_t) (memcmp(&runtime, core4VisionParamsGetActive(),
        sizeof(runtime)) != 0);
    output[5] = meta.sourceSlot;
    output[6] = persistence.runtimeDefaultsRewritten != 0u ? 1u : 0u;
    putU32(&output[8], CORE4_VISION_PARAMS_FLASH_VERSION);
    putU32(&output[12], meta.generation);
    putU32(&output[16], blobCrc);
    putU32(&output[20], meta.transactionId);
    putU32(&output[24], CORE4_PARAM_SYNC_SCHEMA_HASH);
    putU16(&output[28], CORE4_VISION_PARAMS_BLOB_BYTES);
    publish(request, PARAM_SYNC_STATUS_OK, output, sizeof(output), 0u);
}

static void handleReadRuntimeChunk(const paramSyncMailboxRequest *request)
{
    uint8_t output[PARAM_SYNC_MAILBOX_DATA_MAX];
    uint16_t offset;
    uint16_t length;
    uint32_t blobCrc;
    core4VisionParamsStruct params;
    core4VisionParamsFlashBlob blob;

    if (request->dataLength != 4u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    offset = getU16(&request->data[0]);
    length = getU16(&request->data[2]);
    if (length == 0u || length > (PARAM_SYNC_MAILBOX_DATA_MAX - 4u) ||
        (uint32_t) offset + length > CORE4_VISION_PARAMS_BLOB_BYTES ||
        core4VisionParamsFlashReadRuntime(&params) !=
            CORE4_VISION_PARAMS_LOAD_VALID)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    core4VisionParamsBlobEncode(&params, &blob);
    blobCrc = getU32(&blob.bytes[CORE4_VISION_PARAMS_BLOB_CRC_BYTES]);
    putU16(&output[0], offset);
    putU16(&output[2], CORE4_VISION_PARAMS_BLOB_BYTES);
    memcpy(&output[4], &blob.bytes[offset], length);
    publish(request, PARAM_SYNC_STATUS_OK, output,
        (uint16_t) (4u + length), blobCrc);
}

static void handleReadChunk(const paramSyncMailboxRequest *request)
{
    uint8_t output[PARAM_SYNC_MAILBOX_DATA_MAX];
    uint8_t externalSlot;
    uint8_t internalSlot;
    uint16_t offset;
    uint16_t length;
    uint32_t blobCrc;
    core4VisionParamsStruct params;
    core4VisionParamsSlotMeta meta;
    core4VisionParamsFlashBlob blob;

    if (request->dataLength != 5u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    externalSlot = request->data[0];
    offset = getU16(&request->data[1]);
    length = getU16(&request->data[3]);
    if ((externalSlotValid(externalSlot) == 0u) || (length == 0u) ||
        (length > (PARAM_SYNC_MAILBOX_DATA_MAX - 5u)) ||
        (offset >= CORE4_VISION_PARAMS_BLOB_BYTES) ||
        ((uint32_t) offset + length > CORE4_VISION_PARAMS_BLOB_BYTES))
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    internalSlot = (uint8_t) (externalSlot - 1u);
    if (core4VisionParamsFlashReadSlot(internalSlot, &params, &meta) !=
        CORE4_VISION_PARAMS_LOAD_VALID)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    core4VisionParamsBlobEncode(&params, &blob);
    blobCrc = getU32(&blob.bytes[CORE4_VISION_PARAMS_BLOB_CRC_BYTES]);
    output[0] = externalSlot;
    putU16(&output[1], offset);
    putU16(&output[3], CORE4_VISION_PARAMS_BLOB_BYTES);
    memcpy(&output[5], &blob.bytes[offset], length);
    publish(request, PARAM_SYNC_STATUS_OK, output,
        (uint16_t) (5u + length), blobCrc);
}

static void handlePrepareLibraryFromLive(
    const paramSyncMailboxRequest *request)
{
    core4VisionParamsFlashBlob blob;
    const core4VisionParamsStruct *active;
    uint8_t slot;
    uint32_t transactionId;
    uint32_t blobCrc;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_flashPrepared != 0u || g_flashCommitted != 0u)
    {
        publish(request, (g_stageKind == PARAM_STAGE_LIBRARY &&
            g_stagedSlot == slot &&
            g_stagedTransactionId == transactionId) ? PARAM_SYNC_STATUS_OK :
            PARAM_SYNC_STATUS_BUSY, NULL, 0u, g_stagedExpectedCrc);
        return;
    }
    active = core4VisionParamsGetActive();
    core4VisionParamsBlobEncode(active, &blob);
    blobCrc = getU32(&blob.bytes[CORE4_VISION_PARAMS_BLOB_CRC_BYTES]);
    if (core4VisionParamsFlashPrepareSlot((uint8_t) (slot - 1u), active,
            transactionId) != CORE4_VISION_PARAMS_SAVE_VERIFIED)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearStaging();
    g_stagedBlob = blob;
    g_stagedSlot = slot;
    g_stagedTransactionId = transactionId;
    g_stagedExpectedCrc = blobCrc;
    g_stagedBytes = CORE4_VISION_PARAMS_BLOB_BYTES;
    g_stagedReceived = CORE4_VISION_PARAMS_BLOB_BYTES;
    g_stagedValid = 1u;
    g_flashPrepared = 1u;
    g_stageKind = PARAM_STAGE_LIBRARY;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, blobCrc);
}

static void handlePrepareRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    core4VisionParamsSaveStatus status;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u || slot == 0u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_flashPrepared != 0u || g_flashCommitted != 0u)
    {
        publish(request, (g_stageKind == PARAM_STAGE_RUNTIME &&
            g_stagedSlot == slot &&
            g_stagedTransactionId == transactionId) ? PARAM_SYNC_STATUS_OK :
            PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    status = core4VisionParamsFlashPrepareRuntimeFromSlot(
        (uint8_t) (slot - 1u), transactionId);
    if (status != CORE4_VISION_PARAMS_SAVE_VERIFIED)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearStaging();
    g_stagedSlot = slot;
    g_stagedTransactionId = transactionId;
    g_stagedValid = 1u;
    g_flashPrepared = 1u;
    g_stageKind = PARAM_STAGE_RUNTIME;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleCommitRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    if (decodeGlobalTransaction(request, 1u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        g_stageKind != PARAM_STAGE_RUNTIME || g_flashPrepared == 0u ||
        g_stagedSlot != slot || g_stagedTransactionId != transactionId)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_flashCommitted == 0u &&
        core4VisionParamsFlashCommitRuntime(transactionId) !=
            CORE4_VISION_PARAMS_SAVE_VERIFIED)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_flashCommitted = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleApplyRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    if (decodeGlobalTransaction(request, 1u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        g_stageKind != PARAM_STAGE_RUNTIME || g_flashCommitted == 0u ||
        g_stagedSlot != slot || g_stagedTransactionId != transactionId)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_runtimeApplied == 0u &&
        core4VisionParamsFlashApplyPreparedRuntime(transactionId) !=
            CORE4_VISION_PARAMS_SAVE_VERIFIED)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_runtimeApplied = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareBegin(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    if ((request->dataLength != 19u) ||
        (externalSlotValid(request->data[0]) == 0u) ||
        (getU32(&request->data[5]) != CORE4_VISION_PARAMS_FLASH_VERSION) ||
        (getU32(&request->data[9]) != CORE4_PARAM_SYNC_SCHEMA_HASH) ||
        (getU16(&request->data[17]) != CORE4_VISION_PARAMS_BLOB_BYTES))
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = getU32(&request->data[1]);
    if (transactionId == 0u || transactionId == UINT32_MAX)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (g_flashPrepared != 0u && rollbackTransaction(g_stagedTransactionId) == 0u)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearStaging();
    g_stagedSlot = request->data[0];
    g_stagedTransactionId = transactionId;
    g_stagedExpectedCrc = getU32(&request->data[13]);
    g_stagedBytes = getU16(&request->data[17]);
    g_stagedValid = 1u;
    g_stageKind = PARAM_STAGE_LIBRARY;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareChunk(const paramSyncMailboxRequest *request)
{
    uint16_t offset;
    uint16_t length;
    if ((g_stagedValid == 0u) || (request->dataLength < 5u))
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    offset = getU16(&request->data[1]);
    length = getU16(&request->data[3]);
    if ((request->data[0] != g_stagedSlot) ||
        (offset != g_stagedReceived) ||
        (length != (uint16_t) (request->dataLength - 5u)) ||
        ((uint32_t) offset + length > g_stagedBytes))
    {
        clearStaging();
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    memcpy(&g_stagedBlob.bytes[offset], &request->data[5], length);
    g_stagedReceived = (uint16_t) (g_stagedReceived + length);
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareFinish(const paramSyncMailboxRequest *request)
{
    uint32_t internalCrc;
    core4VisionParamsStruct params;
    core4VisionParamsStruct sanitized;
    if ((g_stagedValid == 0u) || (request->dataLength != 1u) ||
        (request->data[0] != g_stagedSlot) ||
        (g_stagedReceived != g_stagedBytes))
    {
        clearStaging();
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    internalCrc = getU32(
        &g_stagedBlob.bytes[CORE4_VISION_PARAMS_BLOB_CRC_BYTES]);
    if (g_flashPrepared != 0u)
    {
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, internalCrc);
        return;
    }
    if (core4VisionParamsBlobDecode(&g_stagedBlob, &params) ==
        CORE4_VISION_PARAMS_BLOB_VALID)
    {
        sanitized = params;
        core4VisionParamsSanitize(&sanitized);
    }
    else
    {
        clearStaging();
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if ((internalCrc != g_stagedExpectedCrc) ||
        (crc32IeeeCalc(g_stagedBlob.bytes,
             CORE4_VISION_PARAMS_BLOB_CRC_BYTES) != internalCrc) ||
        (memcmp(&sanitized, &params, sizeof(params)) != 0) ||
        (core4VisionParamsFlashPrepareSlot((uint8_t) (g_stagedSlot - 1u),
             &params, g_stagedTransactionId) !=
            CORE4_VISION_PARAMS_SAVE_VERIFIED))
    {
        clearStaging();
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_flashPrepared = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, internalCrc);
}

static void handleCommit(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    if ((request->dataLength != 5u) ||
        (externalSlotValid(request->data[0]) == 0u))
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    slot = request->data[0];
    transactionId = getU32(&request->data[1]);
    if ((g_stageKind != PARAM_STAGE_LIBRARY) ||
        (g_stagedValid == 0u) || (g_flashPrepared == 0u) ||
        (slot != g_stagedSlot) || (transactionId != g_stagedTransactionId))
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (g_flashCommitted != 0u)
    {
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if (core4VisionParamsFlashCommitPrepared((uint8_t) (slot - 1u),
            transactionId) != CORE4_VISION_PARAMS_SAVE_VERIFIED)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_flashCommitted = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleActivate(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint8_t oldSlotExternal, pendingSlot;
    uint32_t transactionId;
    if ((request->dataLength != 5u) ||
        (externalSlotValid(request->data[0]) == 0u))
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    slot = request->data[0];
    transactionId = getU32(&request->data[1]);
    if (((transactionId != 0u) && ((g_stagedValid == 0u) ||
                                      (g_flashCommitted == 0u) ||
                                      (transactionId != g_stagedTransactionId) ||
                                      (slot != g_stagedSlot))))
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (transactionId == 0u)
    {
        if (!g_syncMutationLocked || g_syncLockedSlot != slot ||
            g_stagedValid || g_flashPrepared ||
            g_flashCommitted)
        {
            publish(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
            return;
        }
        if (activationContext(&oldSlotExternal, &pendingSlot))
        {
            publish(request, pendingSlot == slot ? PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
            return;
        }
        oldSlotExternal = (uint8_t) (core4VisionParamsFlashGetActiveSlot() + 1u);
        if (!externalSlotValid(oldSlotExternal))
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        setActivationContext(oldSlotExternal, slot);
    }
    if (!(transactionId == 0u ? activateRuntimeSlotPending(slot) :
            activatePreparedRuntimeSlot(slot, transactionId)))
    {
        if (transactionId == 0u) (void) rollbackActivation();
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleAbort(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    if (request->dataLength != 4u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = getU32(request->data);
    if (transactionId == UINT32_MAX)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (transactionId == 0u)
    {
        uint8_t ok = rollbackActivation();
        if (ok) clearMutationLock();
        publish(request, ok ? PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (!g_stagedValid && !g_flashPrepared && !g_flashCommitted &&
        transactionId == g_lastAbortedTransaction)
    {
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if (((g_stagedValid != 0u) &&
         (transactionId != g_stagedTransactionId)) ||
        (rollbackTransaction(transactionId) == 0u))
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_lastAbortedTransaction = transactionId;
    clearStaging();
    clearMutationLock();
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleFinish(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    if (request->dataLength != 4u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = getU32(request->data);
    if (transactionId == 0u)
    {
        if (core4VisionParamsFlashFinishPendingActivation() !=
            CORE4_VISION_PARAMS_SAVE_VERIFIED)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        clearActivationContext();
        clearMutationLock();
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if (!g_stagedValid && !g_flashPrepared && !g_flashCommitted &&
        transactionId == g_lastFinishedTransaction)
    {
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((g_stagedValid != 0u) &&
        (((g_stageKind == PARAM_STAGE_LIBRARY) &&
          (g_flashCommitted == 0u)) ||
         ((g_stageKind == PARAM_STAGE_RUNTIME) &&
          ((g_flashCommitted == 0u) || (g_runtimeApplied == 0u))) ||
         (transactionId != g_stagedTransactionId)))
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (core4VisionParamsFlashFinishTransaction(transactionId) !=
        CORE4_VISION_PARAMS_SAVE_VERIFIED)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    g_lastFinishedTransaction = transactionId;
    clearStaging();
    clearMutationLock();
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleLock(const paramSyncMailboxRequest *request)
{
    uint8_t oldSlot, newSlot;
    uint32_t transactionId = (request->dataLength == 5u) ?
        getU32(&request->data[1]) : 0u;
    if (request->dataLength != 5u || request->data[0] > 5u ||
        transactionId == 0u || transactionId == UINT32_MAX ||
        (g_syncMutationLocked && (g_syncLockedSlot != request->data[0] ||
         g_syncLockedTransaction != transactionId)) ||
        g_stagedValid || g_flashPrepared || g_flashCommitted ||
        core4VisionParamsFlashMutationPending() ||
        activationContext(&oldSlot, &newSlot))
    {
        publish(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    g_syncMutationLocked = 1u;
    g_syncLockedSlot = request->data[0];
    g_syncLockedTransaction = transactionId;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static uint8_t retainedRequestMayResume(
    const paramSyncMailboxRequest *request)
{
    if (request->target != CORE4_PARAM_SYNC_TARGET) return 0u;
    return (uint8_t) (request->op == PARAM_SYNC_OP_QUERY ||
        request->op == PARAM_SYNC_OP_READ_META ||
        request->op == PARAM_SYNC_OP_READ_CHUNK ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_META ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_CHUNK ||
        request->op == PARAM_SYNC_OP_RECOVERY ||
        request->op == PARAM_SYNC_OP_ABORT ||
        request->op == PARAM_SYNC_OP_FINISH);
}

void core4ParamSyncOwnerServiceInit(void)
{
    paramSyncMailboxRequest retainedRequest;
    g_lastBootGeneration = 0u;
    g_lastRequestSequence = 0u;
    g_responseSequence = 0u;
    core4CoreDataTimingInit();
    if (g_ownerBootGeneration == 0u)
        g_ownerBootGeneration = core4CoreDataMakeBootGeneration(0xC4745053u);
    if (paramSyncMailboxTryReadRequest(&retainedRequest) != 0u &&
        retainedRequestMayResume(&retainedRequest) == 0u)
    {
        g_lastBootGeneration = retainedRequest.producerBootGeneration;
        g_lastRequestSequence = retainedRequest.sequence;
        if (retainedRequest.target == CORE4_PARAM_SYNC_TARGET)
            publish(&retainedRequest, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
    }
}

void core4ParamSyncOwnerServicePoll(void)
{
    paramSyncMailboxRequest request;
    if (g_ownerBootGeneration == 0u)
        g_ownerBootGeneration = core4CoreDataMakeBootGeneration(0xC4745053u);
    if (paramSyncMailboxTryReadRequest(&request) == 0u) return;
    if ((request.producerBootGeneration == g_lastBootGeneration) &&
        (request.sequence == g_lastRequestSequence)) return;
    if (request.producerBootGeneration == g_lastBootGeneration &&
        (int32_t) (request.sequence - g_lastRequestSequence) <= 0) return;
    if ((g_lastBootGeneration != 0u) &&
        (request.producerBootGeneration != g_lastBootGeneration) &&
        (producerBootChangeAllowed(&request) == 0u))
    {
        if (request.target == CORE4_PARAM_SYNC_TARGET)
            publish(&request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    g_lastBootGeneration = request.producerBootGeneration;
    g_lastRequestSequence = request.sequence;
    if (request.target != CORE4_PARAM_SYNC_TARGET) return;
    if (recoverActivationAfterOwnerBoot() == 0u)
    {
        publish(&request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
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
            publish(&request, PARAM_SYNC_STATUS_REJECTED, NULL, 0u, 0u);
            break;
    }
}
