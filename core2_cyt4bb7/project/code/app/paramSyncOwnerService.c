#include "paramSyncOwnerService.h"

#include <stddef.h>
#include <string.h>

#include "chassisParams.h"
#include "core0Loop.h"
#include "crc32Ieee.h"
#include "paramSyncMailbox.h"

#define CORE2_PARAM_SYNC_TARGET       (2u)
#define CORE2_FLASH_MAGIC             (0x4D324B30u)
#define CORE2_FLASH_VERSION           (9u)
#define CORE2_SCHEMA_HASH             (0xF80812BBu)
#define CORE2_ACTIVATE_ROLLBACK_MAGIC (0xA2B20000u)
#define PARAM_STAGE_NONE              (0u)
#define PARAM_STAGE_LIBRARY           (1u)
#define PARAM_STAGE_RUNTIME           (2u)

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t payloadBytes;
    chassisParamStruct params;
    uint32_t crc;
} core2ParamSyncBlob;

typedef char core2ParamSyncBlobSizeAssert[(sizeof(core2ParamSyncBlob) == 176u) ? 1 : -1];

static uint32_t lastBootGeneration, lastRequestSequence, responseSequence;
static uint32_t ownerBootGeneration;
static core2ParamSyncBlob stagedBlob;
static uint32_t stagedTransaction, stagedExpectedCrc;
static uint16_t stagedBytes, stagedReceived;
static uint8_t stagedSlot, stagedActive, stagedPrepared, stagedCommitted;
static uint8_t stagedKind, stagedApplied;
static uint8_t stagedApplyRequestValid, stagedApplySubmitted;
static paramSyncMailboxRequest stagedApplyRequest;
static uint8_t stagedAbortRequestValid, stagedAbortSubmitted;
static paramSyncMailboxRequest stagedAbortRequest;
static uint8_t stagedFinishRequestValid, stagedFinishSubmitted;
static paramSyncMailboxRequest stagedFinishRequest;
static uint8_t activationRecoveryChecked;
static uint8_t syncMutationLocked;
static uint8_t persistentPendingLocked;
static uint8_t syncLockedSlot;
static uint32_t syncLockedTransaction;
static uint32_t lastFinishedTransaction;
static uint32_t lastAbortedTransaction;
#if defined(__ICCARM__)
__no_init uint32_t core2ParamSyncOwnerBootRetained;
__no_init uint32_t core2ParamSyncOwnerBootInverseRetained;
__no_init uint32_t core2ParamSyncActivationRollbackRetained;
__no_init uint32_t core2ParamSyncActivationRollbackInverseRetained;
#else
static uint32_t core2ParamSyncOwnerBootRetained;
static uint32_t core2ParamSyncOwnerBootInverseRetained;
static uint32_t core2ParamSyncActivationRollbackRetained;
static uint32_t core2ParamSyncActivationRollbackInverseRetained;
#endif

static uint8_t activationContext(uint8_t *oldSlot, uint8_t *newSlot)
{
    uint32_t word = core2ParamSyncActivationRollbackRetained;
    if (core2ParamSyncActivationRollbackInverseRetained != ~word ||
        (word & 0xFFFF0000u) != CORE2_ACTIVATE_ROLLBACK_MAGIC)
        return 0u;
    *oldSlot = (uint8_t) word;
    *newSlot = (uint8_t) (word >> 8);
    return (uint8_t) (*oldSlot >= 1u && *oldSlot <= 5u &&
                      *newSlot >= 1u && *newSlot <= 5u);
}

static void setActivationContext(uint8_t oldSlot, uint8_t newSlot)
{
    uint32_t word = CORE2_ACTIVATE_ROLLBACK_MAGIC |
                    (uint32_t) oldSlot | ((uint32_t) newSlot << 8);
    core2ParamSyncActivationRollbackRetained = word;
    core2ParamSyncActivationRollbackInverseRetained = ~word;
}

static void clearActivationContext(void)
{
    core2ParamSyncActivationRollbackRetained = 0u;
    core2ParamSyncActivationRollbackInverseRetained = UINT32_MAX;
}

static uint8_t activatePreparedRuntimeSlot(uint8_t slot, uint32_t transactionId)
{
    chassisParamStruct params;
    return (uint8_t) (chassisParamsActivatePreparedSlot(slot, transactionId,
                          &params) == CHASSIS_PARAMS_SLOT_OK &&
                      core2RuntimeSubmitParams(&params) != 0u);
}

static uint8_t activateRuntimeSlotPending(uint8_t slot)
{
    chassisParamStruct params;
    return (uint8_t) (chassisParamsActivateSlotPending(slot, &params) ==
                          CHASSIS_PARAMS_SLOT_OK &&
                      core2RuntimeSubmitParams(&params) != 0u);
}

static uint8_t rollbackActivation(void)
{
    uint8_t oldSlot, newSlot;
    chassisParamsPendingInfo pending;
    (void) activationContext(&oldSlot, &newSlot);
    {
        chassisParamStruct params;
        (void) oldSlot;
        (void) newSlot;
        if (chassisParamsGetPending(&pending) != CHASSIS_PARAMS_SLOT_OK)
            return 0u;
        if (pending.active != 0u && pending.activationOnly != 0u &&
            (chassisParamsReadRuntime(&params, NULL) != CHASSIS_PARAMS_SLOT_OK ||
             core2RuntimeSubmitParams(&params) == 0u))
            return 0u;
        if (chassisParamsAbortPendingActivation(&params) !=
            CHASSIS_PARAMS_SLOT_OK)
            return 0u;
    }
    clearActivationContext();
    return 1u;
}

static uint8_t recoverActivationAfterOwnerBoot(void)
{
    if (activationRecoveryChecked) return 1u;
    activationRecoveryChecked = 1u;
    return 1u;
}

static void putU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t) v;
    p[1] = (uint8_t) (v >> 8);
}

static void putU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t) v;
    p[1] = (uint8_t) (v >> 8);
    p[2] = (uint8_t) (v >> 16);
    p[3] = (uint8_t) (v >> 24);
}

static uint16_t getU16(const uint8_t *p)
{
    return (uint16_t) (p[0] | ((uint16_t) p[1] << 8));
}

static uint32_t getU32(const uint8_t *p)
{
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) |
           ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

uint32_t core2ParamSyncOwnerBootGeneration(void)
{
    uint32_t previous;
    if (ownerBootGeneration != 0u) return ownerBootGeneration;
    previous = core2ParamSyncOwnerBootRetained;
    if ((previous == 0u) ||
        (core2ParamSyncOwnerBootInverseRetained != ~previous)) previous = 0u;
    previous++;
    if (previous == 0u) previous = 1u;
    core2ParamSyncOwnerBootRetained = previous;
    core2ParamSyncOwnerBootInverseRetained = ~previous;
    ownerBootGeneration = previous;
    return ownerBootGeneration;
}

static void encodeBlob(const chassisParamStruct *params, core2ParamSyncBlob *blob)
{
    memset(blob, 0, sizeof(*blob));
    blob->magic = CORE2_FLASH_MAGIC;
    blob->version = CORE2_FLASH_VERSION;
    blob->payloadBytes = sizeof(*blob);
    blob->params = *params;
    chassisParamsSanitize(&blob->params);
    blob->crc = crc32IeeeCalc((const uint8_t *) blob,
        (uint32_t) offsetof(core2ParamSyncBlob, crc));
}

static void publish(const paramSyncMailboxRequest *request, uint8_t status,
    const uint8_t *data, uint16_t length, uint32_t crc)
{
    paramSyncMailboxResponse response;
    memset(&response, 0, sizeof(response));
    responseSequence++;
    if (responseSequence == 0u) responseSequence = 1u;
    response.producerBootGeneration = core2ParamSyncOwnerBootGeneration();
    response.sequence = responseSequence;
    response.transactionId = request->transactionId;
    response.offset = request->offset;
    response.payloadCrc32 = crc;
    response.dataLength = length;
    response.op = request->op;
    response.slot = request->slot;
    response.target = request->target;
    response.status = status;
    if (data != NULL && length != 0u) memcpy(response.data, data, length);
    (void) paramSyncMailboxPublishResponse(&response);
}

static void clearStaging(void)
{
    memset(&stagedBlob, 0, sizeof(stagedBlob));
    stagedTransaction = 0u;
    stagedExpectedCrc = 0u;
    stagedBytes = 0u;
    stagedActive = 0u;
    stagedPrepared = 0u;
    stagedCommitted = 0u;
    stagedReceived = 0u;
    stagedSlot = 0u;
    stagedKind = PARAM_STAGE_NONE;
    stagedApplied = 0u;
    stagedApplyRequestValid = 0u;
    stagedApplySubmitted = 0u;
    memset(&stagedApplyRequest, 0, sizeof(stagedApplyRequest));
}

static void clearMutationLock(void)
{
    syncMutationLocked = 0u;
    syncLockedSlot = 0u;
    syncLockedTransaction = 0u;
}

static void serviceStagedApply(void)
{
    chassisParamStruct active;
    if (stagedApplyRequestValid == 0u) return;
    if (stagedApplySubmitted == 0u)
    {
        if (core2RuntimeParamsApplyReady() == 0u) return;
        if (chassisParamsApplyPreparedRuntime(stagedTransaction, &active) !=
                CHASSIS_PARAMS_SLOT_OK ||
            core2RuntimeSubmitParams(&active) == 0u)
        {
            publish(&stagedApplyRequest, PARAM_SYNC_STATUS_FAILED,
                NULL, 0u, 0u);
            stagedApplyRequestValid = 0u;
            return;
        }
        stagedApplySubmitted = 1u;
    }
    if (core2RuntimeParamsApplied() == 0u) return;
    stagedApplied = 1u;
    stagedApplyRequestValid = 0u;
    publish(&stagedApplyRequest, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void finishDeferredAbort(void)
{
    chassisParamStruct params;
    paramSyncMailboxRequest request;
    uint32_t transactionId;
    if (stagedAbortRequestValid == 0u) return;
    if (stagedAbortSubmitted == 0u)
    {
        if (core2RuntimeParamsApplyReady() == 0u) return;
        if (chassisParamsReadRuntime(&params, NULL) != CHASSIS_PARAMS_SLOT_OK ||
            core2RuntimeSubmitParams(&params) == 0u)
        {
            request = stagedAbortRequest;
            stagedAbortRequestValid = 0u;
            publish(&request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        stagedAbortSubmitted = 1u;
    }
    if (core2RuntimeParamsApplied() == 0u) return;
    request = stagedAbortRequest;
    transactionId = getU32(request.data);
    if ((transactionId == 0u &&
         chassisParamsAbortPendingActivation(&params) !=
            CHASSIS_PARAMS_SLOT_OK) ||
        (transactionId != 0u &&
         chassisParamsAbortPreparedSlot(transactionId) !=
            CHASSIS_PARAMS_SLOT_OK))
    {
        stagedAbortRequestValid = 0u;
        publish(&request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    stagedAbortRequestValid = 0u;
    stagedAbortSubmitted = 0u;
    lastAbortedTransaction = transactionId;
    clearStaging();
    if (transactionId == 0u) clearActivationContext();
    clearMutationLock();
    persistentPendingLocked = 0u;
    publish(&request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void finishDeferredFinish(void)
{
    chassisParamStruct params;
    paramSyncMailboxRequest request;
    uint32_t transactionId;
    if (stagedFinishRequestValid == 0u) return;
    request = stagedFinishRequest;
    transactionId = getU32(request.data);
    if (stagedFinishSubmitted == 0u)
    {
        if (core2RuntimeParamsApplyReady() == 0u) return;
        if (chassisParamsApplyPreparedRuntime(
                (transactionId == 0u) ? UINT32_MAX : transactionId,
                &params) != CHASSIS_PARAMS_SLOT_OK ||
            core2RuntimeSubmitParams(&params) == 0u)
        {
            stagedFinishRequestValid = 0u;
            publish(&request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        stagedFinishSubmitted = 1u;
    }
    if (core2RuntimeParamsApplied() == 0u) return;
    if ((transactionId == 0u &&
         chassisParamsFinishPendingActivation() != CHASSIS_PARAMS_SLOT_OK) ||
        (transactionId != 0u &&
         chassisParamsFinishPreparedSlot(transactionId) !=
            CHASSIS_PARAMS_SLOT_OK))
    {
        stagedFinishRequestValid = 0u;
        publish(&request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    stagedFinishRequestValid = 0u;
    stagedFinishSubmitted = 0u;
    lastFinishedTransaction = transactionId;
    clearStaging();
    if (transactionId == 0u) clearActivationContext();
    clearMutationLock();
    persistentPendingLocked = 0u;
    publish(&request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static uint8_t decodeGlobalTransaction(const paramSyncMailboxRequest *request,
    uint8_t allowDefaultSlot, uint8_t *slot, uint32_t *transactionId)
{
    if (request->dataLength != 5u) return 0u;
    *slot = request->data[0];
    *transactionId = getU32(&request->data[1]);
    return (uint8_t) ((*transactionId != 0u) &&
        (*transactionId != UINT32_MAX) &&
        ((*slot >= 1u && *slot <= 5u) ||
         (allowDefaultSlot != 0u && *slot == 0u)));
}

static uint8_t transactionLocked(uint8_t slot, uint32_t transactionId)
{
    return (uint8_t) (syncMutationLocked != 0u &&
        syncLockedSlot == slot && syncLockedTransaction == transactionId);
}

static uint8_t producerBootChangeAllowed(
    const paramSyncMailboxRequest *request)
{
    chassisParamsPendingInfo pending;
    uint8_t oldSlot, newSlot;
    uint8_t activationPending;
    uint8_t transactionPending;
    uint32_t transactionId;

    if (chassisParamsGetPending(&pending) != CHASSIS_PARAMS_SLOT_OK)
        return 0u;
    activationPending = (uint8_t) (activationContext(&oldSlot, &newSlot) ||
        (pending.active != 0u && pending.activationOnly != 0u));
    transactionPending = (uint8_t) (syncMutationLocked || stagedActive ||
        stagedPrepared || stagedCommitted ||
        (pending.active != 0u && pending.activationOnly == 0u));
    if ((activationPending == 0u) &&
        (pending.active == 0u) && (transactionPending == 0u)) return 1u;
    if ((request->op != PARAM_SYNC_OP_FINISH &&
         request->op != PARAM_SYNC_OP_ABORT) ||
        (request->dataLength != 4u)) return 0u;

    transactionId = getU32(request->data);
    if (activationPending != 0u)
    {
        if ((transactionId != 0u) || stagedActive || stagedPrepared ||
            stagedCommitted) return 0u;
        return 1u;
    }
    if ((pending.active != 0u) &&
        (transactionId != pending.transactionId)) return 0u;
    if ((syncMutationLocked != 0u) &&
        (transactionId != syncLockedTransaction)) return 0u;
    if ((stagedActive || stagedPrepared || stagedCommitted) &&
        (transactionId != stagedTransaction)) return 0u;
    return 1u;
}

uint8_t core2ParamSyncOwnerServiceMutationLocked(void)
{
    return (uint8_t) (syncMutationLocked || stagedActive || stagedPrepared ||
        stagedCommitted || persistentPendingLocked);
}

static void handleReadMeta(const paramSyncMailboxRequest *request)
{
    uint8_t out[26];
    chassisParamsLibraryMeta meta;
    chassisParamStruct params;
    core2ParamSyncBlob blob;
    uint32_t blobCrc = 0u;
    if (request->dataLength != 1u || request->data[0] < 1u || request->data[0] > 5u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    memset(&meta, 0, sizeof(meta));
    if (chassisParamsInspectSlot(request->data[0], &meta) !=
        CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (meta.state == CHASSIS_PARAMS_LIBRARY_VALID)
    {
        if (chassisParamsReadSlot(request->data[0], &params, NULL) !=
            CHASSIS_PARAMS_SLOT_OK)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        encodeBlob(&params, &blob);
        blobCrc = blob.crc;
    }
    memset(out, 0, sizeof(out));
    out[0] = CORE2_PARAM_SYNC_TARGET;
    out[1] = request->data[0];
    out[2] = meta.state;
    out[3] = 0u;
    putU32(&out[4], CORE2_FLASH_VERSION);
    putU32(&out[8], meta.generation);
    putU32(&out[12], blobCrc);
    putU32(&out[16], meta.transactionId);
    putU32(&out[20], CORE2_SCHEMA_HASH);
    putU16(&out[24], sizeof(core2ParamSyncBlob));
    publish(request, PARAM_SYNC_STATUS_OK, out, sizeof(out), 0u);
}

static void handleReadRuntimeMeta(const paramSyncMailboxRequest *request)
{
    uint8_t out[32];
    chassisParamStruct runtime, active;
    chassisParamsRuntimeMeta meta;
    core2ParamSyncBlob blob;

    if (request->dataLength != 0u ||
        chassisParamsReadRuntime(&runtime, &meta) != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    encodeBlob(&runtime, &blob);
    chassisParamsGetActive(&active);
    memset(out, 0, sizeof(out));
    out[0] = CORE2_PARAM_SYNC_TARGET;
    out[1] = meta.valid;
    out[2] = meta.bank;
    out[3] = meta.pending;
    out[4] = (uint8_t) (memcmp(&runtime, &active, sizeof(runtime)) != 0);
    out[5] = meta.sourceSlot;
    out[6] = meta.diagnosticFlags;
    putU32(&out[8], CORE2_FLASH_VERSION);
    putU32(&out[12], meta.generation);
    putU32(&out[16], blob.crc);
    putU32(&out[20], meta.transactionId);
    putU32(&out[24], CORE2_SCHEMA_HASH);
    putU16(&out[28], sizeof(blob));
    publish(request, PARAM_SYNC_STATUS_OK, out, sizeof(out), 0u);
}

static void handleReadRuntimeChunk(const paramSyncMailboxRequest *request)
{
    chassisParamStruct params;
    core2ParamSyncBlob blob;
    uint8_t out[PARAM_SYNC_MAILBOX_DATA_MAX];
    uint16_t offset, length;

    if (request->dataLength != 4u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    offset = getU16(&request->data[0]);
    length = getU16(&request->data[2]);
    if (length == 0u || length > (PARAM_SYNC_MAILBOX_DATA_MAX - 4u) ||
        (uint32_t) offset + length > sizeof(blob) ||
        chassisParamsReadRuntime(&params, NULL) != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    encodeBlob(&params, &blob);
    putU16(&out[0], offset);
    putU16(&out[2], sizeof(blob));
    memcpy(&out[4], ((const uint8_t *) &blob) + offset, length);
    publish(request, PARAM_SYNC_STATUS_OK, out, (uint16_t) (4u + length),
        blob.crc);
}

static void handleReadChunk(const paramSyncMailboxRequest *request)
{
    chassisParamStruct params;
    core2ParamSyncBlob blob;
    uint8_t out[PARAM_SYNC_MAILBOX_DATA_MAX];
    uint8_t slot;
    uint16_t offset, length;
    if (request->dataLength != 5u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    slot = request->data[0];
    offset = getU16(&request->data[1]);
    length = getU16(&request->data[3]);
    if (slot < 1u || slot > 5u || length == 0u ||
        length > (PARAM_SYNC_MAILBOX_DATA_MAX - 5u) ||
        ((uint32_t) offset + length > sizeof(blob)) ||
        chassisParamsReadSlot(slot, &params, NULL) != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    encodeBlob(&params, &blob);
    out[0] = slot;
    putU16(&out[1], offset);
    putU16(&out[3], sizeof(blob));
    memcpy(&out[5], ((const uint8_t *) &blob) + offset, length);
    publish(request, PARAM_SYNC_STATUS_OK, out, (uint16_t) (5u + length), blob.crc);
}

static void handlePrepareLibraryFromLive(
    const paramSyncMailboxRequest *request)
{
    chassisParamStruct active;
    core2ParamSyncBlob blob;
    uint8_t slot;
    uint32_t transactionId;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (stagedPrepared != 0u || stagedCommitted != 0u)
    {
        publish(request, (stagedKind == PARAM_STAGE_LIBRARY &&
            stagedSlot == slot && stagedTransaction == transactionId) ?
            PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_BUSY, NULL, 0u,
            stagedExpectedCrc);
        return;
    }
    chassisParamsGetActive(&active);
    encodeBlob(&active, &blob);
    if (chassisParamsPrepareSlot(slot, &active, transactionId) !=
        CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearStaging();
    stagedBlob = blob;
    stagedSlot = slot;
    stagedTransaction = transactionId;
    stagedExpectedCrc = blob.crc;
    stagedBytes = sizeof(blob);
    stagedReceived = sizeof(blob);
    stagedPrepared = 1u;
    stagedKind = PARAM_STAGE_LIBRARY;
    persistentPendingLocked = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, blob.crc);
}

static void handlePrepareRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    chassisParamsSlotStatus status;

    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        slot == 0u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (stagedPrepared != 0u || stagedCommitted != 0u)
    {
        publish(request, (stagedKind == PARAM_STAGE_RUNTIME &&
            stagedSlot == slot && stagedTransaction == transactionId) ?
            PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    status = chassisParamsPrepareRuntimeFromSlot(slot, transactionId);
    if (status != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearStaging();
    stagedSlot = slot;
    stagedTransaction = transactionId;
    stagedPrepared = 1u;
    stagedKind = PARAM_STAGE_RUNTIME;
    persistentPendingLocked = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleCommitRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        stagedKind != PARAM_STAGE_RUNTIME || stagedPrepared == 0u ||
        stagedSlot != slot || stagedTransaction != transactionId)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (stagedCommitted == 0u &&
        chassisParamsCommitRuntime(transactionId) != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    stagedCommitted = 1u;
    persistentPendingLocked = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleApplyRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    if (decodeGlobalTransaction(request, 0u, &slot, &transactionId) == 0u ||
        transactionLocked(slot, transactionId) == 0u ||
        stagedKind != PARAM_STAGE_RUNTIME || stagedCommitted == 0u ||
        stagedSlot != slot || stagedTransaction != transactionId)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (stagedAbortRequestValid != 0u || stagedFinishRequestValid != 0u)
    {
        publish(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    if (stagedApplied != 0u)
    {
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    stagedApplyRequest = *request;
    stagedApplyRequestValid = 1u;
}

static void handlePrepareBegin(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId = request->dataLength == 19u ?
        getU32(&request->data[1]) : 0u;
    if (request->dataLength != 19u || request->data[0] < 1u ||
        request->data[0] > 5u || transactionId == 0u ||
        transactionId == UINT32_MAX ||
        getU32(&request->data[5]) != CORE2_FLASH_VERSION ||
        getU32(&request->data[9]) != CORE2_SCHEMA_HASH ||
        getU16(&request->data[17]) != sizeof(stagedBlob))
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    if (stagedPrepared || stagedCommitted)
    {
        if (chassisParamsAbortPreparedSlot(stagedTransaction) != CHASSIS_PARAMS_SLOT_OK)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
    }
    clearStaging();
    memset(&stagedBlob, 0, sizeof(stagedBlob));
    stagedSlot = request->data[0];
    stagedTransaction = transactionId;
    stagedExpectedCrc = getU32(&request->data[13]);
    stagedBytes = getU16(&request->data[17]);
    stagedReceived = 0u;
    stagedPrepared = 0u;
    stagedCommitted = 0u;
    stagedActive = 1u;
    stagedKind = PARAM_STAGE_LIBRARY;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareChunk(const paramSyncMailboxRequest *request)
{
    uint16_t offset, length;
    if (!stagedActive || request->dataLength < 5u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    offset = getU16(&request->data[1]);
    length = getU16(&request->data[3]);
    if (request->data[0] != stagedSlot || offset != stagedReceived ||
        length != (uint16_t) (request->dataLength - 5u) ||
        ((uint32_t) offset + length > stagedBytes))
    {
        clearStaging();
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    memcpy(((uint8_t *) &stagedBlob) + offset, &request->data[5], length);
    stagedReceived = (uint16_t) (stagedReceived + length);
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareVerify(const paramSyncMailboxRequest *request)
{
    uint32_t crc;
    if (!stagedActive || request->dataLength != 1u || request->data[0] != stagedSlot ||
        stagedReceived != stagedBytes || stagedBlob.magic != CORE2_FLASH_MAGIC ||
        stagedBlob.version != CORE2_FLASH_VERSION || stagedBlob.payloadBytes != sizeof(stagedBlob))
    {
        clearStaging();
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    crc = crc32IeeeCalc((const uint8_t *) &stagedBlob,
        (uint32_t) offsetof(core2ParamSyncBlob, crc));
    if (crc != stagedBlob.crc || crc != stagedExpectedCrc ||
        chassisParamsPrepareSlot(stagedSlot, &stagedBlob.params, stagedTransaction) !=
            CHASSIS_PARAMS_SLOT_OK)
    {
        clearStaging();
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    stagedActive = 0u;
    stagedPrepared = 1u;
    persistentPendingLocked = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, crc);
}

static void handleCommit(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    if (request->dataLength != 5u || request->data[0] != stagedSlot ||
        (transactionId = getU32(&request->data[1])) != stagedTransaction ||
        stagedKind != PARAM_STAGE_LIBRARY || !stagedPrepared)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (!stagedCommitted && chassisParamsCommitPreparedSlot(stagedSlot,
                                transactionId, 0u) != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    stagedCommitted = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleActivate(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    uint8_t oldSlot, pendingSlot;
    if (request->dataLength != 5u || request->data[0] < 1u || request->data[0] > 5u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = getU32(&request->data[1]);
    if (transactionId == 0u)
    {
        if (!syncMutationLocked || syncLockedSlot != request->data[0] ||
            stagedActive || stagedPrepared || stagedCommitted)
        {
            publish(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
            return;
        }
        if (activationContext(&oldSlot, &pendingSlot))
        {
            publish(request, pendingSlot == request->data[0] ? PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_BUSY,
                NULL, 0u, 0u);
            return;
        }
        oldSlot = chassisParamsGetActiveSlot();
        if (oldSlot < 1u || oldSlot > 5u)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        setActivationContext(oldSlot, request->data[0]);
    }
    if ((transactionId != 0u && (!stagedCommitted || transactionId != stagedTransaction ||
                                    request->data[0] != stagedSlot)) ||
        !(transactionId == 0u ? activateRuntimeSlotPending(request->data[0]) :
            activatePreparedRuntimeSlot(request->data[0], transactionId)))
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
    chassisParamsPendingInfo pending;
    uint8_t runtimePending;
    if (request->dataLength != 4u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = getU32(request->data);
    if (stagedFinishRequestValid != 0u)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (stagedAbortRequestValid != 0u)
    {
        if (transactionId != getU32(stagedAbortRequest.data))
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        stagedAbortRequest = *request;
        return;
    }
    if (transactionId == 0u)
    {
        if (chassisParamsGetPending(&pending) != CHASSIS_PARAMS_SLOT_OK)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        if (pending.active == 0u || pending.activationOnly == 0u)
        {
            uint8_t ok = rollbackActivation();
            if (ok) clearMutationLock();
            if (ok) persistentPendingLocked = 0u;
            publish(request, ok ? PARAM_SYNC_STATUS_OK :
                PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        stagedApplyRequestValid = 0u;
        stagedApplySubmitted = 0u;
        stagedAbortRequest = *request;
        stagedAbortRequestValid = 1u;
        stagedAbortSubmitted = 0u;
        return;
    }
    if (!stagedActive && !stagedPrepared && !stagedCommitted &&
        transactionId == lastAbortedTransaction)
    {
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((stagedActive || stagedPrepared || stagedCommitted) &&
        transactionId != stagedTransaction)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (chassisParamsGetPending(&pending) !=
        CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    runtimePending = (uint8_t) (pending.active != 0u &&
        pending.activationOnly == 0u &&
        pending.transactionId == transactionId);
    if (runtimePending != 0u)
    {
        stagedApplyRequestValid = 0u;
        stagedApplySubmitted = 0u;
        stagedAbortRequest = *request;
        stagedAbortRequestValid = 1u;
        stagedAbortSubmitted = 0u;
        return;
    }
    if (chassisParamsAbortPreparedSlot(transactionId) != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    lastAbortedTransaction = transactionId;
    clearStaging();
    clearMutationLock();
    persistentPendingLocked = 0u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleFinish(const paramSyncMailboxRequest *request)
{
    uint32_t transactionId;
    chassisParamsPendingInfo pending;
    uint8_t runtimePending;
    if (request->dataLength != 4u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, NULL, 0u, 0u);
        return;
    }
    transactionId = getU32(request->data);
    if (stagedAbortRequestValid != 0u)
    {
        publish(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    if (stagedFinishRequestValid != 0u)
    {
        if (transactionId != getU32(stagedFinishRequest.data))
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        stagedFinishRequest = *request;
        return;
    }
    if (transactionId == 0u)
    {
        if (chassisParamsGetPending(&pending) !=
            CHASSIS_PARAMS_SLOT_OK)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        runtimePending = (uint8_t) (pending.active != 0u &&
            pending.activationOnly != 0u);
        if (runtimePending != 0u)
        {
            stagedFinishRequest = *request;
            stagedFinishRequestValid = 1u;
            stagedFinishSubmitted = 0u;
            return;
        }
        if (chassisParamsFinishPendingActivation() != CHASSIS_PARAMS_SLOT_OK)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        clearActivationContext();
        clearMutationLock();
        persistentPendingLocked = 0u;
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if (!stagedActive && !stagedPrepared && !stagedCommitted &&
        transactionId == lastFinishedTransaction)
    {
        publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
        return;
    }
    if ((stagedActive || stagedPrepared || stagedCommitted) &&
        ((!stagedPrepared) || transactionId != stagedTransaction ||
         (stagedKind == PARAM_STAGE_LIBRARY && stagedCommitted == 0u) ||
         (stagedKind == PARAM_STAGE_RUNTIME &&
          (stagedCommitted == 0u || stagedApplied == 0u))))
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (chassisParamsGetPending(&pending) !=
        CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    runtimePending = (uint8_t) (pending.active != 0u &&
        pending.activationOnly == 0u &&
        pending.transactionId == transactionId);
    if (runtimePending != 0u &&
        !(stagedKind == PARAM_STAGE_RUNTIME && stagedApplied != 0u))
    {
        stagedFinishRequest = *request;
        stagedFinishRequestValid = 1u;
        stagedFinishSubmitted = 0u;
        return;
    }
    if (chassisParamsFinishPreparedSlot(transactionId) != CHASSIS_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    lastFinishedTransaction = transactionId;
    clearStaging();
    clearMutationLock();
    persistentPendingLocked = 0u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handleLock(const paramSyncMailboxRequest *request)
{
    uint8_t oldSlot, newSlot;
    uint32_t transactionId = (request->dataLength == 5u) ?
        getU32(&request->data[1]) : 0u;
    if (request->dataLength != 5u || request->data[0] > 5u ||
        transactionId == 0u || transactionId == UINT32_MAX ||
        (syncMutationLocked && (syncLockedSlot != request->data[0] ||
         syncLockedTransaction != transactionId)) ||
        stagedActive || stagedPrepared || stagedCommitted ||
        persistentPendingLocked || activationContext(&oldSlot, &newSlot))
    {
        publish(request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
        return;
    }
    syncMutationLocked = 1u;
    syncLockedSlot = request->data[0];
    syncLockedTransaction = transactionId;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static uint8_t retainedRequestMayResume(
    const paramSyncMailboxRequest *request)
{
    if (request->target != CORE2_PARAM_SYNC_TARGET) return 0u;
    return (uint8_t) (request->op == PARAM_SYNC_OP_QUERY ||
        request->op == PARAM_SYNC_OP_READ_META ||
        request->op == PARAM_SYNC_OP_READ_CHUNK ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_META ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_CHUNK ||
        request->op == PARAM_SYNC_OP_RECOVERY ||
        request->op == PARAM_SYNC_OP_ABORT ||
        request->op == PARAM_SYNC_OP_FINISH);
}

void core2ParamSyncOwnerServiceInit(void)
{
    paramSyncMailboxRequest retainedRequest;
    chassisParamsPendingInfo pending;
    lastBootGeneration = 0u;
    lastRequestSequence = 0u;
    responseSequence = 0u;
    stagedAbortRequestValid = 0u;
    stagedAbortSubmitted = 0u;
    memset(&stagedAbortRequest, 0, sizeof(stagedAbortRequest));
    stagedFinishRequestValid = 0u;
    stagedFinishSubmitted = 0u;
    memset(&stagedFinishRequest, 0, sizeof(stagedFinishRequest));
    persistentPendingLocked = (uint8_t) (
        chassisParamsGetPending(&pending) != CHASSIS_PARAMS_SLOT_OK ||
        pending.valid != 0u);
    (void) core2ParamSyncOwnerBootGeneration();
    if (paramSyncMailboxTryReadRequest(&retainedRequest) != 0u &&
        retainedRequestMayResume(&retainedRequest) == 0u)
    {
        lastBootGeneration = retainedRequest.producerBootGeneration;
        lastRequestSequence = retainedRequest.sequence;
        if (retainedRequest.target == CORE2_PARAM_SYNC_TARGET)
            publish(&retainedRequest, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
    }
}

static void processRequest(const paramSyncMailboxRequest *input)
{
    paramSyncMailboxRequest request = *input;
    if (request.producerBootGeneration == lastBootGeneration &&
        request.sequence == lastRequestSequence) return;
    if (request.producerBootGeneration == lastBootGeneration &&
        (int32_t) (request.sequence - lastRequestSequence) <= 0) return;
    if (lastBootGeneration != 0u &&
        request.producerBootGeneration != lastBootGeneration)
    {
        if (producerBootChangeAllowed(&request) == 0u)
        {
            if (request.target == CORE2_PARAM_SYNC_TARGET)
                publish(&request, PARAM_SYNC_STATUS_BUSY, NULL, 0u, 0u);
            return;
        }
    }
    lastBootGeneration = request.producerBootGeneration;
    lastRequestSequence = request.sequence;
    if (request.target != CORE2_PARAM_SYNC_TARGET) return;
    if (!recoverActivationAfterOwnerBoot())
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
        case PARAM_SYNC_OP_PREPARE_VERIFY: handlePrepareVerify(&request); break;
        case PARAM_SYNC_OP_COMMIT: handleCommit(&request); break;
        case PARAM_SYNC_OP_ACTIVATE: handleActivate(&request); break;
        case PARAM_SYNC_OP_ABORT: handleAbort(&request); break;
        case PARAM_SYNC_OP_FINISH: handleFinish(&request); break;
        case PARAM_SYNC_OP_LOCK: handleLock(&request); break;
        default: publish(&request, PARAM_SYNC_STATUS_REJECTED, NULL, 0u, 0u); break;
    }
}

void core2ParamSyncOwnerServicePoll(void)
{
    paramSyncMailboxRequest request;
    if (paramSyncMailboxTryReadRequest(&request) != 0u)
        processRequest(&request);
    finishDeferredAbort();
    finishDeferredFinish();
    serviceStagedApply();
}
