#include "paramSyncOwnerService.h"

#include <stddef.h>
#include <string.h>

#include "coreDataTransfer.h"
#include "crc32Ieee.h"
#include "paramSyncGateway.h"
#include "paramSyncMailbox.h"
#include "paramSyncCoordinatorJournal.h"
#include "uartLinkProto.h"
#include "visionParams.h"
#include "visionParamsFlashSchemaInternal.h"

#define CORE1_SCHEMA_HASH             (0x279206BFu)
#define CORE1_ACTIVATE_ROLLBACK_MAGIC (0xA1B20000u)
#define PARAM_STAGE_NONE              (0u)
#define PARAM_STAGE_LIBRARY           (1u)
#define PARAM_STAGE_RUNTIME           (2u)

static uint32_t lastBoot, lastSequence, responseSequence;
#if defined(__ICCARM__)
__no_init uint32_t paramSyncOwnerBootRetained;
__no_init uint32_t paramSyncOwnerBootInverseRetained;
#else
static uint32_t paramSyncOwnerBootRetained;
static uint32_t paramSyncOwnerBootInverseRetained;
#endif
static uint32_t ownerBootGeneration;
static visionFlashBlobStruct stagedBlob;
static uint32_t stagedTransaction, stagedExpectedCrc;
static uint16_t stagedBytes, stagedReceived;
static uint8_t stagedSlot, stagedActive, stagedPrepared, stagedCommitted;
static uint8_t stagedKind, stagedApplied;
static uint8_t activationRecoveryChecked;
static uint8_t syncMutationLocked;
static uint8_t syncLockedSlot;
static uint32_t syncLockedTransaction;
static uint32_t lastFinishedTransaction;
static uint32_t lastAbortedTransaction;

enum
{
    PARAM_DIAG_JOURNAL_GET = 1u,
    PARAM_DIAG_JOURNAL_CONFLICT = 2u,
    PARAM_DIAG_JOURNAL_WRITE = 3u,
    PARAM_DIAG_FINISH_PREREQUISITE = 4u,
    PARAM_DIAG_LOCK_CONFLICT = 5u,
    PARAM_DIAG_PREPARE_SLOT = 6u,
    PARAM_DIAG_COMMIT_SLOT = 7u
};
#if defined(__ICCARM__)
__no_init uint32_t paramSyncActivationRollbackRetained;
__no_init uint32_t paramSyncActivationRollbackInverseRetained;
#else
static uint32_t paramSyncActivationRollbackRetained;
static uint32_t paramSyncActivationRollbackInverseRetained;
#endif

static uint8_t activationContext(uint8_t *oldSlot, uint8_t *newSlot)
{
    uint32_t word = paramSyncActivationRollbackRetained;
    if (paramSyncActivationRollbackInverseRetained != ~word ||
        (word & 0xFFFF0000u) != CORE1_ACTIVATE_ROLLBACK_MAGIC)
        return 0u;
    *oldSlot = (uint8_t) word;
    *newSlot = (uint8_t) (word >> 8);
    return (uint8_t) (*oldSlot >= 1u && *oldSlot <= 5u &&
                      *newSlot >= 1u && *newSlot <= 5u);
}

static void setActivationContext(uint8_t oldSlot, uint8_t newSlot)
{
    uint32_t word = CORE1_ACTIVATE_ROLLBACK_MAGIC |
                    (uint32_t) oldSlot | ((uint32_t) newSlot << 8);
    paramSyncActivationRollbackRetained = word;
    paramSyncActivationRollbackInverseRetained = ~word;
}

static void clearActivationContext(void)
{
    paramSyncActivationRollbackRetained = 0u;
    paramSyncActivationRollbackInverseRetained = UINT32_MAX;
}

static uint8_t rollbackActivation(void)
{
    uint8_t oldSlot, newSlot;
    (void) activationContext(&oldSlot, &newSlot);
    if (visionParamsAbortPendingActivation() != VISION_PARAMS_SLOT_OK) return 0u;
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
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

static uint32_t getOwnerBootGeneration(void)
{
    uint32_t previous;
    if (ownerBootGeneration != 0u) return ownerBootGeneration;
    previous = paramSyncOwnerBootRetained;
    if ((previous == 0u) ||
        (paramSyncOwnerBootInverseRetained != ~previous)) previous = 0u;
    previous++;
    if (previous == 0u) previous = 1u;
    paramSyncOwnerBootRetained = previous;
    paramSyncOwnerBootInverseRetained = ~previous;
    ownerBootGeneration = previous;
    return ownerBootGeneration;
}

static void encodeBlob(const visionParamsStruct *params, visionFlashBlobStruct *blob)
{
    memset(blob, 0, sizeof(*blob));
    blob->magic = VISION_FLASH_MAGIC;
    blob->version = VISION_FLASH_VERSION;
    blob->payloadBytes = sizeof(*blob);
    blob->param = *params;
    blob->crc = crc32IeeeCalc((const uint8_t *) blob, (uint32_t) offsetof(visionFlashBlobStruct, crc));
}

static uint8_t finishCoordinatorDecision(uint8_t operation,
    uint32_t transactionId)
{
    paramSyncCoordinatorDecision decision;
    if (!paramSyncCoordinatorJournalGet(&decision)) return 0u;
    if (!decision.valid) return 1u;
    if (decision.decision != operation ||
        decision.transactionId != transactionId) return 0u;
    return paramSyncCoordinatorJournalClear();
}

static uint8_t coordinatorAllowsFinish(uint32_t transactionId)
{
    paramSyncCoordinatorDecision decision;
    return (uint8_t) (paramSyncCoordinatorJournalGet(&decision) &&
        decision.valid && decision.decision == PARAM_SYNC_OP_FINISH &&
        decision.transactionId == transactionId);
}

static uint8_t coordinatorAllowsAbort(uint32_t transactionId)
{
    paramSyncCoordinatorDecision decision;
    return (uint8_t) (paramSyncCoordinatorJournalGet(&decision) &&
        (!decision.valid ||
         (decision.decision == PARAM_SYNC_OP_ABORT &&
          decision.transactionId == transactionId)));
}

static uint8_t producerBootChangeAllowed(
    const paramSyncMailboxRequest *request)
{
    paramSyncCoordinatorDecision decision;
    visionParamsPendingInfo pending;
    uint8_t oldSlot, newSlot;
    uint8_t activationPending;
    uint8_t transactionPending;
    uint32_t transactionId;

    if (!paramSyncCoordinatorJournalGet(&decision) ||
        visionParamsGetPending(&pending) != VISION_PARAMS_SLOT_OK) return 0u;
    activationPending = (uint8_t) (activationContext(&oldSlot, &newSlot) ||
        (pending.valid != 0u && pending.activationOnly != 0u));
    transactionPending = (uint8_t) (syncMutationLocked || stagedActive ||
        stagedPrepared || stagedCommitted || pending.valid || decision.valid);
    if ((activationPending == 0u) && (transactionPending == 0u)) return 1u;
    if ((request->op == PARAM_SYNC_OP_RECOVERY) &&
        (request->dataLength == 0u)) return 1u;
    if ((request->op != PARAM_SYNC_OP_FINISH &&
         request->op != PARAM_SYNC_OP_ABORT) ||
        (request->dataLength != 4u)) return 0u;

    transactionId = getU32(request->data);
    if (activationPending != 0u)
    {
        if ((transactionId != 0u) || stagedActive || stagedPrepared ||
            stagedCommitted) return 0u;
        if ((decision.valid != 0u) &&
            (request->op != decision.decision ||
             decision.transactionId != 0u)) return 0u;
        return 1u;
    }
    if ((pending.valid != 0u) &&
        (transactionId != pending.transactionId)) return 0u;
    if ((syncMutationLocked != 0u) &&
        (transactionId != syncLockedTransaction)) return 0u;
    if ((stagedActive || stagedPrepared || stagedCommitted) &&
        (transactionId != stagedTransaction)) return 0u;
    if ((decision.valid != 0u) &&
        (request->op != decision.decision ||
         transactionId != decision.transactionId)) return 0u;
    return 1u;
}

static uint8_t persistentMutationPending(void)
{
    visionParamsPendingInfo pending;
    visionParamsSlotStatus pendingStatus;
    uint8_t persistentPending = 1u;
    pendingStatus = visionParamsGetPending(&pending);
    /* GetPending 将 EMPTY 映射为 OK + valid=0；真实读取错误保持 fail-closed。 */
    if (pendingStatus == VISION_PARAMS_SLOT_OK)
        persistentPending = pending.valid;
    return persistentPending;
}

uint8_t paramSyncOwnerServiceMutationLocked(void)
{
    return (uint8_t) (syncMutationLocked || stagedActive || stagedPrepared ||
        stagedCommitted || persistentMutationPending());
}

static void clearStaging(void)
{
    memset(&stagedBlob, 0, sizeof(stagedBlob));
    stagedTransaction = 0u;
    stagedExpectedCrc = 0u;
    stagedBytes = 0u;
    stagedReceived = 0u;
    stagedSlot = 0u;
    stagedActive = 0u;
    stagedPrepared = 0u;
    stagedCommitted = 0u;
    stagedKind = PARAM_STAGE_NONE;
    stagedApplied = 0u;
}

static void clearMutationLock(void)
{
    syncMutationLocked = 0u;
    syncLockedSlot = 0u;
    syncLockedTransaction = 0u;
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

static void publish(const paramSyncMailboxRequest *request, uint8_t status,
    const uint8_t *data, uint16_t length, uint32_t crc)
{
    paramSyncMailboxResponse r;
    memset(&r, 0, sizeof(r));
    responseSequence++;
    if (!responseSequence) responseSequence = 1;
    r.producerBootGeneration = getOwnerBootGeneration();
    r.sequence = responseSequence;
    r.transactionId = request->transactionId;
    r.offset = request->offset;
    r.payloadCrc32 = crc;
    r.dataLength = length;
    r.op = request->op;
    r.slot = request->slot;
    r.target = request->target;
    r.status = status;
    if (data && length) memcpy(r.data, data, length);
    (void) paramSyncMailboxPublishResponse(&r);
}

static void publishDiagnostic(const paramSyncMailboxRequest *request,
    uint8_t status, uint8_t detail)
{
    publish(request, status, &detail, 1u, 0u);
}

static void publishCoordinatorConflict(const paramSyncMailboxRequest *request,
    const paramSyncCoordinatorDecision *current)
{
    uint8_t out[8u];
    out[0] = PARAM_DIAG_JOURNAL_CONFLICT;
    out[1] = current->decision;
    putU32(&out[2], current->transactionId);
    out[6] = current->targetMask;
    out[7] = current->slot;
    publish(request, PARAM_SYNC_STATUS_FAILED, out, sizeof(out), 0u);
}

static void handleReadMeta(const paramSyncMailboxRequest *request)
{
    uint8_t out[26];
    visionParamsLibraryMeta meta;
    visionParamsStruct params;
    visionFlashBlobStruct blob;
    uint32_t blobCrc = 0u;
    memset(&meta, 0, sizeof(meta));
    if (request->dataLength != 1u || request->data[0] < 1u || request->data[0] > 5u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    if (visionParamsInspectSlot(request->data[0], &meta) !=
        VISION_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    if (meta.state == VISION_PARAMS_LIBRARY_VALID)
    {
        if (visionParamsReadSlot(request->data[0], &params, NULL) !=
            VISION_PARAMS_SLOT_OK)
        {
            publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
            return;
        }
        encodeBlob(&params, &blob);
        blobCrc = blob.crc;
    }
    out[0] = 1u;
    out[1] = request->data[0];
    out[2] = meta.state;
    out[3] = 0u;
    putU32(&out[4], VISION_FLASH_VERSION);
    putU32(&out[8], meta.generation);
    putU32(&out[12], blobCrc);
    putU32(&out[16], meta.transactionId);
    putU32(&out[20], CORE1_SCHEMA_HASH);
    putU16(&out[24], sizeof(visionFlashBlobStruct));
    publish(request, PARAM_SYNC_STATUS_OK, out, sizeof(out), 0u);
}

static void handleReadRuntimeMeta(const paramSyncMailboxRequest *request)
{
    uint8_t out[32];
    visionParamsStruct runtime, active;
    visionParamsRuntimeMeta meta;
    visionFlashBlobStruct blob;

    if (request->dataLength != 0u ||
        visionParamsReadRuntime(&runtime, &meta) != VISION_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    encodeBlob(&runtime, &blob);
    visionParamsGetActive(&active);
    memset(out, 0, sizeof(out));
    out[0] = 1u;
    out[1] = meta.valid;
    out[2] = meta.bank;
    out[3] = meta.pending;
    out[4] = (uint8_t) (memcmp(&runtime, &active, sizeof(runtime)) != 0);
    out[5] = meta.sourceSlot;
    out[6] = meta.diagnosticFlags;
    putU32(&out[8], VISION_FLASH_VERSION);
    putU32(&out[12], meta.generation);
    putU32(&out[16], blob.crc);
    putU32(&out[20], meta.transactionId);
    putU32(&out[24], CORE1_SCHEMA_HASH);
    putU16(&out[28], sizeof(blob));
    publish(request, PARAM_SYNC_STATUS_OK, out, sizeof(out), 0u);
}

static void handleReadRuntimeChunk(const paramSyncMailboxRequest *request)
{
    visionParamsStruct params;
    visionFlashBlobStruct blob;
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
        visionParamsReadRuntime(&params, NULL) != VISION_PARAMS_SLOT_OK)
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
    visionParamsStruct params;
    visionParamsSlotMeta meta;
    visionFlashBlobStruct blob;
    uint8_t out[PARAM_SYNC_MAILBOX_DATA_MAX];
    uint8_t slot;
    uint16_t offset, length;
    if (request->dataLength != 5u)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    slot = request->data[0];
    offset = getU16(&request->data[1]);
    length = getU16(&request->data[3]);
    if (slot < 1u || slot > 5u || length == 0u || length > (PARAM_SYNC_MAILBOX_DATA_MAX - 5u) ||
        offset >= sizeof(blob) || ((uint32_t) offset + length) > sizeof(blob) ||
        visionParamsReadSlot(slot, &params, &meta) != VISION_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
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
    visionParamsStruct active;
    visionFlashBlobStruct blob;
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
    visionParamsGetActive(&active);
    encodeBlob(&active, &blob);
    if (visionParamsPrepareSlot(slot, &active, transactionId) !=
        VISION_PARAMS_SLOT_OK)
    {
        publishDiagnostic(request, PARAM_SYNC_STATUS_FAILED,
            PARAM_DIAG_PREPARE_SLOT);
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
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, blob.crc);
}

static void handlePrepareRuntime(const paramSyncMailboxRequest *request)
{
    uint8_t slot;
    uint32_t transactionId;
    visionParamsSlotStatus status;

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
    status = visionParamsPrepareRuntimeFromSlot(slot, transactionId);
    if (status != VISION_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    clearStaging();
    stagedSlot = slot;
    stagedTransaction = transactionId;
    stagedPrepared = 1u;
    stagedKind = PARAM_STAGE_RUNTIME;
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
        visionParamsCommitRuntime(transactionId) != VISION_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    stagedCommitted = 1u;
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
    if (stagedApplied == 0u &&
        visionParamsApplyPreparedRuntime(transactionId) !=
            VISION_PARAMS_SLOT_OK)
    {
        publish(request, PARAM_SYNC_STATUS_FAILED, NULL, 0u, 0u);
        return;
    }
    stagedApplied = 1u;
    publish(request, PARAM_SYNC_STATUS_OK, NULL, 0u, 0u);
}

static void handlePrepareBegin(const paramSyncMailboxRequest *r)
{
    uint32_t transactionId = r->dataLength == 19u ?
        getU32(&r->data[1]) : 0u;
    if (r->dataLength != 19u || r->data[0] < 1u || r->data[0] > 5u ||
        transactionId == 0u || transactionId == UINT32_MAX ||
        getU32(&r->data[5]) != VISION_FLASH_VERSION ||
        getU32(&r->data[9]) != CORE1_SCHEMA_HASH ||
        getU16(&r->data[17]) != sizeof(stagedBlob))
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    if (stagedPrepared || stagedCommitted)
    {
        if (visionParamsAbortPreparedSlot(stagedTransaction) != VISION_PARAMS_SLOT_OK)
        {
            publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
    }
    clearStaging();
    memset(&stagedBlob, 0, sizeof(stagedBlob));
    stagedSlot = r->data[0];
    stagedTransaction = transactionId;
    stagedExpectedCrc = getU32(&r->data[13]);
    stagedBytes = getU16(&r->data[17]);
    stagedReceived = 0u;
    stagedActive = 1u;
    stagedPrepared = 0u;
    stagedCommitted = 0u;
    stagedKind = PARAM_STAGE_LIBRARY;
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static void handlePrepareChunk(const paramSyncMailboxRequest *r)
{
    uint8_t slot;
    uint16_t offset, length;
    if (!stagedActive || r->dataLength < 5u)
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    slot = r->data[0];
    offset = getU16(&r->data[1]);
    length = getU16(&r->data[3]);
    if (slot != stagedSlot || offset != stagedReceived || length != (uint16_t) (r->dataLength - 5u) ||
        ((uint32_t) offset + length) > stagedBytes)
    {
        stagedActive = 0u;
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    memcpy(((uint8_t *) &stagedBlob) + offset, &r->data[5], length);
    stagedReceived = (uint16_t) (stagedReceived + length);
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static void handlePrepareFinish(const paramSyncMailboxRequest *r)
{
    uint32_t computed;
    if (!stagedActive || r->dataLength != 1u || r->data[0] != stagedSlot || stagedReceived != stagedBytes ||
        stagedBlob.magic != VISION_FLASH_MAGIC || stagedBlob.version != VISION_FLASH_VERSION ||
        stagedBlob.payloadBytes != sizeof(stagedBlob))
    {
        stagedActive = 0u;
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    computed = crc32IeeeCalc((const uint8_t *) &stagedBlob, (uint32_t) offsetof(visionFlashBlobStruct, crc));
    if (computed != stagedBlob.crc || computed != stagedExpectedCrc ||
        visionParamsPrepareSlot(stagedSlot, &stagedBlob.param, stagedTransaction) != VISION_PARAMS_SLOT_OK)
    {
        stagedActive = 0u;
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    stagedActive = 0u;
    stagedPrepared = 1u;
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, computed);
}

static void handleCommit(const paramSyncMailboxRequest *r)
{
    uint8_t slot;
    uint32_t transactionId;
    if (r->dataLength != 5u || r->data[0] < 1u || r->data[0] > 5u)
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    slot = r->data[0];
    transactionId = getU32(&r->data[1]);
    if (stagedKind != PARAM_STAGE_LIBRARY || !stagedPrepared ||
        slot != stagedSlot || transactionId != stagedTransaction)
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    if (!stagedCommitted &&
        visionParamsCommitPreparedSlot(slot, transactionId, 0u) != VISION_PARAMS_SLOT_OK)
    {
        publishDiagnostic(r, PARAM_SYNC_STATUS_FAILED,
            PARAM_DIAG_COMMIT_SLOT);
        return;
    }
    stagedCommitted = 1u;
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static void handleActivate(const paramSyncMailboxRequest *r)
{
    uint8_t slot;
    uint8_t oldSlot, pendingSlot;
    uint32_t transactionId;
    if (r->dataLength != 5u || r->data[0] < 1u || r->data[0] > 5u)
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    slot = r->data[0];
    transactionId = getU32(&r->data[1]);
    if (transactionId == 0u)
    {
        if (!syncMutationLocked || syncLockedSlot != slot || stagedActive ||
            stagedPrepared || stagedCommitted)
        {
            publish(r, PARAM_SYNC_STATUS_BUSY, 0, 0, 0);
            return;
        }
        if (activationContext(&oldSlot, &pendingSlot))
        {
            publish(r, pendingSlot == slot ? PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_BUSY, 0, 0, 0);
            return;
        }
        oldSlot = visionParamsGetActiveSlot();
        if (oldSlot < 1u || oldSlot > 5u)
        {
            publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
        setActivationContext(oldSlot, slot);
    }
    if ((transactionId != 0u &&
            (!stagedCommitted || transactionId != stagedTransaction || slot != stagedSlot)) ||
        (transactionId == 0u ? visionParamsActivateSlotPending(slot) :
            visionParamsActivatePreparedSlot(slot, transactionId)) !=
                VISION_PARAMS_SLOT_OK)
    {
        if (transactionId == 0u) (void) rollbackActivation();
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static void handleAbort(const paramSyncMailboxRequest *r)
{
    uint32_t transactionId;
    if (r->dataLength != 4u)
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    transactionId = getU32(r->data);
    if (transactionId == 0u)
    {
        uint8_t ok = (uint8_t) (
            finishCoordinatorDecision(PARAM_SYNC_OP_ABORT, 0u) &&
            rollbackActivation());
        if (ok) clearMutationLock();
        publish(r, ok ? PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    if (!stagedActive && !stagedPrepared && !stagedCommitted &&
        transactionId == lastAbortedTransaction)
    {
        publish(r, finishCoordinatorDecision(PARAM_SYNC_OP_ABORT,
            transactionId) ? PARAM_SYNC_STATUS_OK :
            PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    if (!stagedActive && !stagedPrepared && !stagedCommitted)
    {
        visionParamsPendingInfo pending;
        if (visionParamsGetPending(&pending) != VISION_PARAMS_SLOT_OK)
        {
            publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
        if (!pending.valid)
        {
            lastAbortedTransaction = transactionId;
            clearStaging();
            clearMutationLock();
            publish(r, finishCoordinatorDecision(PARAM_SYNC_OP_ABORT,
                transactionId) ? PARAM_SYNC_STATUS_OK :
                PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
    }
    if ((stagedActive || stagedPrepared || stagedCommitted) &&
        transactionId != stagedTransaction)
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    if (!coordinatorAllowsAbort(transactionId))
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    if (visionParamsAbortPreparedSlot(transactionId) != VISION_PARAMS_SLOT_OK)
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    lastAbortedTransaction = transactionId;
    clearStaging();
    clearMutationLock();
    if (!finishCoordinatorDecision(PARAM_SYNC_OP_ABORT, transactionId))
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static void handleFinish(const paramSyncMailboxRequest *r)
{
    uint32_t transactionId;
    if (r->dataLength != 4u)
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    transactionId = getU32(r->data);
    if (transactionId == 0u)
    {
        visionParamsPendingInfo pending;
        if (visionParamsGetPending(&pending) != VISION_PARAMS_SLOT_OK)
        {
            publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
        if (!pending.valid)
        {
            clearActivationContext();
            clearMutationLock();
            publish(r, finishCoordinatorDecision(PARAM_SYNC_OP_FINISH, 0u) ?
                PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
        if (!pending.activationOnly || !coordinatorAllowsFinish(0u) ||
            visionParamsFinishPendingActivation() != VISION_PARAMS_SLOT_OK)
        {
            publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
        clearActivationContext();
        clearMutationLock();
        publish(r, finishCoordinatorDecision(PARAM_SYNC_OP_FINISH, 0u) ?
            PARAM_SYNC_STATUS_OK : PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    if (!stagedActive && !stagedPrepared && !stagedCommitted &&
        transactionId == lastFinishedTransaction)
    {
        publish(r, finishCoordinatorDecision(PARAM_SYNC_OP_FINISH,
            transactionId) ? PARAM_SYNC_STATUS_OK :
            PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    if ((stagedActive || stagedPrepared || stagedCommitted) &&
        transactionId != stagedTransaction)
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    {
        visionParamsPendingInfo pending;
        if (visionParamsGetPending(&pending) != VISION_PARAMS_SLOT_OK ||
            (pending.valid && !coordinatorAllowsFinish(transactionId)))
        {
            publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
        if (!pending.valid && !stagedActive && !stagedPrepared && !stagedCommitted)
        {
            lastFinishedTransaction = transactionId;
            clearStaging();
            clearMutationLock();
            publish(r, finishCoordinatorDecision(PARAM_SYNC_OP_FINISH,
                transactionId) ? PARAM_SYNC_STATUS_OK :
                PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
            return;
        }
    }
    if ((stagedKind == PARAM_STAGE_LIBRARY && stagedCommitted == 0u) ||
        (stagedKind == PARAM_STAGE_RUNTIME &&
         (stagedCommitted == 0u || stagedApplied == 0u)) ||
        visionParamsFinishPreparedSlot(transactionId) != VISION_PARAMS_SLOT_OK)
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    lastFinishedTransaction = transactionId;
    clearStaging();
    clearMutationLock();
    if (!finishCoordinatorDecision(PARAM_SYNC_OP_FINISH, transactionId))
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static void handleDecide(const paramSyncMailboxRequest *r)
{
    uint8_t operation, slot, targetMask;
    uint32_t transactionId;
    visionParamsPendingInfo pending;
    paramSyncCoordinatorDecision current;
    if (r->dataLength != 7u)
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    operation = r->data[0];
    slot = r->data[1];
    transactionId = getU32(&r->data[2]);
    targetMask = r->data[6];
    if (slot > 5u || targetMask == 0u ||
        (targetMask & ~0x1Fu) != 0u)
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    if (!paramSyncCoordinatorJournalGet(&current))
    {
        publishDiagnostic(r, PARAM_SYNC_STATUS_FAILED,
            PARAM_DIAG_JOURNAL_GET);
        return;
    }
    if (operation == PARAM_SYNC_OP_ABORT)
    {
        if (current.valid &&
            (current.decision != PARAM_SYNC_OP_ABORT ||
             current.transactionId != transactionId || current.slot != slot))
        {
            publishCoordinatorConflict(r, &current);
            return;
        }
        if (!paramSyncCoordinatorJournalWrite(operation, transactionId,
                targetMask, slot))
        {
            publishDiagnostic(r, PARAM_SYNC_STATUS_FAILED,
                PARAM_DIAG_JOURNAL_WRITE);
            return;
        }
    }
    else if (operation == PARAM_SYNC_OP_FINISH)
    {
        if (targetMask != 0x1Fu ||
            visionParamsGetPending(&pending) != VISION_PARAMS_SLOT_OK ||
            !pending.valid || pending.slot != slot ||
            ((transactionId == 0u) ? (!pending.activationOnly) :
                (pending.activationOnly || pending.transactionId != transactionId)) ||
            (current.valid && current.transactionId != transactionId))
        {
            publishDiagnostic(r, PARAM_SYNC_STATUS_FAILED,
                PARAM_DIAG_FINISH_PREREQUISITE);
            return;
        }
        if (!paramSyncCoordinatorJournalWrite(operation, transactionId,
                targetMask, slot))
        {
            publishDiagnostic(r, PARAM_SYNC_STATUS_FAILED,
                PARAM_DIAG_JOURNAL_WRITE);
            return;
        }
    }
    else
    {
        publish(r, PARAM_SYNC_STATUS_INVALID, 0, 0, 0);
        return;
    }
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static void handleRecovery(const paramSyncMailboxRequest *r)
{
    uint8_t out[7];
    paramSyncCoordinatorDecision decision;
    visionParamsPendingInfo pending;
    if (r->dataLength != 0u ||
        !paramSyncCoordinatorJournalGet(&decision) ||
        visionParamsGetPending(&pending) != VISION_PARAMS_SLOT_OK)
    {
        publish(r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    memset(out, 0, sizeof(out));
    if (decision.valid)
    {
        out[0] = decision.decision;
        putU32(&out[1], decision.transactionId);
        out[5] = decision.targetMask;
        out[6] = decision.slot;
    }
    else if (pending.valid)
    {
        out[0] = PARAM_SYNC_OP_ABORT;
        putU32(&out[1], pending.activationOnly ? 0u : pending.transactionId);
        out[5] = 0x1Fu;
        out[6] = pending.slot;
    }
    publish(r, PARAM_SYNC_STATUS_OK, out, sizeof(out), 0u);
}

static void handleLock(const paramSyncMailboxRequest *r)
{
    uint8_t oldSlot, newSlot;
    uint32_t transactionId = (r->dataLength == 5u) ?
        getU32(&r->data[1]) : 0u;
    if (r->dataLength != 5u || r->data[0] > 5u ||
        transactionId == 0u || transactionId == UINT32_MAX ||
        (syncMutationLocked && (syncLockedSlot != r->data[0] ||
         syncLockedTransaction != transactionId)) ||
        stagedActive || stagedPrepared || stagedCommitted ||
        persistentMutationPending() ||
        activationContext(&oldSlot, &newSlot))
    {
        publishDiagnostic(r, PARAM_SYNC_STATUS_BUSY,
            PARAM_DIAG_LOCK_CONFLICT);
        return;
    }
    syncMutationLocked = 1u;
    syncLockedSlot = r->data[0];
    syncLockedTransaction = transactionId;
    publish(r, PARAM_SYNC_STATUS_OK, 0, 0, 0);
}

static uint8_t retainedRequestMayResume(
    const paramSyncMailboxRequest *request)
{
    if (request->target != 1u) return 0u;
    return (uint8_t) (request->op == PARAM_SYNC_OP_QUERY ||
        request->op == PARAM_SYNC_OP_READ_META ||
        request->op == PARAM_SYNC_OP_READ_CHUNK ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_META ||
        request->op == PARAM_SYNC_OP_READ_RUNTIME_CHUNK ||
        request->op == PARAM_SYNC_OP_RECOVERY ||
        request->op == PARAM_SYNC_OP_ABORT ||
        request->op == PARAM_SYNC_OP_FINISH ||
        request->op == PARAM_SYNC_OP_DECIDE);
}

void paramSyncOwnerServiceInit(void)
{
    paramSyncMailboxRequest retainedRequest;
    lastBoot = 0u;
    lastSequence = 0u;
    responseSequence = 0u;
    (void) getOwnerBootGeneration();
    if (paramSyncMailboxTryReadRequest(&retainedRequest) != 0u &&
        retainedRequestMayResume(&retainedRequest) == 0u)
    {
        lastBoot = retainedRequest.producerBootGeneration;
        lastSequence = retainedRequest.sequence;
        if (retainedRequest.target == 1u)
            publish(&retainedRequest, PARAM_SYNC_STATUS_BUSY, 0, 0, 0);
    }
}

void paramSyncOwnerServicePoll(void)
{
    paramSyncMailboxRequest r;
    if (!paramSyncMailboxTryReadRequest(&r)) return;
    if (r.producerBootGeneration == lastBoot && r.sequence == lastSequence) return;
    if (r.producerBootGeneration == lastBoot &&
        (int32_t) (r.sequence - lastSequence) <= 0) return;
    if (lastBoot != 0u && r.producerBootGeneration != lastBoot)
    {
        if (producerBootChangeAllowed(&r) == 0u)
        {
            if (r.target == 1u) publish(&r, PARAM_SYNC_STATUS_BUSY, 0, 0, 0);
            return;
        }
    }
    lastBoot = r.producerBootGeneration;
    lastSequence = r.sequence;
    if (r.target != 1u) return;
    if (!recoverActivationAfterOwnerBoot())
    {
        publish(&r, PARAM_SYNC_STATUS_FAILED, 0, 0, 0);
        return;
    }
    switch (r.op)
    {
        case PARAM_SYNC_OP_READ_META: handleReadMeta(&r); break;
        case PARAM_SYNC_OP_READ_CHUNK: handleReadChunk(&r); break;
        case PARAM_SYNC_OP_READ_RUNTIME_META: handleReadRuntimeMeta(&r); break;
        case PARAM_SYNC_OP_READ_RUNTIME_CHUNK: handleReadRuntimeChunk(&r); break;
        case PARAM_SYNC_OP_PREPARE_LIBRARY_FROM_LIVE:
            handlePrepareLibraryFromLive(&r); break;
        case PARAM_SYNC_OP_PREPARE_RUNTIME_FROM_SLOT:
            handlePrepareRuntime(&r); break;
        case PARAM_SYNC_OP_COMMIT_RUNTIME: handleCommitRuntime(&r); break;
        case PARAM_SYNC_OP_APPLY_RUNTIME: handleApplyRuntime(&r); break;
        case PARAM_SYNC_OP_PREPARE_BEGIN: handlePrepareBegin(&r); break;
        case PARAM_SYNC_OP_PREPARE_CHUNK: handlePrepareChunk(&r); break;
        case PARAM_SYNC_OP_PREPARE_VERIFY: handlePrepareFinish(&r); break;
        case PARAM_SYNC_OP_COMMIT: handleCommit(&r); break;
        case PARAM_SYNC_OP_ACTIVATE: handleActivate(&r); break;
        case PARAM_SYNC_OP_ABORT: handleAbort(&r); break;
        case PARAM_SYNC_OP_FINISH: handleFinish(&r); break;
        case PARAM_SYNC_OP_LOCK: handleLock(&r); break;
        case PARAM_SYNC_OP_DECIDE: handleDecide(&r); break;
        case PARAM_SYNC_OP_RECOVERY: handleRecovery(&r); break;
        default: publish(&r, PARAM_SYNC_STATUS_REJECTED, 0, 0, 0); break;
    }
}
