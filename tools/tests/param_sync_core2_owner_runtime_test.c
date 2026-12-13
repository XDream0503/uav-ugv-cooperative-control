
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../core2_cyt4bb7/project/code/comm/chassisLinkInternal.h"
#include "../../core2_cyt4bb7/project/code/app/paramSyncOwnerService.c"

static chassisParamsRuntimeMeta fakeRuntimeMeta;
static chassisParamsPendingInfo fakePending;
static paramSyncMailboxRequest fakeRequest;
static uint8_t lastStatus;
static uint8_t applyCount;
static uint8_t submitCount;
static uint8_t finishCount;
static uint8_t abortCount;
static uint8_t readRuntimeCount;
static uint8_t submitSucceeds;
static uint8_t fakeRequestReady;
static uint8_t fakeOwnerSafe;
static uint8_t fakeParamsApplied;

uint8_t paramSyncMailboxPublishResponse(const paramSyncMailboxResponse *response)
{
    lastStatus = response->status;
    return 1u;
}

chassisParamsSlotStatus chassisParamsGetRuntimeMeta(
    chassisParamsRuntimeMeta *meta)
{
    *meta = fakeRuntimeMeta;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsGetPending(
    chassisParamsPendingInfo *pending)
{
    *pending = fakePending;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsApplyPreparedRuntime(
    uint32_t transactionId, chassisParamStruct *candidate)
{
    assert(fakePending.active != 0u);
    assert(fakePending.activationOnly != 0u ||
        fakePending.transactionId == transactionId);
    memset(candidate, 0, sizeof(*candidate));
    applyCount++;
    return CHASSIS_PARAMS_SLOT_OK;
}

uint8_t core2RuntimeSubmitParams(const chassisParamStruct *candidate)
{
    (void) candidate;
    submitCount++;
    return submitSucceeds;
}

uint8_t core2RuntimeParamsApplyReady(void) { return fakeOwnerSafe; }
uint8_t core2RuntimeParamsApplied(void) { return fakeParamsApplied; }

chassisParamsSlotStatus chassisParamsFinishPreparedSlot(uint32_t transactionId)
{
    assert(fakePending.active == 0u || submitCount != 0u);
    (void) transactionId;
    finishCount++;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsFinishPendingActivation(void)
{
    assert(fakePending.active == 0u || submitCount != 0u);
    finishCount++;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsAbortPreparedSlot(uint32_t transactionId)
{
    (void) transactionId;
    abortCount++;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsReadRuntime(chassisParamStruct *params,
    chassisParamsRuntimeMeta *meta)
{
    memset(params, 0, sizeof(*params));
    if (meta != NULL) *meta = fakeRuntimeMeta;
    readRuntimeCount++;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsAbortPendingActivation(
    chassisParamStruct *params)
{
    memset(params, 0, sizeof(*params));
    abortCount++;
    return CHASSIS_PARAMS_SLOT_OK;
}

uint8_t paramSyncMailboxTryReadRequest(paramSyncMailboxRequest *request)
{
    if (fakeRequestReady == 0u) return 0u;
    *request = fakeRequest;
    fakeRequestReady = 0u;
    return 1u;
}

uint8_t core2RuntimeParamSlotsSafe(void) { return fakeOwnerSafe; }

uint32_t crc32IeeeCalc(const uint8_t *data, uint32_t length)
{
    (void) data;
    (void) length;
    return 0u;
}

void chassisParamsSanitize(chassisParamStruct *params) { (void) params; }

void chassisParamsGetActive(chassisParamStruct *params)
{
    memset(params, 0, sizeof(*params));
}

uint8_t chassisParamsGetActiveSlot(void) { return 1u; }

chassisParamsSlotStatus chassisParamsReadSlot(uint8_t slot,
    chassisParamStruct *params, chassisParamsSlotMeta *meta)
{
    (void) slot;
    memset(params, 0, sizeof(*params));
    if (meta != NULL) memset(meta, 0, sizeof(*meta));
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsInspectSlot(uint8_t slot,
    chassisParamsLibraryMeta *meta)
{
    (void) slot;
    memset(meta, 0, sizeof(*meta));
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsPrepareSlot(uint8_t slot,
    const chassisParamStruct *params, uint32_t transactionId)
{
    (void) slot; (void) params; (void) transactionId;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsCommitPreparedSlot(uint8_t slot,
    uint32_t transactionId, uint8_t activate)
{
    (void) slot; (void) transactionId; (void) activate;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsActivatePreparedSlot(uint8_t slot,
    uint32_t transactionId, chassisParamStruct *params)
{
    (void) slot; (void) transactionId;
    memset(params, 0, sizeof(*params));
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsActivateSlotPending(uint8_t slot,
    chassisParamStruct *params)
{
    (void) slot;
    memset(params, 0, sizeof(*params));
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsPrepareRuntimeFromSlot(uint8_t slot,
    uint32_t transactionId)
{
    (void) slot; (void) transactionId;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsPrepareRuntimeDefaults(
    uint32_t transactionId)
{
    (void) transactionId;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsCommitRuntime(uint32_t transactionId)
{
    (void) transactionId;
    return CHASSIS_PARAMS_SLOT_OK;
}

static paramSyncMailboxRequest makeDecisionRequest(uint8_t op,
    uint32_t transactionId)
{
    paramSyncMailboxRequest request;
    memset(&request, 0, sizeof(request));
    request.op = op;
    request.target = CORE2_PARAM_SYNC_TARGET;
    request.dataLength = 4u;
    putU32(request.data, transactionId);
    return request;
}

static paramSyncMailboxRequest makeReadMetaRequest(uint32_t boot,
    uint32_t sequence)
{
    paramSyncMailboxRequest request;
    memset(&request, 0, sizeof(request));
    request.producerBootGeneration = boot;
    request.sequence = sequence;
    request.op = PARAM_SYNC_OP_READ_META;
    request.target = CORE2_PARAM_SYNC_TARGET;
    request.dataLength = 1u;
    request.data[0] = 1u;
    return request;
}

static void pollRequest(const paramSyncMailboxRequest *request)
{
    fakeRequest = *request;
    fakeRequestReady = 1u;
    core2ParamSyncOwnerServicePoll();
    assert(fakeRequestReady == 0u);
}

static void resetHarness(void)
{
    memset(&fakeRuntimeMeta, 0, sizeof(fakeRuntimeMeta));
    memset(&fakePending, 0, sizeof(fakePending));
    lastStatus = 0xFFu;
    applyCount = 0u;
    submitCount = 0u;
    finishCount = 0u;
    abortCount = 0u;
    readRuntimeCount = 0u;
    submitSucceeds = 1u;
    fakeRequestReady = 0u;
    fakeOwnerSafe = 1u;
    fakeParamsApplied = 1u;
    stagedActive = 0u;
    stagedPrepared = 0u;
    stagedCommitted = 0u;
    stagedKind = PARAM_STAGE_NONE;
    stagedApplied = 0u;
    stagedApplyRequestValid = 0u;
    stagedApplySubmitted = 0u;
    stagedAbortRequestValid = 0u;
    stagedAbortSubmitted = 0u;
    stagedFinishRequestValid = 0u;
    stagedFinishSubmitted = 0u;
    stagedTransaction = 0u;
    lastFinishedTransaction = 0u;
    lastAbortedTransaction = 0u;
    lastBootGeneration = 0u;
    lastRequestSequence = 0u;
    responseSequence = 0u;
    ownerBootGeneration = 0u;
    clearMutationLock();
    persistentPendingLocked = 0u;
    clearActivationContext();
}

static paramSyncMailboxRequest makeApplyRequest(uint8_t slot,
    uint32_t transactionId)
{
    paramSyncMailboxRequest request;
    memset(&request, 0, sizeof(request));
    request.op = PARAM_SYNC_OP_APPLY_RUNTIME;
    request.target = CORE2_PARAM_SYNC_TARGET;
    request.dataLength = 5u;
    request.data[0] = slot;
    putU32(&request.data[1], transactionId);
    return request;
}

static void testRuntimeApplyWaitsForSafeControllerReinit(void)
{
    const uint32_t transactionId = 0x10203040u;
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    stagedPrepared = 1u;
    stagedCommitted = 1u;
    stagedKind = PARAM_STAGE_RUNTIME;
    stagedSlot = 4u;
    stagedTransaction = transactionId;
    syncMutationLocked = 1u;
    syncLockedSlot = 4u;
    syncLockedTransaction = transactionId;
    fakeOwnerSafe = 0u;
    fakeParamsApplied = 0u;
    request = makeApplyRequest(4u, transactionId);

    handleApplyRuntime(&request);
    assert(lastStatus == 0xFFu);
    assert(stagedApplyRequestValid != 0u);
    serviceStagedApply();
    assert(applyCount == 0u && submitCount == 0u);

    fakeOwnerSafe = 1u;
    serviceStagedApply();
    assert(applyCount == 1u && submitCount == 1u);
    assert(lastStatus == 0xFFu && stagedApplied == 0u);
    serviceStagedApply();
    assert(applyCount == 1u && submitCount == 1u);

    fakeParamsApplied = 1u;
    serviceStagedApply();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(stagedApplied != 0u && stagedApplyRequestValid == 0u);

    lastStatus = 0xFFu;
    handleApplyRuntime(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(applyCount == 1u && submitCount == 1u);
}

static void testPersistentPendingParticipatesInMutationLock(void)
{
    resetHarness();
    assert(core2ParamSyncOwnerServiceMutationLocked() == 0u);
    persistentPendingLocked = 1u;
    assert(core2ParamSyncOwnerServiceMutationLocked() != 0u);
}

static void testRuntimeAbortWaitsForRollbackControllerReinit(void)
{
    const uint32_t transactionId = 0x50607080u;
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    stagedPrepared = 1u;
    stagedCommitted = 1u;
    stagedKind = PARAM_STAGE_RUNTIME;
    stagedTransaction = transactionId;
    syncMutationLocked = 1u;
    syncLockedTransaction = transactionId;
    persistentPendingLocked = 1u;
    fakeOwnerSafe = 0u;
    fakeParamsApplied = 0u;
    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, transactionId);

    handleAbort(&request);
    assert(lastStatus == 0xFFu);
    assert(submitCount == 0u && abortCount == 0u);
    assert(stagedAbortRequestValid != 0u);
    assert(core2ParamSyncOwnerServiceMutationLocked() != 0u);

    handleAbort(&request);
    assert(submitCount == 0u && abortCount == 0u);
    finishDeferredAbort();
    assert(submitCount == 0u && abortCount == 0u);

    fakeOwnerSafe = 1u;
    finishDeferredAbort();
    assert(submitCount == 1u && abortCount == 0u);
    assert(abortCount == 0u);

    fakeParamsApplied = 1u;
    finishDeferredAbort();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(abortCount == 1u);
    assert(stagedAbortRequestValid == 0u);
    assert(core2ParamSyncOwnerServiceMutationLocked() == 0u);
}

static void testRecoveredFinishWaitsForSafeAppliedState(void)
{
    const uint32_t transactionId = 0x61728394u;
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    persistentPendingLocked = 1u;
    fakeOwnerSafe = 0u;
    fakeParamsApplied = 0u;
    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, transactionId);

    handleFinish(&request);
    finishDeferredFinish();
    assert(applyCount == 0u && submitCount == 0u && finishCount == 0u);
    handleFinish(&request);
    assert(applyCount == 0u && submitCount == 0u);

    fakeOwnerSafe = 1u;
    finishDeferredFinish();
    assert(applyCount == 1u && submitCount == 1u && finishCount == 0u);
    finishDeferredFinish();
    assert(applyCount == 1u && submitCount == 1u);
    fakeParamsApplied = 1u;
    finishDeferredFinish();
    assert(lastStatus == PARAM_SYNC_STATUS_OK && finishCount == 1u);
    assert(core2ParamSyncOwnerServiceMutationLocked() == 0u);
}

static void testActivationFinishWaitsForSafeAppliedState(void)
{
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.activationOnly = 1u;
    persistentPendingLocked = 1u;
    fakeOwnerSafe = 0u;
    fakeParamsApplied = 0u;
    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, 0u);

    handleFinish(&request);
    finishDeferredFinish();
    assert(applyCount == 0u && submitCount == 0u && finishCount == 0u);
    fakeOwnerSafe = 1u;
    finishDeferredFinish();
    assert(applyCount == 1u && submitCount == 1u && finishCount == 0u);
    fakeParamsApplied = 1u;
    finishDeferredFinish();
    assert(lastStatus == PARAM_SYNC_STATUS_OK && finishCount == 1u);
}

static void testActivationAbortWaitsForSafeAppliedState(void)
{
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.activationOnly = 1u;
    persistentPendingLocked = 1u;
    fakeOwnerSafe = 0u;
    fakeParamsApplied = 0u;
    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, 0u);

    handleAbort(&request);
    finishDeferredAbort();
    assert(readRuntimeCount == 0u && submitCount == 0u && abortCount == 0u);
    handleAbort(&request);
    assert(readRuntimeCount == 0u && submitCount == 0u);
    fakeOwnerSafe = 1u;
    finishDeferredAbort();
    assert(readRuntimeCount == 1u && submitCount == 1u && abortCount == 0u);
    fakeParamsApplied = 1u;
    finishDeferredAbort();
    assert(lastStatus == PARAM_SYNC_STATUS_OK && abortCount == 1u);
}

static void testQueuedAbortPreemptsApplyBeforeDeferredService(void)
{
    const uint32_t transactionId = 0x718293A4u;
    paramSyncMailboxRequest applyRequest;
    paramSyncMailboxRequest abortRequest;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    stagedPrepared = 1u;
    stagedCommitted = 1u;
    stagedKind = PARAM_STAGE_RUNTIME;
    stagedSlot = 3u;
    stagedTransaction = transactionId;
    syncMutationLocked = 1u;
    syncLockedSlot = 3u;
    syncLockedTransaction = transactionId;
    persistentPendingLocked = 1u;
    fakeOwnerSafe = 0u;
    fakeParamsApplied = 0u;
    applyRequest = makeApplyRequest(3u, transactionId);
    handleApplyRuntime(&applyRequest);
    assert(stagedApplyRequestValid != 0u);

    abortRequest = makeDecisionRequest(PARAM_SYNC_OP_ABORT, transactionId);
    abortRequest.producerBootGeneration = 1u;
    abortRequest.sequence = 1u;
    pollRequest(&abortRequest);
    assert(stagedApplyRequestValid == 0u);
    assert(stagedAbortRequestValid != 0u);
    assert(applyCount == 0u && submitCount == 0u);

    fakeOwnerSafe = 1u;
    core2ParamSyncOwnerServicePoll();
    assert(applyCount == 0u && readRuntimeCount == 1u && submitCount == 1u);
    fakeParamsApplied = 1u;
    core2ParamSyncOwnerServicePoll();
    assert(lastStatus == PARAM_SYNC_STATUS_OK && abortCount == 1u);
}

static void testOwnerInitRestoresLibraryPendingLock(void)
{
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 0u;
    core2ParamSyncOwnerServiceInit();
    assert(core2ParamSyncOwnerServiceMutationLocked() != 0u);
}

static void testBridgeBootGenerationUsesValidatedRetainedPair(void)
{
    uint32_t inverse;
    uint32_t next;

    next = chassisLinkNextParamBridgeBootGeneration(0u, 0u, &inverse);
    assert(next == 1u && inverse == ~1u);
    next = chassisLinkNextParamBridgeBootGeneration(next, inverse, &inverse);
    assert(next == 2u && inverse == ~2u);
    next = chassisLinkNextParamBridgeBootGeneration(41u, ~41u, &inverse);
    assert(next == 42u && inverse == ~42u);
    next = chassisLinkNextParamBridgeBootGeneration(41u, 0u, &inverse);
    assert(next == 1u && inverse == ~1u);
    next = chassisLinkNextParamBridgeBootGeneration(UINT32_MAX, 0u, &inverse);
    assert(next == 1u && inverse == ~1u);
}

static void testOwnerBootGenerationUsesValidatedRetainedPair(void)
{
    uint32_t firstBoot;

    resetHarness();
    core2ParamSyncOwnerBootRetained = 0u;
    core2ParamSyncOwnerBootInverseRetained = 0u;
    firstBoot = core2ParamSyncOwnerBootGeneration();
    assert(firstBoot == 1u);
    assert(core2ParamSyncOwnerBootRetained == firstBoot);
    assert(core2ParamSyncOwnerBootInverseRetained == ~firstBoot);

    /* 模拟Core2请求方重启：协调器未参与，序号可回1而启动代际递增。 */
    ownerBootGeneration = 0u;
    assert(core2ParamSyncOwnerBootGeneration() == 2u);
    assert(core2ParamSyncOwnerBootRetained == 2u);
    assert(core2ParamSyncOwnerBootInverseRetained == ~2u);

    ownerBootGeneration = 0u;
    core2ParamSyncOwnerBootRetained = 41u;
    core2ParamSyncOwnerBootInverseRetained = 0u;
    assert(core2ParamSyncOwnerBootGeneration() == 1u);
}

static void testCleanOwnerAcceptsNewProducerBoot(void)
{
    paramSyncMailboxRequest request;
    resetHarness();
    request = makeReadMetaRequest(1u, 1u);
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(lastBootGeneration == 1u);

    lastStatus = 0xFFu;
    request = makeReadMetaRequest(2u, 1u);
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(lastBootGeneration == 2u);
}

static void testPendingOwnerOnlyAcceptsMatchingDecision(void)
{
    const uint32_t transactionId = 0x44556677u;
    paramSyncMailboxRequest request;

    resetHarness();
    lastBootGeneration = 1u;
    syncMutationLocked = 1u;
    syncLockedSlot = 3u;
    syncLockedTransaction = transactionId;

    request = makeReadMetaRequest(2u, 1u);
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_BUSY);
    assert(lastBootGeneration == 1u);

    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, transactionId + 1u);
    request.producerBootGeneration = 2u;
    request.sequence = 2u;
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_BUSY);
    assert(lastBootGeneration == 1u);
    assert(abortCount == 0u);

    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, transactionId);
    request.producerBootGeneration = 2u;
    request.sequence = 3u;
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(lastBootGeneration == 2u);
    assert(abortCount == 1u);
    assert(syncMutationLocked == 0u);
}

static void testPersistentPendingFencesNewProducerBoot(void)
{
    const uint32_t transactionId = 0x1234ABCDu;
    paramSyncMailboxRequest request;

    resetHarness();
    lastBootGeneration = 1u;
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;

    request = makeReadMetaRequest(2u, 1u);
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_BUSY);
    assert(lastBootGeneration == 1u);

    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, transactionId);
    request.producerBootGeneration = 2u;
    request.sequence = 2u;
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(lastBootGeneration == 2u);
    assert(applyCount == 1u && submitCount == 1u && finishCount == 1u);
}

static void testActivationPendingOnlyAcceptsZeroDecision(void)
{
    paramSyncMailboxRequest request;

    resetHarness();
    lastBootGeneration = 1u;
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.activationOnly = 1u;
    setActivationContext(1u, 2u);
    syncMutationLocked = 1u;
    syncLockedSlot = 2u;
    syncLockedTransaction = 0xAABBCCDDu;

    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, 7u);
    request.producerBootGeneration = 2u;
    request.sequence = 1u;
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_BUSY);
    assert(lastBootGeneration == 1u);
    assert(abortCount == 0u);

    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, 0u);
    request.producerBootGeneration = 2u;
    request.sequence = 2u;
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(lastBootGeneration == 2u);
    assert(readRuntimeCount == 1u && submitCount == 1u && abortCount == 1u);
    assert(syncMutationLocked == 0u);
}

static void testReadIsIndependentOfMotionSafetyState(void)
{
    paramSyncMailboxRequest request;
    resetHarness();
    lastBootGeneration = 1u;
    fakeOwnerSafe = 0u;
    request = makeReadMetaRequest(2u, 1u);
    pollRequest(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(lastBootGeneration == 2u);
}

static void testRecoveredRuntimeFinishSubmitsBeforeFinalizing(void)
{
    const uint32_t transactionId = 0x12345678u;
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, transactionId);

    handleFinish(&request);
    finishDeferredFinish();

    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(applyCount == 1u);
    assert(submitCount == 1u);
    assert(finishCount == 1u);
}

static void testLibraryOnlyFinishAndAbortDoNotSubmitRuntime(void)
{
    paramSyncMailboxRequest request;
    resetHarness();
    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, 11u);
    handleFinish(&request);
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(applyCount == 0u && submitCount == 0u && finishCount == 1u);

    resetHarness();
    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, 12u);
    handleAbort(&request);
    finishDeferredAbort();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(abortCount == 1u);
    assert(readRuntimeCount == 0u && submitCount == 0u);
}

static void testRuntimeAbortRestoresAndSubmits(void)
{
    const uint32_t transactionId = 13u;
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, transactionId);

    handleAbort(&request);
    finishDeferredAbort();

    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(abortCount == 1u);
    assert(readRuntimeCount == 1u);
    assert(submitCount == 1u);
}

static void testActivationOnlyDecisionIsIdempotent(void)
{
    paramSyncMailboxRequest request;
    resetHarness();
    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, 0u);
    handleFinish(&request);
    finishDeferredFinish();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(applyCount == 0u && submitCount == 0u);

    resetHarness();
    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, 0u);
    handleAbort(&request);
    finishDeferredAbort();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(abortCount == 1u && submitCount == 0u);
}

static void testActivationOnlyPendingIsAppliedBeforeDecision(void)
{
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.activationOnly = 1u;
    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, 0u);
    handleFinish(&request);
    finishDeferredFinish();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(applyCount == 1u && submitCount == 1u && finishCount == 1u);

    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.activationOnly = 1u;
    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, 0u);
    handleAbort(&request);
    finishDeferredAbort();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(readRuntimeCount == 1u && submitCount == 1u && abortCount == 1u);
}

static void testApplyFailureKeepsPersistentDecisionRetryable(void)
{
    const uint32_t transactionId = 21u;
    paramSyncMailboxRequest request;
    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    submitSucceeds = 0u;
    request = makeDecisionRequest(PARAM_SYNC_OP_FINISH, transactionId);
    handleFinish(&request);
    finishDeferredFinish();
    assert(lastStatus == PARAM_SYNC_STATUS_FAILED);
    assert(finishCount == 0u);

    submitSucceeds = 1u;
    handleFinish(&request);
    finishDeferredFinish();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(finishCount == 1u);

    resetHarness();
    fakePending.valid = 1u;
    fakePending.active = 1u;
    fakePending.transactionId = transactionId;
    submitSucceeds = 0u;
    request = makeDecisionRequest(PARAM_SYNC_OP_ABORT, transactionId);
    handleAbort(&request);
    finishDeferredAbort();
    assert(lastStatus == PARAM_SYNC_STATUS_FAILED);
    assert(abortCount == 0u);

    submitSucceeds = 1u;
    handleAbort(&request);
    finishDeferredAbort();
    assert(lastStatus == PARAM_SYNC_STATUS_OK);
    assert(abortCount == 1u);
}

int main(void)
{
    testBridgeBootGenerationUsesValidatedRetainedPair();
    testOwnerBootGenerationUsesValidatedRetainedPair();
    testCleanOwnerAcceptsNewProducerBoot();
    testPendingOwnerOnlyAcceptsMatchingDecision();
    testPersistentPendingFencesNewProducerBoot();
    testActivationPendingOnlyAcceptsZeroDecision();
    testReadIsIndependentOfMotionSafetyState();
    testRecoveredRuntimeFinishSubmitsBeforeFinalizing();
    testLibraryOnlyFinishAndAbortDoNotSubmitRuntime();
    testRuntimeAbortRestoresAndSubmits();
    testActivationOnlyDecisionIsIdempotent();
    testActivationOnlyPendingIsAppliedBeforeDecision();
    testApplyFailureKeepsPersistentDecisionRetryable();
    testRuntimeApplyWaitsForSafeControllerReinit();
    testPersistentPendingParticipatesInMutationLock();
    testRuntimeAbortWaitsForRollbackControllerReinit();
    testRecoveredFinishWaitsForSafeAppliedState();
    testActivationFinishWaitsForSafeAppliedState();
    testActivationAbortWaitsForSafeAppliedState();
    testQueuedAbortPreemptsApplyBeforeDeferredService();
    testOwnerInitRestoresLibraryPendingLock();
    puts("Core2 param sync owner runtime decision tests PASS");
    return 0;
}
