#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "menuInternal.h"
#include "menuKey.h"

menuContextStruct menuContext;

static uint8_t mutationLocked;
static menuKeyStateEnum keyStates[MENU_KEY_COUNT];
static uint8_t waitReleaseKeys[MENU_KEY_COUNT];
static uint8_t clearedKeys;
static uint8_t discardedKeys;
static uint8_t pushCount;
static paramSyncGlobalState injectedGlobalState;
static uint8_t injectedGlobalStateValid;
static paramSyncGlobalRequest capturedGlobalRequest;
static uint8_t capturedGlobalRequestCount;

uint8_t paramSyncOwnerServiceMutationLocked(void) { return mutationLocked; }
menuKeyStateEnum menuKeyGetState(menuKeyIndexEnum key)
{
    return waitReleaseKeys[key] ? MENU_KEY_RELEASE : keyStates[key];
}
void menuKeyClear(menuKeyIndexEnum key)
{
    if (keyStates[key] == MENU_KEY_LONG_PRESS) waitReleaseKeys[key] = 1u;
    keyStates[key] = MENU_KEY_RELEASE;
    clearedKeys++;
}
void menuKeyDiscardUntilRelease(menuKeyIndexEnum key)
{
    waitReleaseKeys[key] = 1u;
    keyStates[key] = MENU_KEY_RELEASE;
    discardedKeys++;
}
void menuPushParams(void) { pushCount++; }
void menuRequestScreenClear(void) {}
void menuRequestFeedback(uint16_t color) { (void) color; }
void menuRequestParamFeedback(uint16_t color, uint8_t action, uint8_t slot)
{
    (void) color;
    (void) action;
    (void) slot;
}
void menuRequestSaveSettings(void) {}
void menuRequestSave(void) {}
void menuRequestRestoreDefaults(void) {}
uint8_t coreDataTryReadParamGlobalState(paramSyncGlobalState *dst)
{
    if ((dst == NULL) || (injectedGlobalStateValid == 0u)) return 0u;
    *dst = injectedGlobalState;
    injectedGlobalStateValid = 0u;
    return 1u;
}
void coreDataWriteParamGlobalRequest(const paramSyncGlobalRequest *src)
{
    capturedGlobalRequest = *src;
    capturedGlobalRequestCount++;
}
void applyVisionLocal(void) {}
void applyAfterEdit(uint8_t isVisionOpt) { (void) isVisionOpt; }
void menuRestoreDefaults(void) {}
void menuSaveSettings(void) {}
uint8_t menuParamSlotsGetActive(void) { return 0u; }
uint8_t menuParamSlotsActivate(uint8_t slot) { (void) slot; return 1u; }
uint8_t menuParamSlotsSaveCurrent(uint8_t slot) { (void) slot; return 1u; }
void imageCalibTrigger(void) {}

#include "../../core0_cyt4bb7/project/code/app/menuInput.c"

static void primeRemote(uint8_t target)
{
    memset(&menuContext, 0, sizeof(menuContext));
    memset(keyStates, 0, sizeof(keyStates));
    memset(waitReleaseKeys, 0, sizeof(waitReleaseKeys));
    clearedKeys = 0u;
    discardedKeys = 0u;
    pushCount = 0u;
    memset(&injectedGlobalState, 0, sizeof(injectedGlobalState));
    injectedGlobalStateValid = 0u;
    memset(&capturedGlobalRequest, 0, sizeof(capturedGlobalRequest));
    capturedGlobalRequestCount = 0u;
    mutationLocked = 0u;
    flightSnapshotAvailable = 1u;
    bootEpoch = 0x80000011u;
    menuKvmRouteEpoch = 7u;
    menuKeyTargetCore = target;
    kvmRx.magic = CORE_DATA_READY_MAGIC;
    kvmRx.routeSession = bootEpoch;
    kvmRx.routeEpoch = menuKvmRouteEpoch;
    kvmRx.target = target;
    kvmRx.activeTarget = target;
    kvmRx.flags = UART_LINK_KVM_FLAG_ROUTE_ACCEPTED |
        UART_LINK_KVM_FLAG_LEASE_VALID;
    if (target == UART_LINK_KVM_TARGET_CORE1)
        kvmRx.flags |= UART_LINK_KVM_FLAG_CORE1_VALID |
            UART_LINK_KVM_FLAG_CORE1_HOME;
    else if (target == UART_LINK_KVM_TARGET_CORE3)
        kvmRx.flags |= UART_LINK_KVM_FLAG_CORE3_VALID |
            UART_LINK_KVM_FLAG_CORE3_HOME;
    flightRx.core1LinkUp = 1u;
    flightRx.core2LinkLost = 0u;
}

static paramSyncGlobalState makeGlobalReady(uint32_t sequence)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 0xC001u;
    state.sequence = sequence;
    state.origin = 0xFFu;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_READY;
    state.target = 0xFFu;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_READY |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static paramSyncGlobalState makeGlobalRequestState(uint8_t phase,
    uint8_t target, uint8_t error, uint8_t flags)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 0xC001u;
    state.sequence = 20u + phase;
    state.requestBootGeneration = capturedGlobalRequest.producerBootGeneration;
    state.requestSequence = capturedGlobalRequest.sequence;
    state.transactionId = 0x1234u;
    state.origin = capturedGlobalRequest.origin;
    state.action = capturedGlobalRequest.action;
    state.slot = capturedGlobalRequest.slot;
    state.phase = phase;
    state.target = target;
    state.error = error;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = flags;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static void injectGlobalState(const paramSyncGlobalState *state)
{
    injectedGlobalState = *state;
    injectedGlobalStateValid = 1u;
}

static void assertAllKeysDiscarded(void)
{
    uint8_t key;
    assert(discardedKeys >= MENU_KEY_COUNT);
    for (key = 0u; key < (uint8_t) MENU_KEY_COUNT; key++)
        assert(waitReleaseKeys[key] == 1u);
}

static void primeLocalPageList(void)
{
    static float systemMode;

    memset(&menuContext, 0, sizeof(menuContext));
    memset(keyStates, 0, sizeof(keyStates));
    memset(waitReleaseKeys, 0, sizeof(waitReleaseKeys));
    menuPageCount = 2u;
    menuPages[0].name = "System";
    menuPages[0].optionCount = 1u;
    menuPages[0].opt[0] = &systemMode;
    menuPages[1].name = "Param Slots";
    menuPages[1].optionCount = 0u;
    paramSlotPageIndex = 1u;
    menuState = MENU_PAGE_LIST;
    flightRx.cm70Ready = CORE_DATA_READY_MAGIC;
    flightRx.safetyState = FC_STATE_DISARM;
    menuParamGlobalReset();
}

static void testSystemPageOpensItsOptionList(void)
{
    primeLocalPageList();
    pageIdx = 0;
    keyStates[MENU_KEY_1] = MENU_KEY_SHORT_PRESS;

    handlePageListKeys();

    assert(menuState == MENU_OPTION_LIST);
    assert(optIdx == 0);
    assert(pendingParamSlotInspect == 0u);
}

static void testParamSlotsPageOpensInspector(void)
{
    primeLocalPageList();
    pageIdx = 1;
    selectedParamSlot = 0u;
    keyStates[MENU_KEY_1] = MENU_KEY_SHORT_PRESS;

    handlePageListKeys();

    assert(menuState == MENU_PARAM_SLOTS);
    assert(selectedParamSlot == 1u);
    assert(pendingParamSlotInspect == 1u);
}

static void testLockedRemoteHomeKeepsLaunchOrthogonal(uint8_t target)
{
    primeRemote(target);
    mutationLocked = 1u;
    flightSnapshotAvailable = 1u;
    seqLaunch = 12u;
    remoteEnterThresholdPending = 1u;
    remoteDeferredKeyValid = 1u;
    remoteDeferredKeyId = MENU_KEY_4;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;

    handleRemoteForward();

    assert(seqLaunch == 13u);
    assert(remoteKeyPending == 0u);
    assert(remoteEnterThresholdPending == 0u);
    assert(remoteDeferredKeyValid == 0u);
    assert(clearedKeys == 1u);
    assert(discardedKeys == 0u);
    assert(waitReleaseKeys[MENU_KEY_5] == 0u);
}

static void testLockedTerminalAckClosesWithoutNewAction(void)
{
    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    mutationLocked = 1u;
    seqLaunch = 21u;
    remoteKeyPending = 1u;
    remoteKeySeq = 9u;
    remoteDeferredKeyValid = 1u;
    remoteEnterThresholdPending = 1u;
    kvmRx.ackEventSeq = remoteKeySeq;
    kvmRx.ackResult = UART_LINK_KVM_ACK_EXECUTED;
    kvmRx.flags |= UART_LINK_KVM_FLAG_ACK_TERMINAL;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;

    handleRemoteForward();

    assert(remoteKeyPending == 0u);
    assert(seqLaunch == 21u);
    assert(remoteDeferredKeyValid == 0u);
    assert(remoteEnterThresholdPending == 0u);
    assert(pushCount == 1u);
    assertAllKeysDiscarded();
}

static void testLockedEarlyExitClearsAutomaticEntry(uint8_t variant)
{
    uint32_t routeEpoch;

    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    mutationLocked = 1u;
    remoteEnterThresholdPending = 1u;
    remoteDeferredKeyValid = 1u;
    keyStates[MENU_KEY_2] = MENU_KEY_SHORT_PRESS;
    routeEpoch = menuKvmRouteEpoch;
    if (variant == 0u)
    {
        kvmRx.flags |= UART_LINK_KVM_FLAG_PEER_RESTART;
    }
    else if (variant == 1u)
    {
        remoteKeyPending = 1u;
        remoteKeySeq = 19u;
        kvmRx.ackEventSeq = remoteKeySeq;
        kvmRx.ackResult = UART_LINK_KVM_ACK_NO_LEASE;
        kvmRx.flags |= UART_LINK_KVM_FLAG_ACK_TERMINAL;
    }
    else
    {
        kvmRx.flags &= (uint32_t) ~UART_LINK_KVM_FLAG_LEASE_VALID;
    }

    handleRemoteForward();

    assert(remoteEnterThresholdPending == 0u);
    assert(remoteDeferredKeyValid == 0u);
    assert(menuKvmRouteEpoch ==
        routeEpoch + (variant <= 1u ? 1u : 0u));
    assert(remoteKeyPending == 0u);
    assertAllKeysDiscarded();
    assert(pushCount == (variant == 1u ? 2u : (variant == 0u ? 1u : 0u)));
    assert(remoteRouteRestartPending == 0u);

    mutationLocked = 0u;
    kvmRx.flags &= (uint32_t) ~UART_LINK_KVM_FLAG_PEER_RESTART;
    kvmRx.flags |= UART_LINK_KVM_FLAG_ROUTE_ACCEPTED |
        UART_LINK_KVM_FLAG_LEASE_VALID | UART_LINK_KVM_FLAG_CORE1_VALID |
        UART_LINK_KVM_FLAG_CORE1_HOME;
    handleRemoteForward();
    assert(remoteEnterThresholdPending == 0u);
    assert(remoteKeyPending == 0u);
    assert(menuKvmRouteEpoch == routeEpoch + (variant <= 1u ? 1u : 0u));
    assert(remoteRouteRestartPending == 0u);
    assert(pushCount == (variant == 1u ? 2u : (variant == 0u ? 1u : 0u)));
}

static void testLaunchKeyRemainsOrthogonalToParamLock(void)
{
    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    seqLaunch = 25u;
    flightSnapshotAvailable = 1u;
    mutationLocked = 1u;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;

    handleRemoteForward();
    assert(seqLaunch == 26u);
    assert(waitReleaseKeys[MENU_KEY_5] == 0u);

    mutationLocked = 0u;
    handleRemoteForward();
    assert(seqLaunch == 26u);

    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;
    handleRemoteForward();
    assert(seqLaunch == 27u);
}

static void testRouteSelectionDiscardsEveryPhysicalKey(void)
{
    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    seqLaunch = 27u;
    keyStates[MENU_KEY_1] = MENU_KEY_LONG_PRESS;

    handleRemoteForward();
    assert(menuKeyTargetCore == UART_LINK_KVM_TARGET_CORE0);
    assertAllKeysDiscarded();

    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;
    handleHomeKeys();
    assert(seqLaunch == 27u);
    waitReleaseKeys[MENU_KEY_5] = 0u;
    flightSnapshotAvailable = 1u;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;
    handleHomeKeys();
    assert(seqLaunch == 28u);
}

static void testRouteRestartDiscardsEveryPhysicalKey(void)
{
    uint32_t routeEpoch;

    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    seqLaunch = 28u;
    routeEpoch = menuKvmRouteEpoch;
    remoteRouteRestartPending = 1u;

    handleRemoteForward();
    assert(menuKvmRouteEpoch == routeEpoch + 1u);
    assertAllKeysDiscarded();

    kvmRx.routeEpoch = menuKvmRouteEpoch;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;
    handleRemoteForward();
    assert(seqLaunch == 28u);
    waitReleaseKeys[MENU_KEY_5] = 0u;
    flightSnapshotAvailable = 1u;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;
    handleRemoteForward();
    assert(seqLaunch == 29u);
}

static void testFreshnessAndAckBoundariesDiscardEveryPhysicalKey(void)
{
    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    kvmRx.flags &= (uint32_t) ~UART_LINK_KVM_FLAG_LEASE_VALID;
    handleRemoteForward();
    assertAllKeysDiscarded();

    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    remoteKeyPending = 1u;
    remoteKeySeq = 31u;
    kvmRx.ackEventSeq = remoteKeySeq;
    kvmRx.ackResult = UART_LINK_KVM_ACK_EXECUTED;
    kvmRx.flags |= UART_LINK_KVM_FLAG_ACK_TERMINAL;
    handleRemoteForward();
    assert(remoteKeyPending == 0u);
    assertAllKeysDiscarded();

    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    remoteEnterThresholdPending = 1u;
    handleRemoteForward();
    assert(remoteKeyPending == 1u);
    assertAllKeysDiscarded();
}

static void testUnlockedCore1HomeStillLaunches(void)
{
    primeRemote(UART_LINK_KVM_TARGET_CORE1);
    seqLaunch = 30u;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;
    handleRemoteForward();
    assert(seqLaunch == 31u);
    assert(remoteKeyPending == 0u);
}

static void testUnlockedHomeK1KeepsLocalEscapePriority(uint8_t target,
    uint8_t variant)
{
    uint32_t routeEpoch;

    primeRemote(target);
    routeEpoch = menuKvmRouteEpoch;
    keyStates[MENU_KEY_1] = MENU_KEY_LONG_PRESS;
    if (variant == 1u)
        kvmRx.flags |= UART_LINK_KVM_FLAG_PEER_RESTART;
    else if (variant == 2u)
        kvmRx.flags &= (uint32_t) ~UART_LINK_KVM_FLAG_LEASE_VALID;

    handleRemoteForward();

    assert(menuKeyTargetCore == UART_LINK_KVM_TARGET_CORE0);
    assert(menuKvmRouteEpoch == routeEpoch + 1u);
    assert(remoteEnterThresholdPending == 0u);
    assert(remoteDeferredKeyValid == 0u);
    assert(remoteKeyPending == 0u);
    assert(clearedKeys == 0u);
    assertAllKeysDiscarded();
    assert(pushCount == 1u);
}

static void testCore4K5RemainsRemoteMenuEvent(void)
{
    primeRemote(UART_LINK_KVM_TARGET_CORE4);
    seqLaunch = 40u;
    keyStates[MENU_KEY_5] = MENU_KEY_SHORT_PRESS;
    handleRemoteForward();
    assert(seqLaunch == 40u);
    assert(remoteKeyPending == 1u);
    assert(remoteKeyId == MENU_KEY_5);
}

static void testParamGlobalUiRequiresMatchingRequestIdentity(void)
{
    menuParamGlobalUiSnapshot ui;
    paramSyncGlobalState state;

    primeRemote(UART_LINK_KVM_TARGET_CORE0);
    flightRx.cm70Ready = CORE_DATA_READY_MAGIC;
    flightRx.safetyState = FC_STATE_DISARM;
    menuParamGlobalReset();
    state = makeGlobalReady(1u);
    injectGlobalState(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        2u) != 0u);
    menuParamGlobalGetUi(&ui);
    assert(capturedGlobalRequestCount == 1u);
    assert(capturedGlobalRequest.origin == 0u);
    assert(ui.state == MENU_PARAM_GLOBAL_QUEUED);

    state = makeGlobalRequestState(PARAM_SYNC_GLOBAL_PHASE_APPLYING, 2u,
        PARAM_SYNC_GLOBAL_ERROR_NONE, PARAM_SYNC_GLOBAL_FLAG_BUSY);
    state.requestSequence++;
    injectGlobalState(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_FAILED);
    assert(ui.target == 0u && ui.error == PARAM_SYNC_GLOBAL_ERROR_BUSY);

    state = makeGlobalReady(30u);
    injectGlobalState(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        2u) != 0u);
    assert(capturedGlobalRequestCount == 2u);

    state = makeGlobalRequestState(PARAM_SYNC_GLOBAL_PHASE_APPLYING, 2u,
        PARAM_SYNC_GLOBAL_ERROR_NONE, PARAM_SYNC_GLOBAL_FLAG_BUSY);
    injectGlobalState(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_PROGRESS);
    assert(ui.phase == PARAM_SYNC_GLOBAL_PHASE_APPLYING && ui.target == 2u);

    state = makeGlobalRequestState(PARAM_SYNC_GLOBAL_PHASE_FAILED, 4u,
        PARAM_SYNC_GLOBAL_ERROR_STORAGE, PARAM_SYNC_GLOBAL_FLAG_TERMINAL);
    injectGlobalState(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_FAILED);
    assert(ui.target == 4u && ui.error == PARAM_SYNC_GLOBAL_ERROR_STORAGE);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY,
        5u) == 0u);
    assert(capturedGlobalRequestCount == 2u);

    state = makeGlobalReady(50u);
    injectGlobalState(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY,
        5u) != 0u);
    menuParamGlobalGetUi(&ui);
    assert(capturedGlobalRequestCount == 3u);
    assert(ui.state == MENU_PARAM_GLOBAL_QUEUED);
    state = makeGlobalRequestState(PARAM_SYNC_GLOBAL_PHASE_SUCCEEDED, 0xFFu,
        PARAM_SYNC_GLOBAL_ERROR_NONE,
        PARAM_SYNC_GLOBAL_FLAG_TERMINAL | PARAM_SYNC_GLOBAL_FLAG_OK);
    injectGlobalState(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_SUCCESS);

    state = makeGlobalReady(80u);
    injectGlobalState(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        1u) != 0u);
    assert(capturedGlobalRequestCount == 4u);
    state = makeGlobalReady(1u);
    state.coordinatorBootGeneration++;
    injectGlobalState(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_FAILED);
    assert(ui.target == 0u &&
        ui.error == PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART);
}

int main(void)
{
    testSystemPageOpensItsOptionList();
    testParamSlotsPageOpensInspector();
    testLockedRemoteHomeKeepsLaunchOrthogonal(UART_LINK_KVM_TARGET_CORE1);
    testLockedRemoteHomeKeepsLaunchOrthogonal(UART_LINK_KVM_TARGET_CORE3);
    testLockedTerminalAckClosesWithoutNewAction();
    testLockedEarlyExitClearsAutomaticEntry(0u);
    testLockedEarlyExitClearsAutomaticEntry(1u);
    testLockedEarlyExitClearsAutomaticEntry(2u);
    testLaunchKeyRemainsOrthogonalToParamLock();
    testRouteSelectionDiscardsEveryPhysicalKey();
    testRouteRestartDiscardsEveryPhysicalKey();
    testFreshnessAndAckBoundariesDiscardEveryPhysicalKey();
    testUnlockedCore1HomeStillLaunches();
    testUnlockedHomeK1KeepsLocalEscapePriority(UART_LINK_KVM_TARGET_CORE1, 0u);
    testUnlockedHomeK1KeepsLocalEscapePriority(UART_LINK_KVM_TARGET_CORE1, 1u);
    testUnlockedHomeK1KeepsLocalEscapePriority(UART_LINK_KVM_TARGET_CORE1, 2u);
    testUnlockedHomeK1KeepsLocalEscapePriority(UART_LINK_KVM_TARGET_CORE3, 0u);
    testUnlockedHomeK1KeepsLocalEscapePriority(UART_LINK_KVM_TARGET_CORE3, 1u);
    testUnlockedHomeK1KeepsLocalEscapePriority(UART_LINK_KVM_TARGET_CORE3, 2u);
    testCore4K5RemainsRemoteMenuEvent();
    testParamGlobalUiRequiresMatchingRequestIdentity();
    return 0;
}
