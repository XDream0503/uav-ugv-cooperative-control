#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "paramSyncGlobal.h"

static uint8_t commitCount;
static uint8_t saveCount;
static uint8_t mutationLocked;
static uint8_t injectedGlobalStateValid;
static uint8_t queuedGlobalRequestCount;
static uint32_t activeRevision;
static paramSyncGlobalState injectedGlobalState;
static paramSyncGlobalRequest queuedGlobalRequest;

#if defined(TEST_CORE3_MENU)
#include "core3Menu.h"
#include "core3VisionParams.h"
#include "core3VisionParamsPersistence.h"
#include "observerLinkProtocol.h"
#define MenuView core3MenuView
#define MenuInit core3MenuInit
#define MenuTick core3MenuTick
#define MenuSetLinkState core3MenuSetLinkState
#define MenuSetKvmRoute core3MenuSetKvmRoute
#define MenuSubmitKey core3MenuSubmitKey
#define MenuGetView core3MenuGetView
#define MENU_HOME CORE3_MENU_HOME
#define MENU_THRESHOLD_EDIT CORE3_MENU_THRESHOLD_EDIT
#define MENU_THRESHOLD_LOW CORE3_MENU_THRESHOLD_LOW
#define MENU_KEY_2 CORE3_MENU_KEY_2
#define MENU_KEY_3 CORE3_MENU_KEY_3
#define MENU_KEY_5 CORE3_MENU_KEY_5
#define MENU_PRESS_SHORT CORE3_MENU_PRESS_SHORT
#define MENU_PRESS_LONG CORE3_MENU_PRESS_LONG
#define MENU_ACTION_NONE CORE3_MENU_ACTION_NONE
#define MENU_GLOBAL_IDLE CORE3_MENU_PARAM_GLOBAL_IDLE
#define MENU_GLOBAL_PROGRESS CORE3_MENU_PARAM_GLOBAL_PROGRESS
#define SELF_TARGET OBSERVER_LINK_KVM_TARGET_CORE3
#define OTHER_TARGET OBSERVER_LINK_KVM_TARGET_CORE4
static core3VisionParamsStruct activeParams;
const core3VisionParamsStruct *core3VisionParamsGetActive(void)
{
    return &activeParams;
}
void core3VisionParamsCommit(const core3VisionParamsStruct *params)
{
    activeParams = *params;
    commitCount++;
    activeRevision++;
}
uint32_t core3VisionParamsGetRevision(void) { return activeRevision; }
core3VisionParamsSaveStatus core3VisionParamsFlashSave(
    const core3VisionParamsStruct *params)
{
    (void) params;
    saveCount++;
    return CORE3_VISION_PARAMS_SAVE_VERIFIED;
}
uint8_t core3ParamSyncOwnerServiceMutationLocked(void) { return mutationLocked; }
uint32_t core3LinkCore3GetLocalBootGeneration(void) { return 1u; }
uint8_t core3LinkCore3QueueParamGlobalRequest(
    const paramSyncGlobalRequest *request)
{
    queuedGlobalRequest = *request;
    queuedGlobalRequestCount++;
    return 1u;
}
uint8_t core3LinkCore3TakeParamGlobalState(paramSyncGlobalState *state)
{
    if (injectedGlobalStateValid == 0u) return 0u;
    *state = injectedGlobalState;
    injectedGlobalStateValid = 0u;
    return 1u;
}
#elif defined(TEST_CORE4_MENU)
#include "core4Menu.h"
#include "core4VisionParams.h"
#include "core4VisionParamsPersistence.h"
#include "observerLinkProtocol.h"
#define MenuView core4MenuView
#define MenuInit core4MenuInit
#define MenuTick core4MenuTick
#define MenuSetLinkState core4MenuSetLinkState
#define MenuSetKvmRoute core4MenuSetKvmRoute
#define MenuSubmitKey core4MenuSubmitKey
#define MenuGetView core4MenuGetView
#define MENU_HOME CORE4_MENU_HOME
#define MENU_THRESHOLD_EDIT CORE4_MENU_THRESHOLD_EDIT
#define MENU_THRESHOLD_LOW CORE4_MENU_THRESHOLD_LOW
#define MENU_KEY_2 CORE4_MENU_KEY_2
#define MENU_KEY_3 CORE4_MENU_KEY_3
#define MENU_KEY_5 CORE4_MENU_KEY_5
#define MENU_PRESS_SHORT CORE4_MENU_PRESS_SHORT
#define MENU_PRESS_LONG CORE4_MENU_PRESS_LONG
#define MENU_ACTION_NONE CORE4_MENU_ACTION_NONE
#define MENU_GLOBAL_IDLE CORE4_MENU_PARAM_GLOBAL_IDLE
#define MENU_GLOBAL_PROGRESS CORE4_MENU_PARAM_GLOBAL_PROGRESS
#define SELF_TARGET OBSERVER_LINK_KVM_TARGET_CORE4
#define OTHER_TARGET OBSERVER_LINK_KVM_TARGET_CORE0
static core4VisionParamsStruct activeParams;
const core4VisionParamsStruct *core4VisionParamsGetActive(void)
{
    return &activeParams;
}
void core4VisionParamsCommit(const core4VisionParamsStruct *params)
{
    activeParams = *params;
    commitCount++;
    activeRevision++;
}
uint32_t core4VisionParamsGetRevision(void) { return activeRevision; }
core4VisionParamsSaveStatus core4VisionParamsFlashSave(
    const core4VisionParamsStruct *params)
{
    (void) params;
    saveCount++;
    return CORE4_VISION_PARAMS_SAVE_VERIFIED;
}
uint8_t core4ParamSyncOwnerServiceMutationLocked(void) { return mutationLocked; }
uint32_t core4LinkCore4GetLocalBootGeneration(void) { return 1u; }
uint8_t core4LinkCore4QueueParamGlobalRequest(
    const paramSyncGlobalRequest *request)
{
    queuedGlobalRequest = *request;
    queuedGlobalRequestCount++;
    return 1u;
}
uint8_t core4LinkCore4TakeParamGlobalState(paramSyncGlobalState *state)
{
    if (injectedGlobalStateValid == 0u) return 0u;
    *state = injectedGlobalState;
    injectedGlobalStateValid = 0u;
    return 1u;
}
#else
#error Select TEST_CORE3_MENU or TEST_CORE4_MENU
#endif

static void initActive(void)
{
    memset(&activeParams, 0, sizeof(activeParams));
    activeParams.exposure = 100u;
    activeParams.binaryLow = 20u;
    activeParams.binaryHigh = 80u;
    activeParams.legacyCannyLow = 10u;
    activeParams.legacyCannyHigh = 40u;
    commitCount = 0u;
    saveCount = 0u;
    mutationLocked = 0u;
    injectedGlobalStateValid = 0u;
    queuedGlobalRequestCount = 0u;
    activeRevision = 1u;
    memset(&injectedGlobalState, 0, sizeof(injectedGlobalState));
    memset(&queuedGlobalRequest, 0, sizeof(queuedGlobalRequest));
}

static void enterThresholdEdit(void)
{
    MenuSetLinkState(1u, 0u);
    assert(MenuSubmitKey(MENU_KEY_3, MENU_PRESS_SHORT) == 1u);
}

static void testSwitchAwayReturnsHomeWithoutSaving(void)
{
    MenuView view;
    uint16_t appliedExposure;

    initActive();
    MenuInit();
    MenuSetKvmRoute(SELF_TARGET, SELF_TARGET);
    enterThresholdEdit();
    assert(MenuSubmitKey(MENU_KEY_2, MENU_PRESS_SHORT) == 1u);
    appliedExposure = activeParams.exposure;
    assert(commitCount == 1u && saveCount == 0u);

    MenuSetKvmRoute(OBSERVER_LINK_KVM_TARGET_NONE,
        OBSERVER_LINK_KVM_TARGET_NONE);
    MenuGetView(&view);
    assert(view.state == MENU_THRESHOLD_EDIT);

    MenuSetKvmRoute(OTHER_TARGET, OBSERVER_LINK_KVM_TARGET_NONE);
    MenuGetView(&view);
    assert(view.state == MENU_HOME);
    assert(view.pageIndex == 0 && view.optionIndex == 0);
    assert(view.pageScrollTop == 0u && view.optionScrollTop == 0u);
    assert(view.thresholdItem == MENU_THRESHOLD_LOW);
    assert(view.lastAction == MENU_ACTION_NONE);
    assert(activeParams.exposure == appliedExposure);
    assert(saveCount == 0u);
}

static void testNewTargetIsNotReset(void)
{
    MenuView view;

    initActive();
    MenuInit();
    MenuSetLinkState(1u, 0u);
    MenuSetKvmRoute(OBSERVER_LINK_KVM_TARGET_CORE1,
        OBSERVER_LINK_KVM_TARGET_NONE);
    MenuSetKvmRoute(SELF_TARGET, SELF_TARGET);
    MenuGetView(&view);
    assert(view.state == MENU_HOME);
    assert(MenuSubmitKey(MENU_KEY_3, MENU_PRESS_SHORT) == 1u);
    MenuGetView(&view);
    assert(view.state == MENU_THRESHOLD_EDIT);
}

static void testCompletedSaveFeedbackEndsOnSwitch(void)
{
    MenuView view;

    initActive();
    MenuInit();
    MenuSetKvmRoute(SELF_TARGET, SELF_TARGET);
    enterThresholdEdit();
    assert(MenuSubmitKey(MENU_KEY_5, MENU_PRESS_LONG) == 1u);
    assert(saveCount == 1u);
    MenuSetKvmRoute(OTHER_TARGET, OBSERVER_LINK_KVM_TARGET_NONE);
    MenuGetView(&view);
    assert(view.state == MENU_HOME);
    assert(view.lastAction == MENU_ACTION_NONE);
    assert(saveCount == 1u);
}

static paramSyncGlobalState makeGlobalState(uint8_t phase, uint8_t flags)
{
    paramSyncGlobalState state;

    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 0xC101u;
    state.sequence = phase;
    state.phase = phase;
    state.target = 0xFFu;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = flags;
    if (phase == PARAM_SYNC_GLOBAL_PHASE_READY)
    {
        state.origin = 0xFFu;
    }
    else
    {
        state.requestBootGeneration = 0xA001u;
        state.requestSequence = 7u;
        state.transactionId = 0x1234u;
        state.origin = 0u;
        state.action = PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME;
        state.slot = 2u;
    }
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static void injectGlobalState(paramSyncGlobalState state)
{
    injectedGlobalState = state;
    injectedGlobalStateValid = 1u;
}

static void testRevisionSyncWaitsForUnlockAndPreservesLoadedFields(void)
{
    MenuView view;

    initActive();
    MenuInit();
    activeParams.exposure = 210u;
    activeParams.binaryLow = 31u;
    activeParams.binaryHigh = 91u;
    activeParams.legacyCannyLow = 17u;
    activeParams.legacyCannyHigh = 47u;
    activeRevision++;
    mutationLocked = 1u;
    MenuTick(1u);
    mutationLocked = 0u;
    MenuTick(2u);

    MenuSetKvmRoute(SELF_TARGET, SELF_TARGET);
    enterThresholdEdit();
    assert(MenuSubmitKey(MENU_KEY_2, MENU_PRESS_SHORT) == 1u);
    assert(activeParams.exposure == 210u);
    assert(activeParams.binaryLow == 32u);
    assert(activeParams.binaryHigh == 91u);
    assert(activeParams.legacyCannyLow == 17u);
    assert(activeParams.legacyCannyHigh == 47u);
    MenuGetView(&view);
    assert(view.state == MENU_THRESHOLD_EDIT);
}

static void testExternalTransactionShowsBusyThenRefreshesInspect(void)
{
    MenuView view;
    paramSyncGlobalState state;

    initActive();
    MenuInit();
    state = makeGlobalState(PARAM_SYNC_GLOBAL_PHASE_APPLYING,
        PARAM_SYNC_GLOBAL_FLAG_BUSY);
    injectGlobalState(state);
    MenuTick(10u);
    MenuGetView(&view);
    assert(view.paramGlobalUiState == MENU_GLOBAL_PROGRESS);
    assert(view.paramGlobalExternal != 0u);
    assert(view.paramGlobalAction == PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME);
    assert(view.paramGlobalSlot == 2u);
    assert(view.lastAction == MENU_ACTION_NONE);

    state = makeGlobalState(PARAM_SYNC_GLOBAL_PHASE_SUCCEEDED,
        PARAM_SYNC_GLOBAL_FLAG_TERMINAL | PARAM_SYNC_GLOBAL_FLAG_OK |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY);
    injectGlobalState(state);
    MenuTick(20u);
    MenuGetView(&view);
    assert(view.paramGlobalUiState == MENU_GLOBAL_IDLE);
    assert(view.paramGlobalExternal == 0u);
    assert(view.paramSlotUiState == PARAM_SYNC_SLOT_UI_CHECKING);
    assert(view.lastAction == MENU_ACTION_NONE);

    state = makeGlobalState(PARAM_SYNC_GLOBAL_PHASE_READY,
        PARAM_SYNC_GLOBAL_FLAG_READY | PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY);
    injectGlobalState(state);
    MenuTick(30u);
    assert(queuedGlobalRequestCount == 1u);
    assert(queuedGlobalRequest.action ==
        PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY);
}

int main(void)
{
    testSwitchAwayReturnsHomeWithoutSaving();
    testNewTargetIsNotReset();
    testCompletedSaveFeedbackEndsOnSwitch();
    testRevisionSyncWaitsForUnlockAndPreservesLoadedFields();
    testExternalTransactionShowsBusyThenRefreshesInspect();
    return 0;
}
