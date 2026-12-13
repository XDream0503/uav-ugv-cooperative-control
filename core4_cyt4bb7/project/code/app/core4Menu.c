#include "core4Menu.h"

#include <stddef.h>
#include <string.h>

#include "configCore4Runtime.h"
#include "configCore4VisionParams.h"
#include "core4VisionParams.h"
#include "core4VisionParamsPersistence.h"
#include "core4LinkCore4.h"
#include "observerLinkProtocol.h"
#include "paramSyncOwnerService.h"

#define CORE4_MENU_OPTION_COUNT (5u)
#define CORE4_MENU_FEEDBACK_MS  (300u)

typedef struct
{
    float *value;
} core4MenuOption;

static float g_workValues[CORE4_MENU_OPTION_COUNT];
static core4MenuOption g_options[CORE4_MENU_OPTION_COUNT] = {
    {&g_workValues[0]},
    {&g_workValues[1]},
    {&g_workValues[2]},
    {&g_workValues[3]},
    {&g_workValues[4]},
};

static core4MenuView g_view;
static uint32_t g_tickMs;
static uint32_t g_feedbackStartMs;
static uint32_t g_workValuesRevision;
static uint8_t g_lastValidDesiredTarget;
static uint8_t g_lastValidDesiredTargetPrimed;

static void markDirty(void)
{
    if (g_view.screenRevision < UINT32_MAX)
    {
        g_view.screenRevision++;
    }
}

static uint32_t floatToU32(float value)
{
    if (value <= 0.0f)
    {
        return 0u;
    }
    if (value >= (float) UINT32_MAX)
    {
        return UINT32_MAX;
    }
    return (uint32_t) (value + 0.5f);
}

static void syncFromActive(void)
{
    const core4VisionParamsStruct *params = core4VisionParamsGetActive();

    g_workValues[0] = (float) params->exposure;
    g_workValues[1] = (float) params->binaryLow;
    g_workValues[2] = (float) params->binaryHigh;
    g_workValues[3] = (float) params->legacyCannyLow;
    g_workValues[4] = (float) params->legacyCannyHigh;
    g_workValuesRevision = core4VisionParamsGetRevision();
}

static uint32_t g_paramGlobalRequestSequence;
static paramSyncGlobalState g_paramGlobalState;
static uint8_t g_paramGlobalStateValid;
static paramSyncGlobalRequest g_paramGlobalPendingRequest;
static uint8_t g_paramGlobalRequestPending;
static uint8_t g_paramSlotInspectPending;
static uint8_t g_externalParamTransactionActive;
static uint32_t g_lastTerminalCoordinatorBoot;
static uint32_t g_lastTerminalRequestBoot;
static uint32_t g_lastTerminalRequestSequence;

static void scheduleParamSlotInspect(void)
{
    g_paramSlotInspectPending = 1u;
    if (g_view.paramSlotUiState != PARAM_SYNC_SLOT_UI_CHECKING)
    {
        g_view.paramSlotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
        markDirty();
    }
}

static void setParamGlobalUi(core4MenuParamGlobalUiState uiState,
    uint8_t phase, uint8_t target, uint8_t error)
{
    if ((g_view.paramGlobalUiState != uiState) ||
        (g_view.paramGlobalPhase != phase) ||
        (g_view.paramGlobalTarget != target) ||
        (g_view.paramGlobalError != error))
    {
        g_view.paramGlobalUiState = uiState;
        g_view.paramGlobalPhase = phase;
        g_view.paramGlobalTarget = target;
        g_view.paramGlobalError = error;
        markDirty();
    }
}

static void setParamGlobalContext(uint8_t action, uint8_t slot)
{
    if ((g_view.paramGlobalAction != action) ||
        (g_view.paramGlobalSlot != slot))
    {
        g_view.paramGlobalAction = action;
        g_view.paramGlobalSlot = slot;
        markDirty();
    }
}

static void setParamGlobalExternal(uint8_t external)
{
    if (g_view.paramGlobalExternal != external)
    {
        g_view.paramGlobalExternal = external;
        markDirty();
    }
}

static uint8_t observeNewTerminal(const paramSyncGlobalState *state)
{
    if (((state->flags & PARAM_SYNC_GLOBAL_FLAG_TERMINAL) == 0u) ||
        (state->action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY))
        return 0u;
    if ((g_lastTerminalCoordinatorBoot == state->coordinatorBootGeneration) &&
        (g_lastTerminalRequestBoot == state->requestBootGeneration) &&
        (g_lastTerminalRequestSequence == state->requestSequence))
        return 0u;
    g_lastTerminalCoordinatorBoot = state->coordinatorBootGeneration;
    g_lastTerminalRequestBoot = state->requestBootGeneration;
    g_lastTerminalRequestSequence = state->requestSequence;
    return 1u;
}

static void invalidateGlobalParamRoute(void)
{
    g_paramGlobalStateValid = 0u;
    memset(&g_paramGlobalState, 0, sizeof(g_paramGlobalState));
    if (g_externalParamTransactionActive != 0u)
    {
        g_externalParamTransactionActive = 0u;
        setParamGlobalExternal(0u);
        setParamGlobalContext(PARAM_SYNC_GLOBAL_ACTION_NONE, 0u);
        setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_FAILED,
            PARAM_SYNC_GLOBAL_PHASE_FAILED, 4u,
            PARAM_SYNC_GLOBAL_ERROR_ROUTE);
    }
    if (g_paramGlobalRequestPending != 0u)
    {
        if (g_paramGlobalPendingRequest.action ==
            PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
            g_view.paramSlotUiState = PARAM_SYNC_SLOT_UI_UNAVAILABLE;
        setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_FAILED,
            PARAM_SYNC_GLOBAL_PHASE_FAILED, 4u,
            PARAM_SYNC_GLOBAL_ERROR_ROUTE);
        g_paramGlobalRequestPending = 0u;
    }
}

static void pollGlobalParamState(void)
{
    paramSyncGlobalState state;
    uint8_t matchesPending;

    if (core4LinkCore4TakeParamGlobalState(&state) == 0u)
    {
        invalidateGlobalParamRoute();
        return;
    }
    g_paramGlobalState = state;
    g_paramGlobalStateValid = 1u;
    matchesPending = (uint8_t) ((g_paramGlobalRequestPending != 0u) &&
        (paramSyncGlobalStateMatchesRequest(&state,
            &g_paramGlobalPendingRequest) != 0u));
    if (observeNewTerminal(&state) != 0u) scheduleParamSlotInspect();
    if (matchesPending == 0u)
    {
        if ((state.flags & PARAM_SYNC_GLOBAL_FLAG_BUSY) != 0u)
        {
            g_externalParamTransactionActive = 1u;
            setParamGlobalExternal(1u);
            setParamGlobalContext(state.action, state.slot);
            setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_PROGRESS, state.phase,
                state.target, state.error);
        }
        else if ((state.flags & PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u)
        {
            g_externalParamTransactionActive = 0u;
            setParamGlobalExternal(0u);
            setParamGlobalContext(PARAM_SYNC_GLOBAL_ACTION_NONE, 0u);
            setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_IDLE, state.phase,
                state.target, state.error);
        }
        else if ((g_externalParamTransactionActive != 0u) &&
                 (paramSyncGlobalStateReady(&state) != 0u))
        {
            g_externalParamTransactionActive = 0u;
            setParamGlobalExternal(0u);
            setParamGlobalContext(PARAM_SYNC_GLOBAL_ACTION_NONE, 0u);
            setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_IDLE, state.phase,
                state.target, state.error);
        }
        return;
    }

    if (state.phase == PARAM_SYNC_GLOBAL_PHASE_SUCCEEDED)
    {
        setParamGlobalExternal(0u);
        g_view.paramGlobalAction = g_paramGlobalPendingRequest.action;
        g_view.paramGlobalSlot = g_paramGlobalPendingRequest.slot;
        if (g_paramGlobalPendingRequest.action ==
            PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        {
            g_view.paramSlotUiState =
                paramSyncGlobalClassifySlotSummary(state.transactionId);
        }
        else
        {
            g_view.lastAction = (g_paramGlobalPendingRequest.action ==
                PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY) ?
                CORE4_MENU_ACTION_LIBRARY_SAVE : CORE4_MENU_ACTION_RUNTIME_LOAD;
            g_view.lastActionOk = 1u;
            g_view.lastActionSlot = g_paramGlobalPendingRequest.slot;
            g_feedbackStartMs = g_tickMs;
            g_paramSlotInspectPending = 1u;
        }
        setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_SUCCESS, state.phase,
            0xFFu, PARAM_SYNC_GLOBAL_ERROR_NONE);
        g_paramGlobalRequestPending = 0u;
        return;
    }
    if (state.phase == PARAM_SYNC_GLOBAL_PHASE_FAILED)
    {
        setParamGlobalExternal(0u);
        g_view.paramGlobalAction = g_paramGlobalPendingRequest.action;
        g_view.paramGlobalSlot = g_paramGlobalPendingRequest.slot;
        if (g_paramGlobalPendingRequest.action ==
            PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
            g_view.paramSlotUiState = PARAM_SYNC_SLOT_UI_UNAVAILABLE;
        setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_FAILED, state.phase,
            state.target, state.error);
        g_paramGlobalRequestPending = 0u;
        return;
    }
    if ((state.flags & PARAM_SYNC_GLOBAL_FLAG_BUSY) != 0u)
    {
        setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_PROGRESS, state.phase,
            state.target, state.error);
    }
}

static uint8_t requestGlobalParamAction(uint8_t action, uint8_t slot)
{
    paramSyncGlobalRequest request;
    uint8_t error;
    if (g_paramGlobalRequestPending != 0u)
        error = PARAM_SYNC_GLOBAL_ERROR_BUSY;
    else if (g_paramGlobalStateValid == 0u)
        error = PARAM_SYNC_GLOBAL_ERROR_ROUTE;
    else if (paramSyncGlobalStateReady(&g_paramGlobalState) == 0u)
    {
        if ((g_paramGlobalState.flags & PARAM_SYNC_GLOBAL_FLAG_RECOVERY) != 0u)
            error = PARAM_SYNC_GLOBAL_ERROR_RECOVERY;
        else if (g_paramGlobalState.readyMask != PARAM_SYNC_GLOBAL_TARGET_MASK)
            error = PARAM_SYNC_GLOBAL_ERROR_INCOMPLETE;
        else
            error = PARAM_SYNC_GLOBAL_ERROR_BUSY;
    }
    else
        error = PARAM_SYNC_GLOBAL_ERROR_NONE;
    if (error != PARAM_SYNC_GLOBAL_ERROR_NONE)
    {
        if (action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
            g_view.paramSlotUiState = PARAM_SYNC_SLOT_UI_UNAVAILABLE;
        setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_FAILED,
            PARAM_SYNC_GLOBAL_PHASE_FAILED, 4u, error);
        return 0u;
    }
    g_paramGlobalRequestSequence++;
    if (g_paramGlobalRequestSequence == 0u) g_paramGlobalRequestSequence = 1u;
    request.producerBootGeneration = core4LinkCore4GetLocalBootGeneration();
    request.sequence = g_paramGlobalRequestSequence;
    request.origin = 4u;
    request.action = action;
    request.slot = slot;
    request.reserved = 0u;
    if (core4LinkCore4QueueParamGlobalRequest(&request) == 0u)
    {
        if (action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
            g_view.paramSlotUiState = PARAM_SYNC_SLOT_UI_UNAVAILABLE;
        setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_FAILED,
            PARAM_SYNC_GLOBAL_PHASE_FAILED, 4u,
            PARAM_SYNC_GLOBAL_ERROR_ROUTE);
        return 0u;
    }
    g_paramGlobalPendingRequest = request;
    g_paramGlobalRequestPending = 1u;
    setParamGlobalExternal(0u);
    setParamGlobalUi(CORE4_MENU_PARAM_GLOBAL_QUEUED,
        PARAM_SYNC_GLOBAL_PHASE_REQUESTED, 0xFFu,
        PARAM_SYNC_GLOBAL_ERROR_NONE);
    g_view.paramGlobalAction = action;
    g_view.paramGlobalSlot = slot;
    if (action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        g_view.paramSlotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
    return 1u;
}

static uint8_t isValidKvmTarget(uint8_t target)
{
    return (uint8_t) ((target == OBSERVER_LINK_KVM_TARGET_CORE0) ||
        (target == OBSERVER_LINK_KVM_TARGET_CORE1) ||
        (target == OBSERVER_LINK_KVM_TARGET_CORE3) ||
        (target == OBSERVER_LINK_KVM_TARGET_CORE4));
}

static void returnHomeForKvmSwitch(void)
{
    syncFromActive();
    g_view.state = CORE4_MENU_HOME;
    g_view.pageIndex = 0;
    g_view.optionIndex = 0;
    g_view.pageScrollTop = 0u;
    g_view.optionScrollTop = 0u;
    g_view.thresholdItem = CORE4_MENU_THRESHOLD_LOW;
    g_view.lastAction = CORE4_MENU_ACTION_NONE;
    g_view.lastActionOk = 0u;
    g_view.selectedParamSlot = 0u;
    g_feedbackStartMs = 0u;
}

static void applyWorkValues(void)
{
    core4VisionParamsStruct candidate = *core4VisionParamsGetActive();

    candidate.exposure = (uint16_t) floatToU32(g_workValues[0]);
    candidate.binaryLow = (uint16_t) floatToU32(g_workValues[1]);
    candidate.binaryHigh = (uint16_t) floatToU32(g_workValues[2]);
    candidate.legacyCannyLow = (uint16_t) floatToU32(g_workValues[3]);
    candidate.legacyCannyHigh = (uint16_t) floatToU32(g_workValues[4]);
    core4VisionParamsCommit(&candidate);
    syncFromActive();
}

static void enterHome(void)
{
    g_view.state = CORE4_MENU_HOME;
    markDirty();
}

static void saveSettings(void)
{
    g_view.lastAction = CORE4_MENU_ACTION_SAVE;
    g_view.lastActionOk = (uint8_t) (core4VisionParamsFlashSave(
                                         core4VisionParamsGetActive()) == CORE4_VISION_PARAMS_SAVE_VERIFIED);
    g_feedbackStartMs = g_tickMs;
    markDirty();
}

static uint8_t handleHome(core4MenuKey key, core4MenuPress press)
{
    if ((key == CORE4_MENU_KEY_3) && (press == CORE4_MENU_PRESS_SHORT))
    {
        g_view.state = CORE4_MENU_THRESHOLD_EDIT;
        g_view.thresholdItem = CORE4_MENU_THRESHOLD_LOW;
        markDirty();
        return 1u;
    }
    if ((key == CORE4_MENU_KEY_4) && (press == CORE4_MENU_PRESS_SHORT))
    {
        g_view.state = CORE4_MENU_PAGE_LIST;
        g_view.pageIndex = 0;
        g_view.pageScrollTop = 0u;
        markDirty();
        return 1u;
    }
    return 0u;
}

static uint8_t handlePageList(core4MenuKey key, core4MenuPress press)
{
    if (press != CORE4_MENU_PRESS_SHORT) return 0u;
    if (key == CORE4_MENU_KEY_1)
    {
        enterHome();
        return 1u;
    }
    if (key == CORE4_MENU_KEY_4)
    {
        g_view.state = CORE4_MENU_OPTION_LIST;
        g_view.optionIndex = 0;
        g_view.optionScrollTop = 0u;
        markDirty();
        scheduleParamSlotInspect();
        return 1u;
    }
    return 0u;
}

static uint8_t handleSlotPage(core4MenuKey key, core4MenuPress press)
{
    if ((key == CORE4_MENU_KEY_5) && (press == CORE4_MENU_PRESS_SHORT))
    {
        enterHome();
        return 1u;
    }
    if (press == CORE4_MENU_PRESS_SHORT)
    {
        if ((key == CORE4_MENU_KEY_2) && (g_view.selectedParamSlot > 0u))
        {
            g_view.selectedParamSlot--;
            scheduleParamSlotInspect();
            return 1u;
        }
        if ((key == CORE4_MENU_KEY_3) &&
            (g_view.selectedParamSlot + 1u < CORE4_VISION_PARAMS_SLOT_COUNT))
        {
            g_view.selectedParamSlot++;
            scheduleParamSlotInspect();
            return 1u;
        }
        if (key == CORE4_MENU_KEY_4)
        {
            if (core4ParamSyncOwnerServiceMutationLocked() != 0u) return 1u;
            if (g_paramGlobalRequestPending == 0u &&
                g_paramSlotInspectPending == 0u &&
                g_view.paramGlobalAction ==
                    PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY &&
                g_view.paramGlobalSlot ==
                    (uint8_t) (g_view.selectedParamSlot + 1u) &&
                g_view.paramSlotUiState == PARAM_SYNC_SLOT_UI_FULL)
            {
                (void) requestGlobalParamAction(
                    PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
                    (uint8_t) (g_view.selectedParamSlot + 1u));
            }
            return 1u;
        }
    }
    if ((key == CORE4_MENU_KEY_1) && (press == CORE4_MENU_PRESS_LONG))
    {
        if (core4ParamSyncOwnerServiceMutationLocked() != 0u) return 1u;
        (void) requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY,
            (uint8_t) (g_view.selectedParamSlot + 1u));
        return 1u;
    }
    return 0u;
}

static uint8_t handleThresholdEdit(core4MenuKey key, core4MenuPress press)
{
    uint8_t lowIndex = (g_view.detectMode == 1u) ? 3u : 1u;
    uint8_t highIndex = (g_view.detectMode == 1u) ? 4u : 2u;
    uint8_t valueIndex;
    float stepShort;
    float stepLong;
    if (core4ParamSyncOwnerServiceMutationLocked() != 0u)
    {
        enterHome();
        return 1u;
    }
    float delta;

    if ((key == CORE4_MENU_KEY_5) && (press == CORE4_MENU_PRESS_LONG))
    {
        saveSettings();
        enterHome();
        return 1u;
    }
    if (press != CORE4_MENU_PRESS_SHORT)
    {
        return 0u;
    }
    if (key == CORE4_MENU_KEY_5)
    {
        g_view.thresholdItem = (core4MenuThresholdItem)
            (((uint8_t) g_view.thresholdItem + 1u) % CORE4_MENU_THRESHOLD_COUNT);
        markDirty();
        return 1u;
    }

    if (g_view.thresholdItem == CORE4_MENU_THRESHOLD_EXPOSURE)
    {
        valueIndex = 0u;
        stepShort = CORE4_VISION_EXPOSURE_STEP_S;
        stepLong = CORE4_VISION_EXPOSURE_STEP_L;
    }
    else
    {
        valueIndex = (g_view.thresholdItem == CORE4_MENU_THRESHOLD_LOW)
                         ? lowIndex
                         : highIndex;
        stepShort = (g_view.detectMode == 1u)
                        ? CORE4_VISION_LEGACY_CANNY_STEP_S
                        : CORE4_VISION_BINARY_STEP_S;
        stepLong = (g_view.detectMode == 1u)
                       ? CORE4_VISION_LEGACY_CANNY_STEP_L
                       : CORE4_VISION_BINARY_STEP_L;
    }

    if (key == CORE4_MENU_KEY_1)
    {
        delta = stepLong;
    }
    else if (key == CORE4_MENU_KEY_2)
    {
        delta = stepShort;
    }
    else if (key == CORE4_MENU_KEY_3)
    {
        delta = -stepShort;
    }
    else if (key == CORE4_MENU_KEY_4)
    {
        delta = -stepLong;
    }
    else
    {
        return 0u;
    }
    *g_options[valueIndex].value += delta;
    applyWorkValues();
    markDirty();
    return 1u;
}

void core4MenuInit(void)
{
    memset(&g_view, 0, sizeof(g_view));
    g_view.state = CORE4_MENU_HOME;
    g_view.pageIndex = 0;
    g_view.optionIndex = 0;
    g_view.screenRevision = 1u;
    g_view.kvmDesiredTarget = OBSERVER_LINK_KVM_TARGET_CORE0;
    g_view.kvmInputOwner = OBSERVER_LINK_KVM_TARGET_NONE;
    g_tickMs = 0u;
    g_feedbackStartMs = 0u;
    g_lastValidDesiredTarget = OBSERVER_LINK_KVM_TARGET_CORE0;
    g_lastValidDesiredTargetPrimed = 1u;
    g_view.selectedParamSlot = 0u;
    g_view.paramGlobalTarget = 0xFFu;
    g_paramGlobalRequestSequence = 0u;
    g_paramGlobalStateValid = 0u;
    g_paramGlobalRequestPending = 0u;
    g_paramSlotInspectPending = 0u;
    g_externalParamTransactionActive = 0u;
    g_lastTerminalCoordinatorBoot = 0u;
    g_lastTerminalRequestBoot = 0u;
    g_lastTerminalRequestSequence = 0u;
    memset(&g_paramGlobalState, 0, sizeof(g_paramGlobalState));
    memset(&g_paramGlobalPendingRequest, 0, sizeof(g_paramGlobalPendingRequest));
    g_view.paramSlotUiState = PARAM_SYNC_SLOT_UI_UNKNOWN;
    syncFromActive();
}

void core4MenuTick(uint32_t tickMs)
{
    g_tickMs = tickMs;
    pollGlobalParamState();
    if ((core4ParamSyncOwnerServiceMutationLocked() == 0u) &&
        (g_workValuesRevision != core4VisionParamsGetRevision()))
    {
        syncFromActive();
        markDirty();
    }
    if ((g_view.lastAction != CORE4_MENU_ACTION_NONE) &&
        ((uint32_t) (tickMs - g_feedbackStartMs) >= CORE4_MENU_FEEDBACK_MS))
    {
        g_view.lastAction = CORE4_MENU_ACTION_NONE;
        markDirty();
    }
    if ((g_paramSlotInspectPending != 0u) &&
        (g_view.lastAction == CORE4_MENU_ACTION_NONE) &&
        (g_paramGlobalRequestPending == 0u) &&
        (g_paramGlobalStateValid != 0u) &&
        (paramSyncGlobalStateReady(&g_paramGlobalState) != 0u) &&
        requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY,
            (uint8_t) (g_view.selectedParamSlot + 1u)) != 0u)
    {
        g_paramSlotInspectPending = 0u;
    }
}

void core4MenuSetDetectMode(uint8_t detectMode)
{
    uint8_t normalized = (detectMode == 1u) ? 1u : 0u;

    if (g_view.detectMode != normalized)
    {
        g_view.detectMode = normalized;
        markDirty();
    }
}

void core4MenuSetLinkState(uint8_t linkReady, uint8_t lastCameraControlState)
{
    uint8_t ready = (linkReady != 0u) ? 1u : 0u;
    uint8_t controlState = (lastCameraControlState <= 2u) ?
        lastCameraControlState : 0u;
    uint8_t changed = (uint8_t) ((g_view.linkReady != ready) ||
        (g_view.lastCameraControlState != controlState));

    if (ready == 0u)
    {
        invalidateGlobalParamRoute();
        if ((g_view.linkReady != 0u) ||
            (g_view.state != CORE4_MENU_HOME) ||
            (g_view.lastAction != CORE4_MENU_ACTION_NONE))
        {
            changed = 1u;
            /* 断链中止编辑且不触发保存；固定回HOME继续单板视觉调试。 */
            syncFromActive();
            g_view.state = CORE4_MENU_HOME;
            g_view.thresholdItem = CORE4_MENU_THRESHOLD_LOW;
            g_view.lastAction = CORE4_MENU_ACTION_NONE;
            g_view.lastActionOk = 0u;
            g_feedbackStartMs = 0u;
        }
    }
    g_view.linkReady = ready;
    g_view.lastCameraControlState = controlState;
    if (changed != 0u)
    {
        markDirty();
    }
}

void core4MenuSetControlOwned(uint8_t controlOwned)
{
    uint8_t owned = ((g_view.linkReady != 0u) && (controlOwned != 0u)) ? 1u : 0u;

    if (g_view.controlOwned != owned)
    {
        g_view.controlOwned = owned;
        markDirty();
    }
}

void core4MenuSetKvmRoute(uint8_t desiredTarget, uint8_t inputOwner)
{
    if ((isValidKvmTarget(desiredTarget) != 0u) &&
        (g_lastValidDesiredTargetPrimed != 0u) &&
        (g_lastValidDesiredTarget == OBSERVER_LINK_KVM_TARGET_CORE4) &&
        (desiredTarget != OBSERVER_LINK_KVM_TARGET_CORE4))
    {
        returnHomeForKvmSwitch();
    }
    if (isValidKvmTarget(desiredTarget) != 0u)
    {
        g_lastValidDesiredTarget = desiredTarget;
        g_lastValidDesiredTargetPrimed = 1u;
    }
    if ((g_view.kvmDesiredTarget != desiredTarget) ||
        (g_view.kvmInputOwner != inputOwner))
    {
        g_view.kvmDesiredTarget = desiredTarget;
        g_view.kvmInputOwner = inputOwner;
        markDirty();
    }
}

uint8_t core4MenuSubmitKey(core4MenuKey key, core4MenuPress press)
{
    if ((key > CORE4_MENU_KEY_5) || (press > CORE4_MENU_PRESS_LONG))
    {
        return 0u;
    }
    if (g_view.lastAction != CORE4_MENU_ACTION_NONE)
    {
        /* 成功提示期间确认并吞掉已送达事件，禁止上游把旧按键重放。 */
        return 1u;
    }
    if (g_view.linkReady == 0u)
    {
        return 0u;
    }
    if ((g_lastValidDesiredTargetPrimed == 0u) ||
        (g_lastValidDesiredTarget != OBSERVER_LINK_KVM_TARGET_CORE4))
    {
        return 0u;
    }

    switch (g_view.state)
    {
        case CORE4_MENU_HOME:
            return handleHome(key, press);
        case CORE4_MENU_PAGE_LIST:
            return handlePageList(key, press);
        case CORE4_MENU_OPTION_LIST:
            return handleSlotPage(key, press);
        case CORE4_MENU_EDIT:
            enterHome();
            return 0u;
        case CORE4_MENU_THRESHOLD_EDIT:
            return handleThresholdEdit(key, press);
        case CORE4_MENU_WAIT_LINK:
            return 0u;
        default:
            return 0u;
    }
}

void core4MenuGetView(core4MenuView *view)
{
    if (view != NULL)
    {
        *view = g_view;
    }
}

uint8_t core4MenuGetPageCount(void)
{
    return 1u;
}

const char *core4MenuGetPageName(uint8_t pageIndex)
{
    return (pageIndex == 0u) ? "Param Slots" : "";
}

uint8_t core4MenuGetOptionCount(uint8_t pageIndex)
{
    return (pageIndex == 0u) ? 1u : 0u;
}

const char *core4MenuGetOptionName(uint8_t pageIndex, uint8_t optionIndex)
{
    return ((pageIndex == 0u) && (optionIndex == 0u)) ? "Slot" : "";
}

double core4MenuGetOptionValue(uint8_t pageIndex, uint8_t optionIndex)
{
    return ((pageIndex == 0u) && (optionIndex == 0u))
        ? (double) (g_view.selectedParamSlot + 1u) : 0.0;
}

void core4MenuFormatValue(double value,
    char output[CORE4_MENU_VALUE_CHARS + 1u])
{
    uint8_t position;
    uint8_t negative = 0u;
    uint32_t integerPart;

    if (output == NULL)
    {
        return;
    }
    memset(output, ' ', CORE4_MENU_VALUE_CHARS);
    output[CORE4_MENU_VALUE_CHARS] = '\0';

    if (value < 0.0)
    {
        negative = 1u;
        value = -value;
    }
    integerPart = (uint32_t) (value + 0.5);

    position = CORE4_MENU_VALUE_CHARS;
    do
    {
        output[--position] = (char) ('0' + (integerPart % 10u));
        integerPart /= 10u;
    } while ((integerPart != 0u) && (position > 0u));
    if ((negative != 0u) && (position > 0u))
    {
        output[--position] = '-';
    }
}
