#include "menu.h"
#include "menuInternal.h"

#include <string.h>

#include "menuKeyRemote.h"
#include "zf_common_font.h"

#include "configBeaconDetect.h"
#include "core1Loop.h"
#include "coreDataTransfer.h"
#include "../comm/paramSyncOwnerService.h"
#include "visionParams.h"

/*
 * core1 menuInput.c — 按键状态机 handler(按 menuState 分发) + 清屏/填充反馈/滚动维护。
 * 移植自 core0, 编辑即时生效调 applyVisionLocal()。按键经 menuKeyRemote(核间透传)。
 */

static void moveSelectionAndScroll(int8_t* index, uint8_t count, int8_t delta)
{
    if (count == 0u)
    {
        *index = 0;
        scrollTop = 0u;
        return;
    }
    *index = (int8_t) (*index + delta);
    if (*index < 0) *index = (int8_t) (count - 1u);
    else if (*index >= (int8_t) count) *index = 0;

    if ((uint8_t) *index < scrollTop) scrollTop = (uint8_t) *index;
    else if ((uint8_t) *index >= scrollTop + VISIBLE_ROWS)
        scrollTop = (uint8_t) ((uint8_t) *index - VISIBLE_ROWS + 1u);
}

static void pageListMove(int8_t delta);

static uint32_t paramGlobalRequestSequence;
static uint32_t pendingParamGlobalCoordinatorBoot;
static paramSyncGlobalRequest pendingParamGlobalRequest;
static menuParamGlobalUiSnapshot paramGlobalUi;
static uint8_t pendingParamGlobalRequestValid;
static paramSyncGlobalState latestParamGlobalState;
static uint32_t latestParamGlobalStateLastAdvanceMs;
static uint8_t latestParamGlobalStatePrimed;
static uint8_t latestParamGlobalStateValid;
static uint8_t pendingParamSlotInspect;
static uint8_t requestGlobalParamAction(uint8_t action, uint8_t slot);

static void scheduleParamSlotInspect(void)
{
    pendingParamSlotInspect = 1u;
    paramGlobalUi.slotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
    forceRedraw = 1u;
}

#define MENU_PARAM_GLOBAL_STATE_FRESH_MS (300u)

static uint8_t tryReadFreshParamGlobalState(paramSyncGlobalState *state)
{
    paramSyncGlobalState sampled;
    uint32_t nowMs = core1RuntimeGetTickMs();
    if (state == 0) return 0u;
    if (coreDataTryReadParamGlobalState(&sampled) != 0u)
    {
        if (latestParamGlobalStatePrimed == 0u ||
            sampled.coordinatorBootGeneration !=
                latestParamGlobalState.coordinatorBootGeneration)
        {
            latestParamGlobalState = sampled;
            latestParamGlobalStateLastAdvanceMs = nowMs;
            latestParamGlobalStatePrimed = 1u;
            latestParamGlobalStateValid = 0u;
        }
        else if ((int32_t) (sampled.sequence -
                     latestParamGlobalState.sequence) > 0)
        {
            latestParamGlobalState = sampled;
            latestParamGlobalStateLastAdvanceMs = nowMs;
            latestParamGlobalStateValid = 1u;
        }
    }
    if (latestParamGlobalStatePrimed == 0u ||
        latestParamGlobalStateValid == 0u ||
        (uint32_t) (nowMs - latestParamGlobalStateLastAdvanceMs) >=
            MENU_PARAM_GLOBAL_STATE_FRESH_MS)
    {
        latestParamGlobalStateValid = 0u;
        return 0u;
    }
    *state = latestParamGlobalState;
    return 1u;
}

void menuParamGlobalReset(void)
{
    memset(&pendingParamGlobalRequest, 0, sizeof(pendingParamGlobalRequest));
    memset(&paramGlobalUi, 0, sizeof(paramGlobalUi));
    paramGlobalUi.target = 0xFFu;
    pendingParamGlobalRequestValid = 0u;
    pendingParamGlobalCoordinatorBoot = 0u;
    memset(&latestParamGlobalState, 0, sizeof(latestParamGlobalState));
    latestParamGlobalStateLastAdvanceMs = 0u;
    latestParamGlobalStatePrimed = 0u;
    latestParamGlobalStateValid = 0u;
    pendingParamSlotInspect = 0u;
    paramGlobalUi.slotUiState = PARAM_SYNC_SLOT_UI_UNKNOWN;
}

void menuParamGlobalGetUi(menuParamGlobalUiSnapshot *snapshot)
{
    if (snapshot != 0) *snapshot = paramGlobalUi;
}

void menuParamGlobalPoll(void)
{
    paramSyncGlobalState state;
    uint8_t nextUi;
    uint32_t nextDiagnostic = 0u;
    if (pendingParamGlobalRequestValid == 0u)
    {
        if (pendingParamSlotInspect != 0u &&
            tryReadFreshParamGlobalState(&state) != 0u &&
            paramSyncGlobalStateReady(&state) != 0u &&
            requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY,
                (uint8_t) paramSlotSelection) != 0u)
            pendingParamSlotInspect = 0u;
        return;
    }
    if (tryReadFreshParamGlobalState(&state) == 0u)
    {
        memset(&state, 0, sizeof(state));
        nextUi = MENU_PARAM_GLOBAL_FAILED;
        state.phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
        state.target = 1u;
        state.error = (latestParamGlobalStatePrimed != 0u &&
            latestParamGlobalState.coordinatorBootGeneration !=
                pendingParamGlobalCoordinatorBoot) ?
            PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART :
            PARAM_SYNC_GLOBAL_ERROR_ROUTE;
        pendingParamGlobalRequestValid = 0u;
    }
    else if (state.coordinatorBootGeneration != pendingParamGlobalCoordinatorBoot)
    {
        nextUi = MENU_PARAM_GLOBAL_FAILED;
        state.phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
        state.target = 1u;
        state.error = PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART;
        pendingParamGlobalRequestValid = 0u;
    }
    else if (paramSyncGlobalStateMatchesRequest(&state,
                 &pendingParamGlobalRequest) != 0u &&
             (state.flags & PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u)
    {
        uint8_t completedAction = pendingParamGlobalRequest.action;
        uint8_t completedSlot = pendingParamGlobalRequest.slot;
        nextUi = ((state.flags & PARAM_SYNC_GLOBAL_FLAG_OK) != 0u) ?
            MENU_PARAM_GLOBAL_SUCCESS : MENU_PARAM_GLOBAL_FAILED;
        nextDiagnostic = (nextUi == MENU_PARAM_GLOBAL_FAILED) ?
            state.transactionId : 0u;
        paramGlobalUi.action = completedAction;
        paramGlobalUi.slot = completedSlot;
        if (completedAction == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        {
            if (completedSlot == (uint8_t) paramSlotSelection)
                paramGlobalUi.slotUiState = (nextUi == MENU_PARAM_GLOBAL_SUCCESS) ?
                    paramSyncGlobalClassifySlotSummary(state.transactionId) :
                    PARAM_SYNC_SLOT_UI_UNAVAILABLE;
        }
        else if (nextUi == MENU_PARAM_GLOBAL_SUCCESS)
        {
            menuRequestParamFeedback((completedAction ==
                PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY) ? RGB565_GREEN :
                RGB565_RED, completedAction, completedSlot);
            pendingParamSlotInspect = 1u;
        }
        pendingParamGlobalRequestValid = 0u;
    }
    else if (paramSyncGlobalStateMatchesRequest(&state,
                 &pendingParamGlobalRequest) != 0u &&
             (state.flags & PARAM_SYNC_GLOBAL_FLAG_BUSY) != 0u)
        nextUi = MENU_PARAM_GLOBAL_PROGRESS;
    else if (paramSyncGlobalStateReady(&state) == 0u)
    {
        nextUi = MENU_PARAM_GLOBAL_FAILED;
        state.phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
        state.target = 1u;
        state.error = ((state.flags & PARAM_SYNC_GLOBAL_FLAG_RECOVERY) != 0u) ?
            PARAM_SYNC_GLOBAL_ERROR_RECOVERY :
            (((state.flags & PARAM_SYNC_GLOBAL_FLAG_BUSY) != 0u) ?
                PARAM_SYNC_GLOBAL_ERROR_BUSY : PARAM_SYNC_GLOBAL_ERROR_ROUTE);
        pendingParamGlobalRequestValid = 0u;
    }
    else
        return;
    if (paramGlobalUi.state != nextUi || paramGlobalUi.phase != state.phase ||
        paramGlobalUi.target != state.target || paramGlobalUi.error != state.error ||
        paramGlobalUi.diagnostic != nextDiagnostic)
    {
        paramGlobalUi.state = nextUi;
        paramGlobalUi.phase = state.phase;
        paramGlobalUi.target = state.target;
        paramGlobalUi.error = state.error;
        paramGlobalUi.diagnostic = nextDiagnostic;
        forceRedraw = 1u;
    }
}

static uint8_t requestGlobalParamAction(uint8_t action, uint8_t slot)
{
    paramSyncGlobalState state;
    paramSyncGlobalRequest request;
    if (pendingParamGlobalRequestValid != 0u ||
        paramSyncOwnerServiceMutationLocked() != 0u ||
        tryReadFreshParamGlobalState(&state) == 0u ||
        paramSyncGlobalStateReady(&state) == 0u) return 0u;
    paramGlobalRequestSequence++;
    if (paramGlobalRequestSequence == 0u) paramGlobalRequestSequence = 1u;
    memset(&request, 0, sizeof(request));
    request.producerBootGeneration = coreDataGetPlanBootGeneration();
    request.sequence = paramGlobalRequestSequence;
    request.origin = 1u;
    request.action = action;
    request.slot = slot;
    if (paramSyncGlobalRequestIsValid(&request) == 0u) return 0u;
    coreDataWriteParamGlobalRequest(&request);
    pendingParamGlobalRequest = request;
    pendingParamGlobalCoordinatorBoot = state.coordinatorBootGeneration;
    pendingParamGlobalRequestValid = 1u;
    paramGlobalUi.state = MENU_PARAM_GLOBAL_QUEUED;
    paramGlobalUi.phase = PARAM_SYNC_GLOBAL_PHASE_REQUESTED;
    paramGlobalUi.target = 0xFFu;
    paramGlobalUi.error = PARAM_SYNC_GLOBAL_ERROR_NONE;
    paramGlobalUi.diagnostic = 0u;
    paramGlobalUi.action = action;
    paramGlobalUi.slot = slot;
    if (action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        paramGlobalUi.slotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
    forceRedraw = 1u;
    return 1u;
}

void clearScreenForState(void)
{
    menuRequestScreenClear();
}

static void enterPageList(uint8_t resetSelection)
{
    menuCurrentState = MENU_PAGE_LIST;
    if (resetSelection)
    {
        pageIdx = 0;
        scrollTop = 0u;
    }
    else
    {
        scrollTop = 0u;
        pageListMove(0);
    }
    clearScreenForState();
}

static void enterOptionList(void)
{
    if (pageIdx < 0 || (uint8_t) pageIdx >= menuPageCount
        || menuPages[pageIdx].optionCount == 0u)
    {
        forceRedraw = 1u;
        return;
    }
    menuCurrentState = MENU_OPTION_LIST;
    optIdx = 0;
    scrollTop = 0u;
    if ((uint8_t) pageIdx == paramSlotsPageIndex)
        scheduleParamSlotInspect();
    clearScreenForState();
}

/* 填充反馈请求由循环尾执行，保持 MENU_FEEDBACK_HOLD_TICKS×10ms 后清屏重绘。 */
static void menuFlashFeedback(uint16_t color)
{
    menuRequestFeedback(color);
}

static void pageListMove(int8_t delta)
{
    if (menuPageCount == 0u)
    {
        moveSelectionAndScroll(&pageIdx, menuPageCount, delta);
        return;
    }
    moveSelectionAndScroll(&pageIdx, menuPageCount, delta);
    forceRedraw = 1u;
}

/* 发车页: K1 进菜单 / K3 进阈值编辑器 / K4 短:保存 长:恢复默认。(K2/K5 预留) */
void handleHomeKeys(void)
{
    if (paramSyncOwnerServiceMutationLocked() != 0u) return;

    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        enterPageList(1u);
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        menuCurrentState = MENU_THRESH_EDIT;
        threshSel = THRESH_SEL_CANNY_LOW;
        clearScreenForState();
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        menuRequestSaveSettings();
        menuFlashFeedback(RGB565_GREEN); /* 保存确认绿屏 */
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_LONG_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        menuRequestRestoreDefaults();
        menuFlashFeedback(RGB565_RED); /* 恢复默认红屏 */
    }
}

void handlePageListKeys(void)
{
    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        enterOptionList();
    }
    else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        pageListMove(+1);
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        pageListMove(-1);
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        menuCurrentState = MENU_HOME;
        clearScreenForState();
    }
    else if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        if (paramSyncOwnerServiceMutationLocked() == 0u)
        {
            menuRequestSaveSettings();
            menuCurrentState = MENU_HOME;
            menuFlashFeedback(RGB565_GREEN);
        }
    }
}

void handleOptionListKeys(void)
{
    menuPageStruct* pg;

    if (pageIdx < 0 || (uint8_t) pageIdx >= menuPageCount)
    {
        enterPageList(0u);
        return;
    }
    pg = &menuPages[pageIdx];

    if ((uint8_t) pageIdx == paramSlotsPageIndex)
    {
        uint8_t slot = (uint8_t) paramSlotSelection;
        uint8_t ok = 0u;
        if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
        {
            menuKeyClear(MENU_KEY_4);
            if (paramGlobalUi.slotUiState == PARAM_SYNC_SLOT_UI_FULL)
            {
                ok = requestGlobalParamAction(
                    PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME, slot);
            }
            (void) ok;
        }
        else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
        {
            menuKeyClear(MENU_KEY_2);
            paramSlotSelection = (float) ((slot < 5u) ? slot + 1u : 1u);
            scheduleParamSlotInspect();
        }
        else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
        {
            menuKeyClear(MENU_KEY_3);
            paramSlotSelection = (float) ((slot > 1u) ? slot - 1u : 5u);
            scheduleParamSlotInspect();
        }
        else if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
        {
            menuKeyClear(MENU_KEY_5);
            enterPageList(0u);
        }
        else if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_LONG_PRESS)
        {
            menuKeyClear(MENU_KEY_1);
            ok = requestGlobalParamAction(
                PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY, slot);
            (void) ok;
        }
        return;
    }

    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        if (paramSyncOwnerServiceMutationLocked() == 0u &&
            pg->optionCount > 0u && optIdx >= 0 && optIdx < (int8_t) pg->optionCount
            && pg->opt[optIdx] != 0)
        {
            menuCurrentState = MENU_EDIT;
            forceRedraw = 1u;
        }
    }
    else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        moveSelectionAndScroll(&optIdx, pg->optionCount, +1);
        forceRedraw = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        moveSelectionAndScroll(&optIdx, pg->optionCount, -1);
        forceRedraw = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        enterPageList(0u);
    }
    else if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        if (paramSyncOwnerServiceMutationLocked() == 0u)
        {
            menuRequestSaveSettings();
            menuCurrentState = MENU_HOME;
            menuFlashFeedback(RGB565_GREEN);
        }
    }
}

void handleEditKeys(void)
{
    menuPageStruct* pg;
    float delta = 0.0f;
    uint8_t hasDelta = 0u;

    if (pageIdx < 0 || (uint8_t) pageIdx >= menuPageCount)
    {
        enterPageList(0u);
        return;
    }
    pg = &menuPages[pageIdx];

    if (paramSyncOwnerServiceMutationLocked() != 0u)
    {
        menuCurrentState = MENU_OPTION_LIST;
        clearScreenForState();
        return;
    }

    if (optIdx < 0 || optIdx >= (int8_t) pg->optionCount || pg->opt[optIdx] == 0)
    {
        menuCurrentState = MENU_OPTION_LIST;
        clearScreenForState();
        return;
    }

    /* K1 +大 / K2 +小 / K3 -小 / K4 -大 / K5 回选项列表 */
    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        delta = pg->stepL[optIdx];
        hasDelta = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        delta = pg->stepS[optIdx];
        hasDelta = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        delta = -pg->stepS[optIdx];
        hasDelta = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        delta = -pg->stepL[optIdx];
        hasDelta = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        menuCurrentState = MENU_OPTION_LIST;
        clearScreenForState();
        return;
    }

    if (hasDelta)
    {
        *pg->opt[optIdx] += delta;
        applyVisionLocal(); /* 钳位 + 热重载, 下一帧即生效 */
        forceRedraw = 1u;
    }
}

/* 阈值编辑器: K1 +大 / K2 +小 / K3 -小 / K4 -大(作用于当前 DetectMode 的 Lo/Hi/Exp);
 *   K5 短:切项(Lo→Hi→Exp) 长:保存回发车页。 */
void handleThreshEditKeys(void)
{
    float stepL;
    float stepS;
    float delta = 0.0f;
    uint8_t hasDelta = 0u;

    if (paramSyncOwnerServiceMutationLocked() != 0u)
    {
        menuCurrentState = MENU_HOME;
        clearScreenForState();
        return;
    }

    if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_LONG_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        menuRequestSaveSettings();
        menuCurrentState = MENU_HOME;
        menuFlashFeedback(RGB565_GREEN);
        return;
    }
    if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        threshSel = (threshSelEnum) ((threshSel + 1u) % THRESH_SEL_COUNT); /* Lo → Hi → Exp */
        forceRedraw = 1u;
        return;
    }

    if (threshSel == THRESH_SEL_EXPOSURE)
    {
        stepL = VISION_EXPOSURE_STEP_LONG;
        stepS = VISION_EXPOSURE_STEP_SHORT;
    }
    else
    {
        stepL = VISION_CANNY_STEP_LONG;
        stepS = VISION_CANNY_STEP_SHORT;
    }

    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        delta = stepL;
        hasDelta = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        delta = stepS;
        hasDelta = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        delta = -stepS;
        hasDelta = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        delta = -stepL;
        hasDelta = 1u;
    }

    if (hasDelta)
    {
        if (threshSel == THRESH_SEL_CANNY_LOW)
        {
            if (detectModeF >= 0.5f) legacyCannyLowF += delta;
            else cannyLowF += delta;
        }
        else if (threshSel == THRESH_SEL_CANNY_HIGH)
        {
            if (detectModeF >= 0.5f) legacyCannyHighF += delta;
            else cannyHighF += delta;
        }
        else
        {
            exposureF += delta;
        }
        applyVisionLocal(); /* 钳位 + 热重载, 下一帧两图即更新 */
        forceRedraw = 1u;
    }
}
