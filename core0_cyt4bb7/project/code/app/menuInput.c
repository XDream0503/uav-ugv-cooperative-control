#include "menu.h"
#include "menuInternal.h"
#include "menuParamSlots.h"
#include "paramSyncOwnerService.h"

#include <string.h>

#include "menuKey.h"
#include "zf_common_font.h"

#include "boardConfig.h" /* GLOBAL_PARAM_PERSIST_ENABLE 编译期开关 */
#include "configVision.h"
#include "image.h"

/*
 * menuInput.c — 按键状态机 handler（按 menuState 分发）+ 屏幕清屏/填充反馈/滚动窗口维护。
 *   编辑即时生效：视觉项调 applyVisionLocal()，飞控项 applyAfterEdit() 推 cm_7_0（见 menuModel.c）。
 */

/* ============================================================
 * 滚动窗口维护
 * ============================================================ */
static void clampSelAndScroll(uint8_t count)
{
    if (count == 0u)
    {
        optIdx = 0;
        scrollTop = 0u;
        return;
    }
    if (optIdx < 0) optIdx = (int8_t) (count - 1u);
    else if (optIdx >= (int8_t) count) optIdx = 0;

    if ((uint8_t) optIdx < scrollTop) scrollTop = (uint8_t) optIdx;
    else if ((uint8_t) optIdx >= scrollTop + VISIBLE_ROWS)
        scrollTop = (uint8_t) ((uint8_t) optIdx - VISIBLE_ROWS + 1u);
}

static void pageListMove(int8_t delta);
static void menuFlashFeedback(uint16_t color);
static uint8_t remoteStatusHome(void);
static uint8_t remoteStatusLaunchHome(void);

static void discardAllPhysicalKeysUntilRelease(void)
{
    uint8_t k;
    for (k = 0u; k < (uint8_t) MENU_KEY_COUNT; k++)
    {
        menuKeyDiscardUntilRelease((menuKeyIndexEnum) k);
    }
}

#define REMOTE_DEFERRED_KEY_MAX_AGE_MS (600u)

static void clearDeferredRemoteKey(void)
{
    remoteDeferredKeyValid = 0u;
    remoteDeferredKeyId = 0u;
    remoteDeferredKeyState = 0u;
    remoteDeferredKeyTickMs = 0u;
}

static void captureOneSafeRemoteKeyWhilePending(void)
{
    uint8_t k;

    /* 只允许一个同路由菜单短按跨ACK窗口。K5可能触发保存或发车，始终禁止
     * 排队；K4仅在非HOME页暂存，并在发送前再次核对页面仍未回HOME。 */
    if (remoteDeferredKeyValid == 0u)
    {
        for (k = 0u; k <= (uint8_t) MENU_KEY_4; k++)
        {
            if ((menuKeyGetState((menuKeyIndexEnum) k) == MENU_KEY_SHORT_PRESS) &&
                !((k == (uint8_t) MENU_KEY_4) &&
                  (remoteStatusLaunchHome() != 0u)))
            {
                remoteDeferredKeyValid = 1u;
                remoteDeferredKeyId = k;
                remoteDeferredKeyState = (uint8_t) MENU_KEY_SHORT_PRESS;
                remoteDeferredKeyTickMs = menuTickMs;
                break;
            }
        }
    }
    discardAllPhysicalKeysUntilRelease();
}

static void selectKvmTarget(uint8_t target, uint8_t enterThresholdAfterOwner)
{
    menuKeyTargetCore = target;
    menuKvmRouteEpoch++;
    if (menuKvmRouteEpoch == 0u) menuKvmRouteEpoch = 1u;
    remoteKeySeq = 0u;
    remoteKeyPending = 0u;
    remoteRouteRestartPending = 0u;
    remoteEnterThresholdPending = enterThresholdAfterOwner ? 1u : 0u;
    clearDeferredRemoteKey();
    menuState = MENU_HOME;
    discardAllPhysicalKeysUntilRelease();
    menuPushParams();
    clearScreenForState();
}

static void restartRemoteRoute(void)
{
    /* 目标核是操作员意图，协议重同步只能重建同一目标的租约，不能擅自改回 Core0。 */
    menuKvmRouteEpoch++;
    if (menuKvmRouteEpoch == 0u) menuKvmRouteEpoch = 1u;
    remoteKeySeq = 0u;
    remoteKeyPending = 0u;
    remoteRouteRestartPending = 0u;
    clearDeferredRemoteKey();
    discardAllPhysicalKeysUntilRelease();
    menuPushParams();
    forceRedraw = 1u;
}

static uint8_t remoteStatusFresh(void)
{
    uint8_t selectedValid;
    if ((kvmRx.magic != CORE_DATA_READY_MAGIC) ||
        (kvmRx.routeSession != bootEpoch) ||
        (kvmRx.routeEpoch != menuKvmRouteEpoch) ||
        (kvmRx.target != menuKeyTargetCore) ||
        (kvmRx.activeTarget != menuKeyTargetCore) ||
        ((kvmRx.flags & UART_LINK_KVM_FLAG_PEER_RESTART) != 0u) ||
        ((kvmRx.flags & (UART_LINK_KVM_FLAG_ROUTE_ACCEPTED | UART_LINK_KVM_FLAG_LEASE_VALID)) !=
         (UART_LINK_KVM_FLAG_ROUTE_ACCEPTED | UART_LINK_KVM_FLAG_LEASE_VALID)))
    {
        return 0u;
    }
    /* Core4 当前 STATUS 无独立菜单 VALID 位；route accepted + lease + activeTarget
     * 已构成 owner 建立事实，也是自动进入阈值页的触发边界。 */
    if (menuKeyTargetCore == UART_LINK_KVM_TARGET_CORE4) return 1u;
    selectedValid = (menuKeyTargetCore == UART_LINK_KVM_TARGET_CORE1)
        ? UART_LINK_KVM_FLAG_CORE1_VALID : UART_LINK_KVM_FLAG_CORE3_VALID;
    return (uint8_t) ((kvmRx.flags & selectedValid) != 0u);
}

static uint8_t remoteStatusHome(void)
{
    uint8_t homeFlag = (menuKeyTargetCore == UART_LINK_KVM_TARGET_CORE1)
        ? UART_LINK_KVM_FLAG_CORE1_HOME : UART_LINK_KVM_FLAG_CORE3_HOME;
    return (uint8_t) ((kvmRx.flags & homeFlag) != 0u);
}

static uint8_t remoteStatusPeerRestarted(void)
{
    return (uint8_t) ((kvmRx.magic == CORE_DATA_READY_MAGIC) &&
        (kvmRx.routeSession == bootEpoch) &&
        (kvmRx.routeEpoch == menuKvmRouteEpoch) &&
        (kvmRx.target == menuKeyTargetCore) &&
        ((kvmRx.flags & UART_LINK_KVM_FLAG_PEER_RESTART) != 0u));
}

void clearScreenForState(void)
{
    menuRequestScreenClear();
}

static void scheduleParamSlotInspect(void);

static void enterPageList(uint8_t resetSelection)
{
    menuState = MENU_PAGE_LIST;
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
    if ((pageIdx >= 0) && ((uint8_t) pageIdx == paramSlotPageIndex))
    {
        if (selectedParamSlot < 1u || selectedParamSlot > MENU_PARAM_SLOT_COUNT)
            selectedParamSlot = 1u;
        menuState = MENU_PARAM_SLOTS;
        scheduleParamSlotInspect();
        clearScreenForState();
        return;
    }
    if (pageIdx < 0 || (uint8_t) pageIdx >= menuPageCount
        || menuPages[pageIdx].optionCount == 0u)
    {
        forceRedraw = 1u;
        return;
    }
    menuState = MENU_OPTION_LIST;
    optIdx = 0;
    scrollTop = 0u;
    clearScreenForState();
}

static uint8_t remoteStatusLaunchHome(void)
{
    if (menuKeyTargetCore == UART_LINK_KVM_TARGET_CORE4) return 0u;
    return remoteStatusHome();
}

static uint32_t paramGlobalRequestSequence;
static uint32_t pendingParamGlobalCoordinatorBoot;
static paramSyncGlobalRequest pendingParamGlobalRequest;
static menuParamGlobalUiSnapshot paramGlobalUi;
static uint8_t pendingParamGlobalRequestValid;
static uint8_t pendingParamSlotInspect;
static uint8_t requestGlobalParamAction(uint8_t action, uint8_t slot);

static void scheduleParamSlotInspect(void)
{
    pendingParamSlotInspect = 1u;
    paramGlobalUi.slotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
    forceRedraw = 1u;
}

void menuParamGlobalReset(void)
{
    memset(&pendingParamGlobalRequest, 0, sizeof(pendingParamGlobalRequest));
    memset(&paramGlobalUi, 0, sizeof(paramGlobalUi));
    paramGlobalUi.target = 0xFFu;
    pendingParamGlobalRequestValid = 0u;
    pendingParamSlotInspect = 0u;
    pendingParamGlobalCoordinatorBoot = 0u;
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
    if (pendingParamGlobalRequestValid == 0u)
    {
        if (pendingParamSlotInspect != 0u &&
            coreDataTryReadParamGlobalState(&state) != 0u &&
            paramSyncGlobalStateReady(&state) != 0u &&
            requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY,
                selectedParamSlot) != 0u)
            pendingParamSlotInspect = 0u;
        return;
    }
    if (coreDataTryReadParamGlobalState(&state) == 0u) return;
    if (state.coordinatorBootGeneration != pendingParamGlobalCoordinatorBoot)
    {
        nextUi = MENU_PARAM_GLOBAL_FAILED;
        state.phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
        state.target = 0u;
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
        paramGlobalUi.action = completedAction;
        paramGlobalUi.slot = completedSlot;
        if (completedAction == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        {
            if (completedSlot == selectedParamSlot)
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
        state.target = 0u;
        state.error = ((state.flags & PARAM_SYNC_GLOBAL_FLAG_RECOVERY) != 0u) ?
            PARAM_SYNC_GLOBAL_ERROR_RECOVERY :
            (((state.flags & PARAM_SYNC_GLOBAL_FLAG_BUSY) != 0u) ?
                PARAM_SYNC_GLOBAL_ERROR_BUSY : PARAM_SYNC_GLOBAL_ERROR_ROUTE);
        pendingParamGlobalRequestValid = 0u;
    }
    else
        return;
    if (paramGlobalUi.state != nextUi || paramGlobalUi.phase != state.phase ||
        paramGlobalUi.target != state.target || paramGlobalUi.error != state.error)
    {
        paramGlobalUi.state = nextUi;
        paramGlobalUi.phase = state.phase;
        paramGlobalUi.target = state.target;
        paramGlobalUi.error = state.error;
        forceRedraw = 1u;
    }
}

static uint8_t requestGlobalParamAction(uint8_t action, uint8_t slot)
{
    paramSyncGlobalState state;
    paramSyncGlobalRequest request;
    if (paramSyncOwnerServiceMutationLocked() != 0u ||
        pendingParamGlobalRequestValid != 0u ||
        coreDataTryReadParamGlobalState(&state) == 0u ||
        paramSyncGlobalStateReady(&state) == 0u) return 0u;
    paramGlobalRequestSequence++;
    if (paramGlobalRequestSequence == 0u) paramGlobalRequestSequence = 1u;
    request.producerBootGeneration = bootEpoch != 0u ? bootEpoch : 1u;
    request.sequence = paramGlobalRequestSequence;
    request.origin = 0u;
    request.action = action;
    request.slot = slot;
    request.reserved = 0u;
    if (paramSyncGlobalRequestIsValid(&request) == 0u) return 0u;
    coreDataWriteParamGlobalRequest(&request);
    pendingParamGlobalRequest = request;
    pendingParamGlobalCoordinatorBoot = state.coordinatorBootGeneration;
    pendingParamGlobalRequestValid = 1u;
    paramGlobalUi.state = MENU_PARAM_GLOBAL_QUEUED;
    paramGlobalUi.phase = PARAM_SYNC_GLOBAL_PHASE_REQUESTED;
    paramGlobalUi.target = 0xFFu;
    paramGlobalUi.error = PARAM_SYNC_GLOBAL_ERROR_NONE;
    paramGlobalUi.action = action;
    paramGlobalUi.slot = slot;
    if (action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        paramGlobalUi.slotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
    forceRedraw = 1u;
    return 1u;
}

void handleParamSlotKeys(void)
{
    uint8_t ok;
    if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        enterPageList(0u);
        return;
    }
    if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        selectedParamSlot = (selectedParamSlot <= 1u) ?
            MENU_PARAM_SLOT_COUNT : (uint8_t) (selectedParamSlot - 1u);
        scheduleParamSlotInspect();
        return;
    }
    if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        selectedParamSlot = (selectedParamSlot >= MENU_PARAM_SLOT_COUNT) ?
            1u : (uint8_t) (selectedParamSlot + 1u);
        scheduleParamSlotInspect();
        return;
    }
    if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        if (paramSyncOwnerServiceMutationLocked() != 0u ||
            paramGlobalUi.slotUiState != PARAM_SYNC_SLOT_UI_FULL) return;
        ok = requestGlobalParamAction(
            PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME, selectedParamSlot);
        (void) ok;
        return;
    }
    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_LONG_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        if (paramSyncOwnerServiceMutationLocked() != 0u) return;
        ok = requestGlobalParamAction(
            PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY, selectedParamSlot);
        (void) ok;
    }
}

/* 长按/保存操作请求循环尾整屏反馈，让操作员确认按键被成功触发。
 * menuTick 应用请求并设置 feedbackHoldTicks，在 10ms PIT 倒计时数百 ms 后清屏重绘。
 * color: 保存/确认用绿，清空/危险用红。MENU_FEEDBACK_HOLD_TICKS 见 menuInternal.h。 */
static void menuFlashFeedback(uint16_t color)
{
    menuRequestFeedback(color);
}

static void requestLaunchFromHome(void)
{
    if (flightSnapshotAvailable == 0u)
    {
        menuFlashFeedback(RGB565_RED);
        return;
    }
#if INTER_CORE_LINK_GUARD_ENABLE
    if ((flightRx.core1LinkUp == 0u) || (flightRx.core2LinkLost != 0u))
    {
        menuFlashFeedback(RGB565_RED);
        return;
    }
#endif
    seqLaunch++;
    menuPushParams();
}

uint8_t handleFlightStandbyKey(void)
{
    /* 远程路由时五键全部属于目标菜单；K5长按待机只在Core0本地目标生效。
     * 操作员仍可先K1长按切回Core0，再执行待机，避免吞掉远端菜单的保存键。 */
    if ((menuKeyTargetCore != UART_LINK_KVM_TARGET_CORE0) ||
        (flightRx.safetyState != FC_STATE_FLYING))
    {
        return 0u;
    }
    if (menuKeyGetState(MENU_KEY_5) != MENU_KEY_LONG_PRESS)
    {
        return 0u;
    }

    menuKeyClear(MENU_KEY_5);
    menuKeyTargetCore = UART_LINK_KVM_TARGET_CORE0;
    menuKvmRouteEpoch++;
    if (menuKvmRouteEpoch == 0u) menuKvmRouteEpoch = 1u;
    remoteKeyPending = 0u;
    remoteRouteRestartPending = 0u;
    remoteEnterThresholdPending = 0u;
    menuState = MENU_HOME;
    seqStandby++;
    menuPushParams();
    menuFlashFeedback(RGB565_RED);
    return 1u;
}

uint8_t handleFaultReasonAck(void)
{
    menuKeyStateEnum k5State;
    if ((flightRx.cm70Ready != CORE_DATA_READY_MAGIC) ||
        (menuFaultDisplayReason == CORE0_FAULT_REASON_NONE))
    {
        return 0u;
    }
    k5State = menuKeyGetState(MENU_KEY_5);
    if ((k5State == MENU_KEY_SHORT_PRESS) || (k5State == MENU_KEY_LONG_PRESS))
    {
        menuKeyClear(MENU_KEY_5);
        menuKeyTargetCore = UART_LINK_KVM_TARGET_CORE0;
        menuKvmRouteEpoch++;
        if (menuKvmRouteEpoch == 0u) menuKvmRouteEpoch = 1u;
        remoteKeyPending = 0u;
        remoteRouteRestartPending = 0u;
        remoteEnterThresholdPending = 0u;
        menuState = MENU_HOME;
        seqLaunch++;
        menuFaultAckPending = 1u;
        menuFaultPageActive = 0u;
        menuPushParams();
        clearScreenForState();
        /* K5短按在物理释放时形成；ACK成功后再丢弃所有残留键，并要求各键经过
         * 真实释放才可在HOME重新计时，保证本次确认绝不穿透成发车/KVM动作。 */
        discardAllPhysicalKeysUntilRelease();
    }
    /* 未形成K5 SHORT/LONG时不得清扫描状态。短按依赖按下累计后在释放沿生成；
     * 长按达到1s即确认，避免LONG锁存后无法再形成SHORT。 */
    return 1u;
}

void handleHomeKeys(void)
{
    if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        requestLaunchFromHome();
        return;
    }
    if (paramSyncOwnerServiceMutationLocked() != 0u)
    {
        uint8_t key;
        if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
        {
            menuKeyClear(MENU_KEY_1);
            enterPageList(1u);
            return;
        }
        for (key = 0u; key < (uint8_t) MENU_KEY_COUNT; key++)
        {
            if (menuKeyGetState((menuKeyIndexEnum) key) != MENU_KEY_RELEASE)
                menuKeyDiscardUntilRelease((menuKeyIndexEnum) key);
        }
        return;
    }
    /* HOME 长按直达：K1=Core1；K2=Core3阈值；K3=Core4阈值。 */
    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_LONG_PRESS)
    {
        selectKvmTarget(UART_LINK_KVM_TARGET_CORE1, 0u);
        return;
    }
    if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_LONG_PRESS)
    {
        selectKvmTarget(UART_LINK_KVM_TARGET_CORE3, 1u);
        return;
    }
    if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_LONG_PRESS)
    {
        selectKvmTarget(UART_LINK_KVM_TARGET_CORE4, 1u);
        return;
    }
    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        enterPageList(1u);
    }
    else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        imageCalibTrigger();
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        /* K3 进入阈值编辑器 */
        menuKeyClear(MENU_KEY_3);
        menuState = MENU_THRESH_EDIT;
        threshSel = 0u;
        clearScreenForState();
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        menuRequestSaveSettings();
        menuFlashFeedback(RGB565_GREEN); /* 保存确认：循环尾绿屏保持数帧后自动重绘 */
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_LONG_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        menuRequestRestoreDefaults();
        menuFlashFeedback(RGB565_RED); /* 清空恢复：红屏保持数帧后自动重绘 */
    }
}

/* 远端目标一次只允许一个在途事件；ACK 前禁止覆盖。 */
void handleRemoteForward(void)
{
    uint8_t fresh;
    uint8_t ackClosedThisPass = 0u;
    uint8_t restartRequired = remoteRouteRestartPending;

    /* 参数事务锁必须先于重绑、ACK等早退路径撤销旧菜单意图；
     * HOME发车仍在后续专用分支保持正交。 */
    if (paramSyncOwnerServiceMutationLocked() != 0u)
    {
        remoteEnterThresholdPending = 0u;
        clearDeferredRemoteKey();
    }

    if (remoteStatusPeerRestarted() != 0u)
    {
        remoteRouteRestartPending = 1u;
        restartRequired = 1u;
    }

    if ((remoteKeyPending != 0u) &&
        (kvmRx.routeSession == bootEpoch) &&
        (kvmRx.routeEpoch == menuKvmRouteEpoch) &&
        (kvmRx.ackEventSeq == remoteKeySeq) &&
        ((kvmRx.flags & UART_LINK_KVM_FLAG_ACK_TERMINAL) != 0u))
    {
        remoteKeyPending = 0u;
        ackClosedThisPass = 1u;
        menuPushParams();
        if ((kvmRx.ackResult == UART_LINK_KVM_ACK_PEER_RESTART) ||
            (kvmRx.ackResult == UART_LINK_KVM_ACK_NO_LEASE) ||
            (kvmRx.ackResult == UART_LINK_KVM_ACK_WRONG_TARGET) ||
            (kvmRx.ackResult == UART_LINK_KVM_ACK_STALE_ROUTE) ||
            (kvmRx.ackResult == UART_LINK_KVM_ACK_GLOBAL_EVENT_REJECTED) ||
            (kvmRx.ackResult == UART_LINK_KVM_ACK_GAP) ||
            (kvmRx.ackResult == UART_LINK_KVM_ACK_OLD_EVENT) ||
            (kvmRx.ackResult == UART_LINK_KVM_ACK_BAD_PAYLOAD))
        {
            remoteRouteRestartPending = 1u;
            restartRequired = 1u;
        }
    }
    /* HOME 的 K1 长按是操作员退出远程路由的本地逃生动作。 */
    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_LONG_PRESS &&
        remoteStatusHome())
    {
        selectKvmTarget(UART_LINK_KVM_TARGET_CORE0, 0u);
        return;
    }
    if (restartRequired != 0u)
    {
        restartRemoteRoute();
        return;
    }
    fresh = remoteStatusFresh();
    if (fresh == 0u)
    {
        /* 资格失效时不保留尚未发送的第二事件，避免断链后陈旧菜单动作重放。 */
        clearDeferredRemoteKey();
        discardAllPhysicalKeysUntilRelease();
        return;
    }
    if (ackClosedThisPass != 0u)
    {
        /* ACK与实体事件同拍时无法证明事件发生在ACK之后，只截取一个允许
         * 延后的菜单短按；HOME发车与全部长按仍不穿透安全边界。 */
        captureOneSafeRemoteKeyWhilePending();
        return;
    }
    if (remoteKeyPending != 0u)
    {
        captureOneSafeRemoteKeyWhilePending();
        return;
    }
    if (paramSyncOwnerServiceMutationLocked() != 0u)
    {
        remoteEnterThresholdPending = 0u;
        clearDeferredRemoteKey();
        if ((menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS) &&
            remoteStatusLaunchHome())
        {
            menuKeyClear(MENU_KEY_5);
            requestLaunchFromHome();
            return;
        }
        discardAllPhysicalKeysUntilRelease();
        return;
    }
    if (remoteEnterThresholdPending != 0u)
    {
        /* 复用目标菜单既有 K3 短按入口，并沿用 eventSeq/在途锁/终态ACK。 */
        remoteEnterThresholdPending = 0u;
        remoteKeyId = (uint8_t) MENU_KEY_3;
        remoteKeyState = (uint8_t) MENU_KEY_SHORT_PRESS;
        remoteKeySeq++;
        if (remoteKeySeq == 0u) remoteKeySeq = 1u;
        remoteKeyPending = 1u;
        discardAllPhysicalKeysUntilRelease();
        menuPushParams();
        return;
    }
    if ((menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS) &&
        remoteStatusLaunchHome())
    {
        menuKeyClear(MENU_KEY_5);
        requestLaunchFromHome();
        return;
    }
    if (remoteDeferredKeyValid != 0u)
    {
        if ((remoteDeferredKeyId == (uint8_t) MENU_KEY_4) &&
            (remoteStatusLaunchHome() != 0u))
        {
            clearDeferredRemoteKey();
        }
        if ((uint32_t) (menuTickMs - remoteDeferredKeyTickMs) <=
            REMOTE_DEFERRED_KEY_MAX_AGE_MS &&
            (remoteDeferredKeyValid != 0u))
        {
            remoteKeyId = remoteDeferredKeyId;
            remoteKeyState = remoteDeferredKeyState;
            clearDeferredRemoteKey();
            remoteKeySeq++;
            if (remoteKeySeq == 0u) remoteKeySeq = 1u;
            remoteKeyPending = 1u;
            menuPushParams();
            return;
        }
        clearDeferredRemoteKey();
    }

    for (uint8_t k = 0u; k < (uint8_t) MENU_KEY_COUNT; k++)
    {
        menuKeyStateEnum st = menuKeyGetState((menuKeyIndexEnum) k);
        if (st == MENU_KEY_SHORT_PRESS || st == MENU_KEY_LONG_PRESS)
        {
            menuKeyClear((menuKeyIndexEnum) k);
            remoteKeyId = k;
            remoteKeyState = (uint8_t) st;
            remoteKeySeq++;
            if (remoteKeySeq == 0u) remoteKeySeq = 1u;
            remoteKeyPending = 1u;
            menuPushParams();
            break;
        }
    }
}

static void pageListMove(int8_t delta)
{
    if (menuPageCount == 0u)
    {
        pageIdx = 0;
        scrollTop = 0u;
        return;
    }
    pageIdx = (int8_t) (pageIdx + delta);
    if (pageIdx < 0) pageIdx = (int8_t) (menuPageCount - 1u);
    else if (pageIdx >= (int8_t) menuPageCount) pageIdx = 0;

    if ((uint8_t) pageIdx < scrollTop) scrollTop = (uint8_t) pageIdx;
    else if ((uint8_t) pageIdx >= scrollTop + VISIBLE_ROWS)
        scrollTop = (uint8_t) ((uint8_t) pageIdx - VISIBLE_ROWS + 1u);
    forceRedraw = 1u;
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
        menuState = MENU_HOME;
        clearScreenForState();
    }
    else if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        if (paramSyncOwnerServiceMutationLocked() == 0u)
        {
            menuRequestSaveSettings();
            menuState = MENU_HOME;
            menuFlashFeedback(RGB565_GREEN); /* 保持数帧后自动清屏重绘发车页 */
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

    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        if (paramSyncOwnerServiceMutationLocked() == 0u &&
            pg->optionCount > 0u && optIdx >= 0 && optIdx < (int8_t) pg->optionCount
            && pg->opt[optIdx] != 0)
        {
            menuState = MENU_EDIT;
            forceRedraw = 1u;
        }
    }
    else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        optIdx++;
        clampSelAndScroll(pg->optionCount);
        forceRedraw = 1u;
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        optIdx--;
        clampSelAndScroll(pg->optionCount);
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
            menuState = MENU_HOME;
            menuFlashFeedback(RGB565_GREEN); /* 保持数帧后自动清屏重绘发车页 */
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
        menuState = MENU_OPTION_LIST;
        clearScreenForState();
        return;
    }

    if (optIdx < 0 || optIdx >= (int8_t) pg->optionCount || pg->opt[optIdx] == 0)
    {
        menuState = MENU_OPTION_LIST;
        clearScreenForState();
        return;
    }

    /* K1 +大 / K2 +小 / K3 -小 / K4 -大 */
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
        menuState = MENU_OPTION_LIST;
        clearScreenForState();
        return;
    }

    if (hasDelta)
    {
#if GLOBAL_PARAM_PERSIST_ENABLE
        *pg->opt[optIdx] += delta;
        applyAfterEdit(pg->isVision[optIdx]);
        forceRedraw = 1u;
#else
        /* 持久化关闭：参数锁定，改值键已被消费但不改值、不下发。 */
        (void) delta;
#endif
    }
}

/* ============================================================
 * 检测阈值编辑器按键（与编辑页加减逻辑一致）：
 *   K1 +大 / K2 +小 / K3 -小 / K4 -大（作用于当前 threshSel 项 Lo/Hi/Exp）
 *   K5 短按 切项(Lo→Hi→Exp 循环) / K5 长按 保存回发车页
 *   每次调值即 applyVisionLocal() 热重载，下一帧两图即更新。
 *   步进：Lo/Hi 按 DetectMode 选择 BinaryCC 或 Legacy Canny；
 *         Exposure 大=VISION_EXPOSURE_STEP_LONG/小=VISION_EXPOSURE_STEP_SHORT。
 * ============================================================ */
void handleThreshEditKeys(void)
{
    float stepL;
    float stepS;
    float delta = 0.0f;

    if (paramSyncOwnerServiceMutationLocked() != 0u)
    {
        menuState = MENU_HOME;
        clearScreenForState();
        return;
    }

    /* K5 长按：保存回发车页（绿屏反馈）；短按：切项 */
    if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_LONG_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        menuRequestSaveSettings(); /* 循环尾写 flash（含当前 DetectMode 阈值/Exposure 字段） */
        menuState = MENU_HOME;
        menuFlashFeedback(RGB565_GREEN); /* 保持数帧后自动清屏重绘发车页 */
        return;
    }
    if (menuKeyGetState(MENU_KEY_5) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_5);
        threshSel = (uint8_t) ((threshSel + 1u) % 3u);
        forceRedraw = 1u;
        return;
    }

    /* 当前项步进 */
    if (threshSel == 2u)
    {
        stepL = VISION_EXPOSURE_STEP_LONG;
        stepS = VISION_EXPOSURE_STEP_SHORT;
    } /* Exposure */
    else
    {
        if (detectModeF < 0.5f)
        {
            stepL = (float) VISION_BINARYCC_STEP_LONG;
            stepS = (float) VISION_BINARYCC_STEP_SHORT;
        }
        else
        {
            stepL = (float) VISION_CANNY_STEP_LONG;
            stepS = (float) VISION_CANNY_STEP_SHORT;
        }
    } /* Lo/Hi */

    /* 加减：K1 +大 / K2 +小 / K3 -小 / K4 -大（同编辑页方向） */
    if (menuKeyGetState(MENU_KEY_1) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_1);
        delta = stepL;
    }
    else if (menuKeyGetState(MENU_KEY_2) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_2);
        delta = stepS;
    }
    else if (menuKeyGetState(MENU_KEY_3) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_3);
        delta = -stepS;
    }
    else if (menuKeyGetState(MENU_KEY_4) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(MENU_KEY_4);
        delta = -stepL;
    }

    if (delta != 0.0f)
    {
#if GLOBAL_PARAM_PERSIST_ENABLE
        if (threshSel == 0u)
        {
            if (detectModeF < 0.5f) binaryCcLowF += delta;
            else cannyLowF += delta;
        }
        else if (threshSel == 1u)
        {
            if (detectModeF < 0.5f) binaryCcHighF += delta;
            else cannyHighF += delta;
        }
        else exposureF += delta;
        applyVisionLocal(); /* 钳位 + 热重载，下一帧两图即更新 */
        forceRedraw = 1u;
#else
        /* 持久化关闭：阈值页仍显示默认值，K1-K4 已被消费但改值无效。 */
        (void) delta;
#endif
    }
}
