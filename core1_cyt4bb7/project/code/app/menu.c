#include "menu.h"
#include "menuInternal.h"
#include "../comm/paramSyncOwnerService.h"
#include "../comm/paramSyncGlobal.h"

#include "menuKeyRemote.h"
#include "core1KvmRouter.h"
#include "../vision/visionParams.h"
#include "zf_device_ips114.h"
#include "zf_common_font.h"

#include <stdio.h>

/*
 * core1 cm_7_1 菜单调度核心: 共享状态唯一定义 + 公共 API + 状态机分发 + 链路握手门控。
 * 移植自 core0 menu.c, 去掉 arming/飞控, 改为"等 core0 链路在线"门控(MENU_WAIT_LINK)。
 */

#define LCD_REFRESH_DIV (2u) /* 10ms tick → 20ms遥测；按键dirty仍同拍刷新 */
#define HOME_VISUAL_REFRESH_DIV (4u) /* 10ms tick → 40ms整幅灰图+标注，独立于按键dirty */
#define MENU_INITIAL_LINK_WAIT_TICKS (200u) /* 10ms × 200 = 2s */
#define MENU_STORAGE_NONE    (0u)
#define MENU_STORAGE_SAVE    (1u)
#define MENU_STORAGE_RESTORE (2u)

static volatile uint16_t initialLinkWaitTicks;

/* ============================================================
 * 共享状态唯一定义点
 * ============================================================ */
/* BinaryCC 阈值 + 相机曝光（menuModel applyVisionLocal 钳位后写回 visionParams，热重载）。 */
menuContextStruct menuContext;

static void discardAllMenuKeys(void)
{
    uint8_t keyIndex;
    for (keyIndex = 0u; keyIndex < (uint8_t) MENU_KEY_COUNT; keyIndex++)
    {
        menuKeyClear((menuKeyIndexEnum) keyIndex);
    }
}

static uint8_t isValidKvmTarget(uint8_t target)
{
    return (uint8_t) ((target == CORE1_KVM_TARGET_CORE0) ||
        (target == CORE1_KVM_TARGET_CORE1) ||
        (target == CORE1_KVM_TARGET_CORE3) ||
        (target == CORE1_KVM_TARGET_CORE4));
}

void menuObserveKvmDesiredTarget(uint8_t snapshotValid, uint8_t desiredTarget)
{
    if (snapshotValid == 0u) return;
    if (isValidKvmTarget(desiredTarget) == 0u) return;

    if ((kvmDesiredTargetPrimed != 0u) &&
        (lastValidKvmDesiredTarget == CORE1_KVM_TARGET_CORE1) &&
        (desiredTarget != CORE1_KVM_TARGET_CORE1))
    {
        menuCurrentState = MENU_HOME;
        pageIdx = 0;
        optIdx = 0;
        scrollTop = 0u;
        threshSel = THRESH_SEL_CANNY_LOW;
        feedbackHoldTicks = 0u;
        feedbackWasActive = 0u;
        menuPendingFeedback = 0u;
        discardAllMenuKeys();
        clearScreenForState();
    }
    lastValidKvmDesiredTarget = desiredTarget;
    kvmDesiredTargetPrimed = 1u;
}

uint16_t menuBorderColor(void)
{
    core1KvmRouterSnapshot kvm;
    core1KvmRouterGetSnapshot(&kvm);
    if ((kvm.valid == 0u) || (kvm.inputOwner == CORE1_KVM_TARGET_NONE))
        return RGB565_YELLOW;
    return (kvm.inputOwner == CORE1_KVM_TARGET_CORE1) ? RGB565_GREEN : RGB565_RED;
}

void menuInit(void)
{
    menuCurrentState = MENU_WAIT_LINK;
    pageIdx = 0;
    optIdx = 0;
    scrollTop = 0u;
    forceRedraw = 1u;
    threshSel = THRESH_SEL_CANNY_LOW;
    controlOwned = 0u;
    feedbackHoldTicks = 0u;
    feedbackWasActive = 0u;
    lcdRefreshFlag = 0u;
    homeVisualRefreshFlag = 0u;
    lcdRefreshCount = 0u;
    homeVisualRefreshCount = 0u;
    waitLinkRendered = 0u;
    kvmTickSeq = 0u;
    initialLinkWaitTicks = 0u;
    initFailedMask = 0u;
    initUnverifiedMask = 0u;
    initSummaryTicks = 0u;
    initSummaryLastSecond = 0xFFFFu;
    menuInputServiced = 0u;
    menuPendingScreenClear = 0u;
    menuPendingFeedback = 0u;
    menuPendingFeedbackColor = RGB565_BLACK;
    menuPendingStorageAction = MENU_STORAGE_NONE;
    mutationLockLast = paramSyncOwnerServiceMutationLocked();
    menuParamGlobalReset();
    kvmDesiredTargetPrimed = 0u;
    lastValidKvmDesiredTarget = CORE1_KVM_TARGET_NONE;

    menuSyncFromParams(); /* 工作副本 ← 当前 visionParams(已由 visionParamsLoad 从 flash 载入) */
    menuContext.paramsRevision = visionParamsGetRevision();
    menuBuildPages();

    /* IPS114 8×16 横屏 180, 黑底绿字 */
    ips114_set_dir(IPS114_PORTAIT_180);
    ips114_set_font(IPS114_8X16_FONT);
    ips114_init();
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    ips114_clear();
    menuRenderResetListSnapshot();

    menuKeyInit(10u);
}

void menuPitTick(void)
{
    menuKeyScan();

    if (initSummaryTicks > 0u) initSummaryTicks--;

    if (initialLinkWaitTicks < MENU_INITIAL_LINK_WAIT_TICKS)
        initialLinkWaitTicks++;

    if (feedbackHoldTicks > 0u) feedbackHoldTicks--;

    lcdRefreshCount++;
    if (lcdRefreshCount >= LCD_REFRESH_DIV)
    {
        lcdRefreshCount = 0u;
        lcdRefreshFlag = 1u;
    }

    homeVisualRefreshCount++;
    if (homeVisualRefreshCount >= HOME_VISUAL_REFRESH_DIV)
    {
        homeVisualRefreshCount = 0u;
        homeVisualRefreshFlag = 1u;
    }
}

void menuRequestScreenClear(void)
{
    menuPendingScreenClear = 1u;
    forceRedraw = 1u;
}

void menuRequestFeedback(uint16_t color)
{
    menuPendingFeedbackColor = color;
    menuPendingFeedbackAction = PARAM_SYNC_GLOBAL_ACTION_NONE;
    menuPendingFeedbackSlot = 0u;
    menuPendingFeedback = 1u;
}

void menuRequestParamFeedback(uint16_t color, uint8_t action, uint8_t slot)
{
    menuPendingFeedbackColor = color;
    menuPendingFeedbackAction = action;
    menuPendingFeedbackSlot = slot;
    menuPendingFeedback = 1u;
}

void menuRequestSaveSettings(void)
{
    if (paramSyncOwnerServiceMutationLocked() != 0u) return;
    menuPendingStorageAction = MENU_STORAGE_SAVE;
}

void menuRequestRestoreDefaults(void)
{
    if (paramSyncOwnerServiceMutationLocked() != 0u) return;
    menuPendingStorageAction = MENU_STORAGE_RESTORE;
}

static void applyPendingTailEffects(void)
{
    if (paramSyncOwnerServiceMutationLocked() != 0u)
    {
        if (menuPendingStorageAction != MENU_STORAGE_NONE &&
            menuPendingFeedbackAction == PARAM_SYNC_GLOBAL_ACTION_NONE)
            menuPendingFeedback = 0u;
        menuPendingStorageAction = MENU_STORAGE_NONE;
        return;
    }
    if (menuPendingStorageAction == MENU_STORAGE_SAVE)
    {
        menuPendingStorageAction = MENU_STORAGE_NONE;
        menuSaveSettings();
    }
    else if (menuPendingStorageAction == MENU_STORAGE_RESTORE)
    {
        menuPendingStorageAction = MENU_STORAGE_NONE;
        menuRestoreDefaults();
    }

    if (menuPendingFeedback != 0u)
    {
        menuPendingFeedback = 0u;
        menuPendingScreenClear = 0u;
        ips114_full(menuPendingFeedbackColor);
        if (menuPendingFeedbackAction == PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY ||
            menuPendingFeedbackAction == PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME)
        {
            char slotText[16];
            ips114_set_color((menuPendingFeedbackColor == RGB565_GREEN) ?
                RGB565_BLACK : RGB565_WHITE, menuPendingFeedbackColor);
            ips114_show_string(80u, 42u,
                (menuPendingFeedbackAction ==
                    PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY) ?
                    "SAVE OK" : "LOAD OK");
            (void) snprintf(slotText, sizeof(slotText), "SLOT %u",
                (unsigned) menuPendingFeedbackSlot);
            ips114_show_string(88u, 66u, slotText);
            ips114_set_color(RGB565_GREEN, RGB565_BLACK);
        }
        menuPendingFeedbackAction = PARAM_SYNC_GLOBAL_ACTION_NONE;
        menuPendingFeedbackSlot = 0u;
        menuRenderResetListSnapshot();
        feedbackHoldTicks = MENU_FEEDBACK_HOLD_TICKS;
        return;
    }
    if (menuPendingScreenClear != 0u)
    {
        menuPendingScreenClear = 0u;
        ips114_set_color(RGB565_GREEN, RGB565_BLACK);
        ips114_clear();
        menuRenderResetListSnapshot();
        forceRedraw = 1u;
    }
}

void menuServiceInput(void)
{
    core1KvmRouterSnapshot kvm;
    uint8_t linkUp;

    if (menuInputServiced != 0u) return;
    menuInputServiced = 1u;
    kvmTickSeq++;
    /* 链路在线 = 可显示菜单(门控); 操控权(controlActive) = core0 远程模式正操控 core1
     * (决定边框 绿/红)。core0 本地模式时 linkUp=1 但 controlActive=0: 菜单可见但边框红。 */
    linkUp = menuKeyRemoteLinkUp();
    controlOwned = menuKeyRemoteControlActive();
    core1KvmRouterGetSnapshot(&kvm);
    menuObserveKvmDesiredTarget(kvm.valid, kvm.desiredTarget);

    if (initSummaryTicks > 0u)
    {
        discardAllMenuKeys();
        return;
    }
    if (initSummaryLastSecond != 0xFFFFu)
    {
        initSummaryLastSecond = 0xFFFFu;
        clearScreenForState();
    }

    /* === 上电链路握手门控: 等 core0 链路在线才进 HOME === */
    if (menuCurrentState == MENU_WAIT_LINK)
    {
        if (linkUp || (initialLinkWaitTicks >= MENU_INITIAL_LINK_WAIT_TICKS))
        {
            menuCurrentState = MENU_HOME;
            waitLinkRendered = 0u;
            clearScreenForState();
        }
        else
        {
            discardAllMenuKeys();
            return;
        }
    }

    /* 初始窗口结束后保持HOME连续观测；断链/重连由标题、链路槽和安全owner表达，
     * 禁止切整页WAIT造成图像消失和两次清屏黑闪。 */

    /* === 填充反馈保持期: 吞按键, 倒计时结束清屏重绘 === */
    if (feedbackHoldTicks > 0u)
    {
        feedbackWasActive = 1u;
        discardAllMenuKeys();
        return;
    }
    if (feedbackWasActive)
    {
        feedbackWasActive = 0u;
        clearScreenForState();
    }

    /* === 按键 === */
    switch (menuCurrentState)
    {
        case MENU_HOME: handleHomeKeys(); break;
        case MENU_PAGE_LIST: handlePageListKeys(); break;
        case MENU_OPTION_LIST: handleOptionListKeys(); break;
        case MENU_EDIT: handleEditKeys(); break;
        case MENU_THRESH_EDIT: handleThreshEditKeys(); break;
        default: break;
    }

}

void menuTick(void)
{
    uint8_t redrawRequested;
    uint8_t visualDue;
    uint8_t mutationLocked;
    uint32_t paramsRevision;

    menuParamGlobalPoll();
    if (menuPendingFeedback != 0u)
    {
        discardAllMenuKeys();
        menuInputServiced = 1u;
    }
    mutationLocked = paramSyncOwnerServiceMutationLocked();
    if (mutationLocked != mutationLockLast)
    {
        discardAllMenuKeys();
        if (menuPendingStorageAction != MENU_STORAGE_NONE &&
            menuPendingFeedbackAction == PARAM_SYNC_GLOBAL_ACTION_NONE)
            menuPendingFeedback = 0u;
        menuPendingStorageAction = MENU_STORAGE_NONE;
        mutationLockLast = mutationLocked;
    }
    if (mutationLocked == 0u)
    {
        paramsRevision = visionParamsGetRevision();
        if (paramsRevision != menuContext.paramsRevision)
        {
            menuSyncFromParams();
            menuContext.paramsRevision = paramsRevision;
            forceRedraw = 1u;
        }
    }
    if (menuInputServiced == 0u) menuServiceInput();
    menuInputServiced = 0u;
    applyPendingTailEffects();

    if (initSummaryTicks > 0u)
    {
        uint16_t second = (uint16_t) ((initSummaryTicks + 99u) / 100u);
        if ((second != initSummaryLastSecond) || forceRedraw)
        {
            forceRedraw = 0u;
            renderInitFaultSummary(initFailedMask, initUnverifiedMask, (uint8_t) second);
            initSummaryLastSecond = second;
        }
        return;
    }
    if (menuCurrentState == MENU_WAIT_LINK)
    {
        if (forceRedraw || !waitLinkRendered)
        {
            forceRedraw = 0u;
            renderWaitLink();
            waitLinkRendered = 1u;
        }
        return;
    }
    if ((feedbackHoldTicks > 0u) || (menuPendingFeedback != 0u)) return;

    /* === 渲染(仅刷新节拍或强制重绘) === */
    if (!lcdRefreshFlag && !forceRedraw) return;
    lcdRefreshFlag = 0u;
    redrawRequested = forceRedraw;
    forceRedraw = 0u;
    visualDue = (uint8_t) ((menuCurrentState == MENU_HOME) && redrawRequested);
    if (((menuCurrentState == MENU_HOME) ||
         (menuCurrentState == MENU_THRESH_EDIT)) &&
        (homeVisualRefreshFlag != 0u))
    {
        homeVisualRefreshFlag = 0u;
        visualDue = 1u;
    }

    switch (menuCurrentState)
    {
        case MENU_HOME: renderHome(visualDue); break;
        case MENU_PAGE_LIST: renderPageList(); break;
        case MENU_OPTION_LIST: renderOptionList(0u); break;
        case MENU_EDIT: renderOptionList(1u); break;
        case MENU_THRESH_EDIT: renderThreshEdit(visualDue); break;
        default: break;
    }
}

void menuRenderInputFeedback(void)
{
    if ((forceRedraw == 0u) ||
        (menuPendingScreenClear != 0u) ||
        (menuPendingFeedback != 0u) ||
        (menuPendingStorageAction != MENU_STORAGE_NONE) ||
        (feedbackHoldTicks != 0u) ||
        (initSummaryTicks != 0u) ||
        (menuCurrentState == MENU_WAIT_LINK) ||
        (menuCurrentState == MENU_HOME))
    {
        return;
    }

    /* 只绘制当前surface的dirty槽；页面切换清屏、反馈和Flash仍由尾段owner处理。 */
    forceRedraw = 0u;
    switch (menuCurrentState)
    {
        case MENU_PAGE_LIST: renderPageList(); break;
        case MENU_OPTION_LIST: renderOptionList(0u); break;
        case MENU_EDIT: renderOptionList(1u); break;
        case MENU_THRESH_EDIT: renderThreshEdit(0u); break;
        default: break;
    }
}

void menuSetInitHealth(uint8_t failedMaskValue, uint8_t unverifiedMaskValue)
{
    initFailedMask = failedMaskValue;
    initUnverifiedMask = unverifiedMaskValue;
    if ((failedMaskValue | unverifiedMaskValue) != 0u)
    {
        initSummaryTicks = 300u;
        initSummaryLastSecond = 0xFFFFu;
        forceRedraw = 1u;
    }
}

void menuGetStatus(menuStatusSnapshotStruct *out)
{
    uint8_t holdTicks;
    if (out == 0) return;
    holdTicks = feedbackHoldTicks;
    out->tickSeq = kvmTickSeq;
    out->state = (uint8_t) menuCurrentState;
    out->homeReady = (uint8_t) ((menuCurrentState == MENU_HOME) && (holdTicks == 0u));
    out->inputReady = (uint8_t) ((menuCurrentState != MENU_WAIT_LINK) && (holdTicks == 0u));
    out->valid = 1u;
}
