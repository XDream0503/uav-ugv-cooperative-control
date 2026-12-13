#include "menu.h"
#include "menuInternal.h"
#include "paramSyncOwnerService.h"

#include <string.h>
#include <math.h>
#include <stdio.h>

#include "menuKey.h"
#include "zf_device_ips114.h"
#include "zf_device_mt9v03x.h"
#include "zf_driver_flash.h"
#include "zf_common_font.h"

#include "configVision.h"
#include "image.h"
#include "coreDataTransfer.h"
#include "flightParams.h"

/*
 * core0 cm_7_1 菜单 + 屏幕显示（core1Loop 仅调度）。本模块拆分为：
 *   menu.c        共享状态唯一定义 + 公共 API(menuInit/PitTick/Tick) + 状态机分发 + arming 门控
 *   menuModel.c   参数默认值/本地热重载/下发 cm_7_0 + 页表构建
 *   menuPersistence.c flash blob/CRC/版本迁移 + 读写/擦除
 *   menuRender.c  IPS114 绘制原语 + 各状态渲染
 *   menuInput.c   按键 handler + 反馈/清屏/滚动维护
 * 共享宏/类型在 menuInternal.h，跨文件状态与函数原型亦在该头集中声明。
 *
 *   参数三类：
 *     1) 视觉/相机参数（菜单本地应用，不下发 cm_7_0）：menuVisionTuning + DetectMode/BinaryCC/Canny + 曝光
 *     2) 飞控参数（编辑后经共享内存推给 cm_7_0 热重载）：menuFlightWork
 *     3) 指令：发车(cmdLaunch) / 回待机(cmdStandby) / 清空恢复默认(cmdClear)
 *
 *   屏幕：IPS114 240×135（横向），8×16 字体（30 列 × 8 行），飞行中持续刷新。
 *   开机：先显示约 5s ESC arming 进度，再显示 cm_7_0 ToF 初始化状态；
 *     两阶段均忽略按键，完成后才进入发车页（可交互）。
 */

/* 刷新：10ms tick → 100ms 刷新 */
#define LCD_REFRESH_DIV (10u)
#define FLIGHT_READ_FAIL_CLOSED_MS (600u)
#define KVM_READ_FAIL_CLOSED_MS (600u)
#define MENU_STORAGE_NONE    (0u)
#define MENU_STORAGE_SAVE    (1u)
#define MENU_STORAGE_RESTORE (2u)


/* ============================================================
 * 共享状态唯一定义点（跨文件量在 menuInternal.h extern 声明）
 * ============================================================ */
menuContextStruct menuContext;

static void discardAllMenuKeys(void)
{
    uint8_t keyIndex;
    for (keyIndex = 0u; keyIndex < (uint8_t) MENU_KEY_COUNT; keyIndex++)
    {
        menuKeyDiscardUntilRelease((menuKeyIndexEnum) keyIndex);
    }
}

static uint8_t faultReasonValid(uint8_t reason)
{
    if ((reason & CORE0_FAULT_REASON_VISION_FLAG) != 0u)
    {
        uint8_t source = CORE0_FAULT_REASON_VISION_SOURCE(reason);
        uint8_t faultClass = CORE0_FAULT_REASON_VISION_CLASS(reason);
        return (uint8_t) ((source >= 1u) && (source <= 4u) &&
            (faultClass >= 1u) && (faultClass <= 7u));
    }
    return (uint8_t) ((reason >= CORE0_FAULT_REASON_PROTECT_ATTITUDE) &&
        (reason <= CORE0_FAULT_REASON_LAND_C2_ATTITUDE));
}

/* ============================================================
 * 开机启动门控（ESC arming后进入ToF初始化，两个阶段均禁止按键）
 * ============================================================ */
static void updateArmingGate(void)
{
    /* cm_7_0 依次回报 ARMING 与 TOF_INIT；两个阶段均未完成启动。
     * 完成判据：cm_7_0 最终置 cm70Ready=MAGIC —— 说明启动
     *   已结束（无论 cm_7_1 是否亲眼见过 ARMING 窗口）。这样可覆盖 cm_7_1 启动慢、
     *   单独复位、错过 100% 帧等情形，避免永久卡在进度条。
     * cm_7_0 未最终就绪时保持当前启动页。 */
    if (!bootArmingDone)
    {
        if (flightRx.cm70Ready != CORE_DATA_READY_MAGIC)
        {
            return;
        }
        /* cm_7_0 就绪且已离开启动阶段 */
        bootArmingDone = 1u;
        clearScreenForState(); /* arming 结束清屏进发车页 */
    }

}

/* ============================================================
 * 对外接口
 * ============================================================ */
void menuInit(void)
{
    menuState = MENU_HOME;
    pageIdx = 0;
    optIdx = 0;
    scrollTop = 0u;
    forceRedraw = 1u;
    bootArmingDone = 0u;
    bootRenderState = 0xFFu;
    armBarLast = 0xFFu;
    feedbackHoldTicks = 0u;
    feedbackWasActive = 0u;
    menuInitFailedMask = 0u;
    menuInitUnverifiedMask = 0u;
    menuInitSummaryTicks = 0u;
    menuInitSummaryLastSecond = 0xFFFFu;
    menuInitSummaryPresented = 0u;
    menuInputServiced = 0u;
    menuPendingScreenClear = 0u;
    menuPendingFeedback = 0u;
    menuPendingFeedbackColor = RGB565_BLACK;
    menuPendingStorageAction = MENU_STORAGE_NONE;
    menuParamGlobalReset();
    menuFaultPageActive = 0u;
    menuFaultAckPending = 0u;
    menuFaultDisplayReason = CORE0_FAULT_REASON_NONE;
    menuFaultRenderedReason = CORE0_FAULT_REASON_NONE;
    menuFaultRenderedSafetyState = 0xFFu;
    remoteDeferredKeyValid = 0u;
    remoteDeferredKeyId = 0u;
    remoteDeferredKeyState = 0u;
    remoteDeferredKeyTickMs = 0u;
    memset(&flightRx, 0, sizeof(flightRx));
    flightLastGeneration = 0u;
    flightLastAdvanceMs = 0u;
    flightGenerationPrimed = 0u;
    flightSnapshotAvailable = 0u;
    mutationLockLast = 0u;
    menuTickMs = 0u;
    kvmReadFailureStartMs = 0u;
    kvmReadFailureActive = 0u;
    /* 取本启动唯一 epoch：读共享参数区上一帧 cm71BootEpoch + 1。共享区(0x28001200)
     * 不在 cm_7_1 SRAM 的 startup ECC 清零范围内，跨 cm_7_1 复位保留，故 epoch 单调递增，
     * 每次 cm_7_1 复位后必与上次不同。最高位置 1 保证非 0（cm_7_0 lastBootEpoch 初值 0，
     * 0 epoch 会漏判首次复位）。首帧(共享区未握手)用固定非 0 种子。 */
    {
        paramToFlightStruct priorFrame;
        if (coreDataReadParamToFlight(&priorFrame) != 0u)
        {
            bootEpoch = (priorFrame.cm71BootEpoch + 1u) | 0x80000000u;
        }
        else
        {
            bootEpoch = 0x80000001u;
        }
    }
    seqParam = 0u;
    seqLaunch = 0u;
    seqStandby = 0u;
    seqClear = 0u;
    menuKvmRouteEpoch = (bootEpoch ^ 0x4B564D31u) | 1u;
    remoteKeySeq = 0u;
    remoteKeyPending = 0u;
    remoteRouteRestartPending = 0u;
    remoteEnterThresholdPending = 0u;
    menuKeyTargetCore = UART_LINK_KVM_TARGET_CORE0;

    menuLoadDefaults();
    menuBuildPages();

    /* IPS114 8×16 横屏 180，黑底绿字 */
    ips114_set_dir(IPS114_PORTAIT_180);
    ips114_set_font(IPS114_8X16_FONT);
    ips114_init();
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    ips114_clear();
    menuRenderResetListSnapshot();

    menuKeyInit(10u);

    /* flash 载入：magic/version/CRC 校验，失败回退默认 → 本地应用 → 推 cm_7_0 */
    flash_init();
    menuFlashLoad();
    applyVisionLocal();
    menuPushParams();
}

void menuPitTick(void)
{
    menuTickMs += 10u;
    menuKeyScan();

    if (menuInitSummaryTicks > 0u) menuInitSummaryTicks--;


    /* 填充反馈倒计时（10ms 确定时长，不受前台帧率影响） */
    if (feedbackHoldTicks > 0u) feedbackHoldTicks--;

    lcdRefreshCount++;
    if (lcdRefreshCount >= LCD_REFRESH_DIV)
    {
        lcdRefreshCount = 0u;
        lcdRefreshFlag = 1u;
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
        menuPendingStorageAction = MENU_STORAGE_NONE;
        (void) imageTakeCalibrationSaveRequest();
        return;
    }
    if (imageTakeCalibrationSaveRequest())
    {
        menuFlashSave();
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
    flightToVisionStruct nextFlight;
    uint32_t nextFlightGeneration;
    kvmStatusToMenuStruct nextKvm;
    uint32_t nowMs = menuTickMs;

    if (menuInputServiced != 0u) return;
    menuInputServiced = 1u;

    /* 读 cm_7_0 状态 → arming 门控。读写碰撞只保留last-good；
     * 已确认generation连续600ms未前进才按真实静默fail-closed。 */
    if (coreDataTryReadFlightToVision(&nextFlight,
            &nextFlightGeneration) != 0u)
    {
        if ((flightGenerationPrimed == 0u) ||
            (nextFlightGeneration != flightLastGeneration))
        {
            flightRx = nextFlight;
            flightLastGeneration = nextFlightGeneration;
            flightLastAdvanceMs = nowMs;
            flightGenerationPrimed = 1u;
            flightSnapshotAvailable = 1u;
        }
    }
    if ((flightGenerationPrimed == 0u) ||
        ((uint32_t) (nowMs - flightLastAdvanceMs) >=
            FLIGHT_READ_FAIL_CLOSED_MS))
    {
        flightSnapshotAvailable = 0u;
    }
    if (coreDataTryReadKvmStatusToMenu(&nextKvm) != 0u)
    {
        kvmRx = nextKvm;
        kvmReadFailureActive = 0u;
    }
    else if (kvmReadFailureActive == 0u)
    {
        kvmReadFailureActive = 1u;
        kvmReadFailureStartMs = nowMs;
    }
    else if ((uint32_t) (nowMs - kvmReadFailureStartMs) >= KVM_READ_FAIL_CLOSED_MS)
    {
        memset(&kvmRx, 0, sizeof(kvmRx));
    }
    updateArmingGate();
    if ((menuFaultAckPending == 0u) &&
        (menuFaultDisplayReason == CORE0_FAULT_REASON_NONE) &&
        (faultReasonValid(flightRx.latchedFaultReason) != 0u))
    {
        menuFaultDisplayReason = flightRx.latchedFaultReason;
    }

    /* 等 cm_7_0 完成初始化发布后再一次性汇总，避免本地相机结果先到而漏掉
     * IMU/ToF/光流等较晚到达的失败事实。 */
    if ((menuInitSummaryPresented == 0u) &&
        (flightRx.cm70Ready == CORE_DATA_READY_MAGIC) &&
        ((menuInitFailedMask | menuInitUnverifiedMask | flightRx.initFailedMask |
          flightRx.initUnverifiedMask) != 0u))
    {
        menuInitSummaryPresented = 1u;
        menuInitSummaryTicks = 300u;
        menuInitSummaryLastSecond = 0xFFFFu;
        forceRedraw = 1u;
    }

    if (menuInitSummaryTicks > 0u)
    {
        discardAllMenuKeys();
        return;
    }
    if (menuInitSummaryLastSecond != 0xFFFFu)
    {
        menuInitSummaryLastSecond = 0xFFFFu;
        clearScreenForState();
    }

    if (!bootArmingDone)
    {
        discardAllMenuKeys();
        return;
    }

    if ((flightRx.cm70Ready == CORE_DATA_READY_MAGIC) &&
        (menuFaultDisplayReason != CORE0_FAULT_REASON_NONE) &&
        (menuFaultAckPending == 0u))
    {
        menuState = MENU_HOME;
        if (menuFaultAckPending == 0u)
        {
            (void) handleFaultReasonAck();
        }
        else
        {
            discardAllMenuKeys();
        }
        return;
    }
    if (menuFaultAckPending != 0u)
    {
        if (flightRx.latchedFaultReason == CORE0_FAULT_REASON_NONE)
        {
            menuFaultAckPending = 0u;
            menuFaultDisplayReason = CORE0_FAULT_REASON_NONE;
            menuFaultRenderedReason = CORE0_FAULT_REASON_NONE;
            menuFaultRenderedSafetyState = 0xFFu;
        }
        else discardAllMenuKeys();
        return;
    }

    /* === 填充反馈保持期：屏幕维持填充色，吞掉按键；倒计时(10ms PIT 递减)结束后清屏重绘 === */
    if (feedbackHoldTicks > 0u)
    {
        feedbackWasActive = 1u;
        /* 吞掉保持期内的按键，避免反馈结束后误触发陈旧事件 */
        discardAllMenuKeys();
        return;
    }
    if (feedbackWasActive)
    {
        feedbackWasActive = 0u;
        clearScreenForState(); /* 保持期刚结束：清屏 + forceRedraw，下方按当前 menuState 重绘 */
    }

    /* === 按键 === */
    if (handleFlightStandbyKey())
    {
        return;
    }

    /* 远程操控模式: 按键转发给 core1, 不进本地菜单状态机。core0 屏保持发车页(红边框)。
     * 强制回发车页, 使切换瞬间本地不停留在子菜单。 */
    if (menuKeyTargetCore)
    {
        if (menuState != MENU_HOME)
        {
            menuState = MENU_HOME;
            clearScreenForState();
        }
        handleRemoteForward();
    }
    else
    {
        switch (menuState)
        {
            case MENU_HOME: handleHomeKeys(); break;
            case MENU_PAGE_LIST: handlePageListKeys(); break;
            case MENU_OPTION_LIST: handleOptionListKeys(); break;
            case MENU_EDIT: handleEditKeys(); break;
            case MENU_THRESH_EDIT: handleThreshEditKeys(); break;
            case MENU_PARAM_SLOTS: handleParamSlotKeys(); break;
            default: break;
        }
    }

}

void menuTick(void)
{
    uint8_t mutationLocked;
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
        menuPendingStorageAction = MENU_STORAGE_NONE;
        (void) imageTakeCalibrationSaveRequest();
        mutationLockLast = mutationLocked;
    }
    if (menuInputServiced == 0u) menuServiceInput();
    menuInputServiced = 0u;
    applyPendingTailEffects();

    if (menuInitSummaryTicks > 0u)
    {
        uint16_t second = (uint16_t) ((menuInitSummaryTicks + 99u) / 100u);
        if ((second != menuInitSummaryLastSecond) || forceRedraw)
        {
            forceRedraw = 0u;
            renderInitFaultSummary((uint8_t) (menuInitFailedMask | flightRx.initFailedMask),
                (uint8_t) (menuInitUnverifiedMask | flightRx.initUnverifiedMask),
                (uint8_t) second);
            menuInitSummaryLastSecond = second;
        }
        return;
    }
    if (!bootArmingDone)
    {
        uint8_t bootState = (flightRx.startupStateValid != 0u) ?
            flightRx.safetyState : FLIGHT_SAFETY_ARMING;

        if (bootState == FLIGHT_SAFETY_TOF_INIT)
        {
            if ((bootRenderState != FLIGHT_SAFETY_TOF_INIT) || forceRedraw)
            {
                forceRedraw = 0u;
                renderTofInit();
                bootRenderState = FLIGHT_SAFETY_TOF_INIT;
            }
        }
        else
        {
            uint8_t prog = flightRx.armProgress;
            if (bootRenderState != FC_STATE_ARMING)
            {
                ips114_clear();
                menuRenderResetListSnapshot();
                armBarLast = 0xFFu;
                bootRenderState = FC_STATE_ARMING;
            }
            if ((prog != armBarLast) || forceRedraw)
            {
                forceRedraw = 0u;
                renderArming(prog);
                armBarLast = prog;
            }
        }
        return;
    }
    if ((flightRx.cm70Ready == CORE_DATA_READY_MAGIC) &&
        (menuFaultDisplayReason != CORE0_FAULT_REASON_NONE) &&
        (menuFaultAckPending == 0u))
    {
        uint8_t fullRedraw = (menuFaultPageActive == 0u) ? 1u : 0u;
        uint8_t reasonChanged = (menuFaultRenderedReason !=
            menuFaultDisplayReason) ? 1u : 0u;
        uint8_t stateChanged = (menuFaultRenderedSafetyState !=
            flightRx.safetyState) ? 1u : 0u;
        lcdRefreshFlag = 0u;
        if ((fullRedraw != 0u) || (reasonChanged != 0u) ||
            (stateChanged != 0u))
        {
            forceRedraw = 0u;
            menuFaultPageActive = 1u;
            renderFaultReasonPage(menuFaultDisplayReason,
                flightRx.safetyState, fullRedraw,
                reasonChanged, stateChanged);
            menuFaultRenderedReason = menuFaultDisplayReason;
            menuFaultRenderedSafetyState = flightRx.safetyState;
        }
        return;
    }
    if (menuFaultPageActive != 0u)
    {
        menuFaultPageActive = 0u;
        menuFaultRenderedReason = CORE0_FAULT_REASON_NONE;
        menuFaultRenderedSafetyState = 0xFFu;
        clearScreenForState();
        return;
    }
    if ((feedbackHoldTicks > 0u) || (menuPendingFeedback != 0u)) return;

    /* === 渲染（仅在刷新节拍或强制重绘时，限 SPI 流量） === */
    if (!lcdRefreshFlag && !forceRedraw) return;
    lcdRefreshFlag = 0u;
    forceRedraw = 0u;

    switch (menuState)
    {
        case MENU_HOME: renderHome(); break;
        case MENU_PAGE_LIST: renderPageList(); break;
        case MENU_OPTION_LIST: renderOptionList(0u); break;
        case MENU_EDIT: renderOptionList(1u); break;
        case MENU_THRESH_EDIT: renderThreshEdit(); break;
        case MENU_PARAM_SLOTS: renderParamSlots(); break;
        default: break;
    }
}

void menuSetInitHealth(uint8_t failedMaskValue, uint8_t unverifiedMaskValue)
{
    menuInitFailedMask = failedMaskValue;
    menuInitUnverifiedMask = unverifiedMaskValue;
}

void menuGetVisionTuning(visionTuningStruct* out)
{
    if (out == NULL) return;
    *out = menuVisionTuning;
}
