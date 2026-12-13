#include "chassisMenu.h"
#include "chassisMenuInternal.h"

#include "chassisLink.h"  /* chassisLinkIsAlive：WAIT_RS485 门控(A8) */
#include "core0Loop.h"    /* runtime snapshot：模式4结束等待(A8) */
#include "configCore2Build.h"
#include "motorControl.h" /* 失控锁定查询/人工解锁（HOME K5 长按）*/
#include "paramSyncOwnerService.h"
#include "menuKey.h"
#include "lightStrip.h"  /* 待发车页亮度快调 lightStripSetBrightness + 步长/钳位宏 */
#include "commonDef.h"   /* range 钳位 */
#include "zf_device_ips114.h"
#include "zf_common_font.h"

#include <stdio.h>

/* ============================================================
 * 共享状态唯一定义点（chassisMenuInternal.h 中 extern）
 * ============================================================ */
chassisMenuContextStruct chassisMenuContext = {.state = CHASSIS_MENU_HOME};
static uint8_t paramLockWasActive;
static void localFlashFeedback(uint8_t action, uint8_t success);

/* ============================================================
 * 生命周期
 * ============================================================ */
void chassisMenuInit(void)
{
    chassisMenuBuildPages();

    ips114_set_dir(CORE2_IPS114_DISPLAY_DIR);
    ips114_set_font(IPS114_8X16_FONT);
    ips114_init();
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    ips114_clear();

    /* 上电先进等待 RS-485 态：未连 core1 且未进模式4 时停在等待屏，不进菜单(A8，仿 core1 WAIT_LINK)。 */
    chassisMenuState = CHASSIS_MENU_WAIT_RS485;
    chassisPageIdx = 0;
    chassisOptIdx = 0;
    chassisScrollTop = 0u;
    chassisForceRedraw = 1u;
    chassisDirtyMask = CHASSIS_MENU_DIRTY_ALL;
    chassisFeedbackHoldTicks = 0u;
    feedbackWasActive = 0u;
    chassisSurfaceResetPending = 0u;
    chassisFeedbackRenderPending = 0u;
    chassisFeedbackColor = RGB565_BLACK;
    chassisFeedbackAction = PARAM_SYNC_GLOBAL_ACTION_NONE;
    chassisFeedbackSlot = 0u;
    chassisParamSlotInspectPending = 0u;
    chassisParamGlobalLastEvent = 0u;
    chassisBrightnessSaveDelayMs = 0u;
    chassisBrightnessSavePending = 0u;
    chassisFlashActionPending = CHASSIS_MENU_FLASH_ACTION_NONE;
    chassisInitFailedMask = 0u;
    chassisInitUnverifiedMask = 0u;
    chassisInitSummaryMs = 0u;
    chassisInitSummaryLastSecond = 0xFFu;
    chassisParamSlotSelection = 1.0f;
    paramLockWasActive = 0u;
}

/* ISR 1ms：按键扫描 + 填充反馈倒计时（轻量，不触屏） */
void chassisMenuPitTick(void)
{
    menuKeyScan();
    if (chassisFeedbackHoldTicks > 0u) chassisFeedbackHoldTicks--;
    if (chassisInitSummaryMs > 0u) chassisInitSummaryMs--;
    if (chassisBrightnessSaveDelayMs > 0u) chassisBrightnessSaveDelayMs--;
}

/* 输入阶段只请求surface切换，实际清屏统一留给渲染阶段。 */
static void requestSurfaceReset(void)
{
    chassisSurfaceResetPending = 1u;
    chassisForceRedraw = 1u;
    chassisDirtyMask |= CHASSIS_MENU_DIRTY_SURFACE;
}

static void cancelPendingBrightnessSave(void)
{
    chassisBrightnessSavePending = 0u;
    chassisBrightnessSaveDelayMs = 0u;
}

static void requestSettingsSave(void)
{
    cancelPendingBrightnessSave();
    chassisFlashActionPending = CHASSIS_MENU_FLASH_ACTION_SAVE;
}

static void requestSettingsClear(void)
{
    cancelPendingBrightnessSave();
    chassisFlashActionPending = CHASSIS_MENU_FLASH_ACTION_CLEAR;
}

static void serviceBrightnessSave(void)
{
    if (core2ParamSyncOwnerServiceMutationLocked() != 0u) return;
    if ((chassisBrightnessSavePending != 0u) &&
        (chassisBrightnessSaveDelayMs == 0u))
    {
        chassisBrightnessSavePending = 0u;
        if (core2RuntimeRequestSave() == 0u)
        {
            chassisBrightnessSavePending = 1u;
            chassisBrightnessSaveDelayMs = 100u;
        }
    }
}

static void serviceFlashAction(void)
{
    uint8_t action = chassisFlashActionPending;
    uint8_t success;
    if (core2ParamSyncOwnerServiceMutationLocked() != 0u) return;
    if (action == CHASSIS_MENU_FLASH_ACTION_CLEAR_WAIT)
    {
        if (core2RuntimeParamsApplied() != 0u)
        {
            chassisFlashActionPending = CHASSIS_MENU_FLASH_ACTION_NONE;
            localFlashFeedback(CHASSIS_MENU_FLASH_ACTION_CLEAR, 1u);
        }
        return;
    }
    chassisFlashActionPending = CHASSIS_MENU_FLASH_ACTION_NONE;
    if (action == CHASSIS_MENU_FLASH_ACTION_SAVE)
    {
        success = chassisMenuSaveSettings();
        localFlashFeedback(action, success);
    }
    else if (action == CHASSIS_MENU_FLASH_ACTION_CLEAR)
    {
        success = chassisMenuClearFlash();
        if (success == 0u)
            localFlashFeedback(action, 0u);
        else if (core2RuntimeParamsApplied() != 0u)
            localFlashFeedback(action, 1u);
        else
            chassisFlashActionPending = CHASSIS_MENU_FLASH_ACTION_CLEAR_WAIT;
    }
}

/* ============================================================
 * 按键消费 + 滚动维护（仿 core0 menuInput）
 * ============================================================ */
static uint8_t keyHit(menuKeyIndexEnum k)
{
    if (menuKeyGetState(k) == MENU_KEY_SHORT_PRESS)
    {
        menuKeyClear(k);
        return 1u;
    }
    return 0u;
}

static uint8_t keyLong(menuKeyIndexEnum k)
{
    if (menuKeyGetState(k) == MENU_KEY_LONG_PRESS)
    {
        menuKeyClear(k);
        return 1u;
    }
    return 0u;
}

/* 环形循环 + 滚动窗口维护，使选中项始终可见（仿 core0 clampSelAndScroll） */
static void clampSelAndScroll(int8_t* sel, uint8_t count)
{
    if (count == 0u) { *sel = 0; chassisScrollTop = 0u; return; }
    if (*sel < 0) *sel = (int8_t) (count - 1u);
    else if (*sel >= (int8_t) count) *sel = 0;

    if ((uint8_t) *sel < chassisScrollTop)
        chassisScrollTop = (uint8_t) *sel;
    else if ((uint8_t) *sel >= (uint8_t) (chassisScrollTop + VISIBLE_ROWS))
        chassisScrollTop = (uint8_t) ((uint8_t) *sel - VISIBLE_ROWS + 1u);
}

static void enterChassisPageList(uint8_t resetSelection)
{
    chassisMenuState = CHASSIS_MENU_PAGE_LIST;
    if (resetSelection)
    {
        chassisPageIdx = 0;
        chassisScrollTop = 0u;
    }
    else
    {
        chassisScrollTop = 0u;
        clampSelAndScroll(&chassisPageIdx, chassisMenuPageCount);
    }
    requestSurfaceReset();
}

static void enterChassisOptionList(void)
{
    if (chassisPageIdx < 0 || (uint8_t) chassisPageIdx >= chassisMenuPageCount
        || chassisMenuPages[chassisPageIdx].optionCount == 0u)
    {
        chassisForceRedraw = 1u;
        return;
    }
    chassisMenuState = CHASSIS_MENU_OPTION_LIST;
    chassisOptIdx = 0;
    chassisScrollTop = 0u;
    if ((uint8_t) chassisPageIdx == chassisParamSlotsPageIndex)
        chassisParamSlotInspectPending = 1u;
    requestSurfaceReset();
}

static uint8_t currentOptionIsValid(const chassisMenuPageStruct* page)
{
    uint8_t i;
    if (page == 0 || chassisOptIdx < 0 || (uint8_t) chassisOptIdx >= page->optionCount) return 0u;
    i = (uint8_t) chassisOptIdx;
    return (uint8_t) (page->opt[i] != 0);
}

/* 填充反馈：整屏色 + 倒计时（保存绿/恢复红） */
static void flashFeedback(uint16_t color)
{
    chassisFeedbackColor = color;
    chassisFeedbackAction = PARAM_SYNC_GLOBAL_ACTION_NONE;
    chassisFeedbackSlot = 0u;
    chassisFeedbackRenderPending = 1u;
    chassisFeedbackHoldTicks = CHASSIS_MENU_FEEDBACK_HOLD_TICKS;
    chassisDirtyMask |= CHASSIS_MENU_DIRTY_FEEDBACK;
}

static void localFlashFeedback(uint8_t action, uint8_t success)
{
    chassisFeedbackColor = success ?
        ((action == CHASSIS_MENU_FLASH_ACTION_SAVE) ?
            RGB565_GREEN : RGB565_RED) : RGB565_YELLOW;
    chassisFeedbackAction = (action == CHASSIS_MENU_FLASH_ACTION_SAVE) ?
        CHASSIS_MENU_FEEDBACK_LOCAL_SAVE :
        CHASSIS_MENU_FEEDBACK_LOCAL_RESET;
    chassisFeedbackSlot = success;
    chassisFeedbackRenderPending = 1u;
    chassisFeedbackHoldTicks = CHASSIS_MENU_FEEDBACK_HOLD_TICKS;
    chassisDirtyMask |= CHASSIS_MENU_DIRTY_FEEDBACK;
}

static void paramFeedback(uint8_t action, uint8_t slot)
{
    chassisFeedbackColor = (action == PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY) ?
        RGB565_GREEN : RGB565_RED;
    chassisFeedbackAction = action;
    chassisFeedbackSlot = slot;
    chassisFeedbackRenderPending = 1u;
    chassisFeedbackHoldTicks = CHASSIS_MENU_FEEDBACK_HOLD_TICKS;
    chassisDirtyMask |= CHASSIS_MENU_DIRTY_FEEDBACK;
}

/* 待发车页(WAIT/HOME)快调灯条亮度：立即热应用，最后一次变化500ms后合并落盘。 */
static void chassisMenuAdjustBrightness(int8_t deltaPct)
{
    float prev = chassisMenuWorkingParams.lightStripBrightness;
    float b = range(prev + (float) deltaPct,
                    (float) LIGHT_STRIP_BRIGHTNESS_MIN, (float) LIGHT_STRIP_BRIGHTNESS_MAX);
    if (b == prev) return; /* 已在上/下限、值未变 → 不重复写 flash（限位处连按防磨损；值为 10 的整数倍，浮点等值比较安全）*/
    chassisMenuWorkingParams.lightStripBrightness = b;
    (void) core2RuntimeSubmitParams(&chassisMenuWorkingParams);
    chassisParamsGetActive(&chassisMenuWorkingParams);
    chassisBrightnessSavePending = 1u;
    chassisBrightnessSaveDelayMs = LIGHT_STRIP_SAVE_DELAY_MS;
    chassisDirtyMask |= CHASSIS_MENU_DIRTY_HOME_BRIGHTNESS;
}

/* ============================================================
 * 各状态按键 handler
 * ============================================================ */
static void handleHomeKeys(void)
{
    if (core2ParamSyncOwnerServiceMutationLocked() != 0u)
    {
        uint8_t key;
        if (keyHit(MENU_KEY_4)) enterChassisPageList(1u);
        for (key = 0u; key < (uint8_t) MENU_KEY_COUNT; key++)
            menuKeyClear((menuKeyIndexEnum) key);
        return;
    }
    /* 新键位(codex 复核点1)：K4 进菜单(对齐页列表/选项列表 K4=进入)；K1 短=保存 / 长=擦flash+热重载默认。
     * K2−/K3+ 灯条亮度；K5 短保存、长按人工清失控锁定。 */
    if (keyHit(MENU_KEY_4))
    {
        enterChassisPageList(1u);
    }
    else if (keyHit(MENU_KEY_2)) { chassisMenuAdjustBrightness(-(int8_t) LIGHT_STRIP_STEP_COARSE); } /* 亮度 −10% */
    else if (keyHit(MENU_KEY_3)) { chassisMenuAdjustBrightness(+(int8_t) LIGHT_STRIP_STEP_COARSE); } /* 亮度 +10% */
    else if (keyHit(MENU_KEY_1)) { requestSettingsSave(); }  /* K1 短=保存 */
    else if (keyLong(MENU_KEY_1))
    {
        requestSettingsClear();
    } /* K1 长=擦flash+热重载默认 */
    else if (keyHit(MENU_KEY_5)) { requestSettingsSave(); }  /* K5 短=保存(冗余) */
    else if (keyLong(MENU_KEY_5))
    {
        /* K5 长=失控锁定时人工解锁（免断电恢复重新发车）；未锁定则无操作。解锁后由发车门控正常受控。 */
        if (motorControlIsRunawayLatched())
        {
            motorControlClearRunaway();
            flashFeedback(RGB565_YELLOW);
        }
    }
}

static void handlePageListKeys(void)
{
    if (keyHit(MENU_KEY_4))
    {
        enterChassisOptionList();
    }
    else if (keyHit(MENU_KEY_2))
    {
        chassisPageIdx--;
        clampSelAndScroll(&chassisPageIdx, chassisMenuPageCount);
        chassisForceRedraw = 1u;
    }
    else if (keyHit(MENU_KEY_3))
    {
        chassisPageIdx++;
        clampSelAndScroll(&chassisPageIdx, chassisMenuPageCount);
        chassisForceRedraw = 1u;
    }
    else if (keyHit(MENU_KEY_1))
    {
        chassisMenuState = CHASSIS_MENU_HOME;
        requestSurfaceReset();
    }
    else if (keyHit(MENU_KEY_5))
    {
        if (core2ParamSyncOwnerServiceMutationLocked() == 0u)
        {
            requestSettingsSave();
            chassisMenuState = CHASSIS_MENU_HOME;
        }
    }
}

static void handleOptionListKeys(void)
{
    const chassisMenuPageStruct* page;
    if (chassisPageIdx < 0 || (uint8_t) chassisPageIdx >= chassisMenuPageCount)
    {
        enterChassisPageList(0u);
        return;
    }
    page = &chassisMenuPages[chassisPageIdx];

    if ((uint8_t) chassisPageIdx == chassisParamSlotsPageIndex)
    {
        uint8_t slot = (uint8_t) chassisParamSlotSelection;
        if (keyHit(MENU_KEY_5))
        {
            enterChassisPageList(0u);
        }
        else if (keyHit(MENU_KEY_2))
        {
            chassisParamSlotSelection = (float) ((slot > 1u) ? slot - 1u : 5u);
            chassisParamSlotInspectPending = 1u;
            chassisForceRedraw = 1u;
        }
        else if (keyHit(MENU_KEY_3))
        {
            chassisParamSlotSelection = (float) ((slot < 5u) ? slot + 1u : 1u);
            chassisParamSlotInspectPending = 1u;
            chassisForceRedraw = 1u;
        }
        else if (keyHit(MENU_KEY_4))
        {
            core2ParamGlobalUiSnapshot ui;
            uint8_t ok = 0u;
            core2RuntimeGetParamGlobalUi(&ui);
            if (chassisParamSlotInspectPending == 0u &&
                ui.state == CORE2_PARAM_GLOBAL_SUCCESS &&
                ui.action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY &&
                ui.slot == slot &&
                ui.slotUiState == PARAM_SYNC_SLOT_UI_FULL)
            {
                ok = core2RuntimeRequestGlobalParamAction(
                    PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME, slot);
            }
            (void) ok;
            chassisForceRedraw = 1u;
        }
        else if (keyLong(MENU_KEY_1))
        {
            uint8_t ok = core2RuntimeRequestGlobalParamAction(
                PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY, slot);
            (void) ok;
            chassisForceRedraw = 1u;
        }
        return;
    }

    if (keyHit(MENU_KEY_4))
    {
        if (core2ParamSyncOwnerServiceMutationLocked() == 0u &&
            currentOptionIsValid(page))
        {
            chassisMenuState = CHASSIS_MENU_EDIT;
            chassisForceRedraw = 1u;
        }
    }
    else if (keyHit(MENU_KEY_2))
    {
        chassisOptIdx--;
        clampSelAndScroll(&chassisOptIdx, page->optionCount);
        chassisForceRedraw = 1u;
    }
    else if (keyHit(MENU_KEY_3))
    {
        chassisOptIdx++;
        clampSelAndScroll(&chassisOptIdx, page->optionCount);
        chassisForceRedraw = 1u;
    }
    else if (keyHit(MENU_KEY_1))
    {
        enterChassisPageList(0u);
    }
    else if (keyHit(MENU_KEY_5))
    {
        if (core2ParamSyncOwnerServiceMutationLocked() == 0u)
        {
            requestSettingsSave();
            chassisMenuState = CHASSIS_MENU_HOME;
        }
    }
}

static void handleEditKeys(void)
{
    const chassisMenuPageStruct* page;
    uint8_t i;
    if (chassisPageIdx < 0 || (uint8_t) chassisPageIdx >= chassisMenuPageCount)
    {
        enterChassisPageList(0u);
        return;
    }
    page = &chassisMenuPages[chassisPageIdx];
    if (chassisOptIdx < 0 || (uint8_t) chassisOptIdx >= page->optionCount)
    {
        chassisMenuState = CHASSIS_MENU_OPTION_LIST;
        requestSurfaceReset();
        return;
    }
    i = (uint8_t) chassisOptIdx;
    if (!currentOptionIsValid(page))
    {
        chassisMenuState = CHASSIS_MENU_OPTION_LIST;
        requestSurfaceReset();
        return;
    }

    if (core2ParamSyncOwnerServiceMutationLocked() != 0u)
    {
        chassisMenuState = CHASSIS_MENU_OPTION_LIST;
        requestSurfaceReset();
        return;
    }

    if (keyHit(MENU_KEY_5))
    {
        chassisMenuState = CHASSIS_MENU_OPTION_LIST;
        requestSurfaceReset();
        return;
    }

    /* 浮点项：core2 菜单按物理方向镜像，K4 +大 K3 +小 K2 -小 K1 -大。 */
    {
        float delta = 0.0f;
        uint8_t hasDelta = 0u;
        if (keyHit(MENU_KEY_4)) { delta = page->stepL[i]; hasDelta = 1u; }
        else if (keyHit(MENU_KEY_3)) { delta = page->stepS[i]; hasDelta = 1u; }
        else if (keyHit(MENU_KEY_2)) { delta = -page->stepS[i]; hasDelta = 1u; }
        else if (keyHit(MENU_KEY_1)) { delta = -page->stepL[i]; hasDelta = 1u; }

        if (hasDelta && page->opt[i] != 0)
        {
            *page->opt[i] += delta;
            chassisMenuApplyAfterEdit();
            chassisForceRedraw = 1u;
        }
    }
}

/* 前台输入阶段只消费按键和推进页面状态，不触碰IPS114或Flash。 */
void chassisMenuInputTick(void)
{
    uint8_t k;
    uint8_t paramLocked;
    core2RuntimeSnapshotStruct runtimeSnapshot;
    core2ParamGlobalUiSnapshot paramUi;

    core2RuntimeGetSnapshot(&runtimeSnapshot);
    core2RuntimeGetParamGlobalUi(&paramUi);

    if (paramUi.eventSequence != 0u &&
        paramUi.eventSequence != chassisParamGlobalLastEvent)
    {
        chassisParamGlobalLastEvent = paramUi.eventSequence;
        if (paramUi.state == CORE2_PARAM_GLOBAL_SUCCESS &&
            (paramUi.action == PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY ||
             paramUi.action == PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME))
        {
            paramFeedback(paramUi.action, paramUi.slot);
            chassisParamSlotInspectPending = 1u;
        }
        chassisForceRedraw = 1u;
    }

    paramLocked = core2ParamSyncOwnerServiceMutationLocked();
    if (paramLocked != paramLockWasActive)
    {
        for (k = 0u; k < (uint8_t) MENU_KEY_COUNT; k++)
            menuKeyDiscardUntilRelease((menuKeyIndexEnum) k);
        if (paramLocked != 0u)
        {
            uint8_t cancelledAction = chassisFlashActionPending;
            cancelPendingBrightnessSave();
            if (chassisFlashActionPending !=
                CHASSIS_MENU_FLASH_ACTION_CLEAR_WAIT)
                chassisFlashActionPending = CHASSIS_MENU_FLASH_ACTION_NONE;
            if (cancelledAction == CHASSIS_MENU_FLASH_ACTION_SAVE ||
                cancelledAction == CHASSIS_MENU_FLASH_ACTION_CLEAR)
                localFlashFeedback(cancelledAction, 0u);
        }
        paramLockWasActive = paramLocked;
    }
    if (paramLocked == 0u && chassisMenuSyncWorkingCopy() != 0u)
        chassisForceRedraw = 1u;

    if (chassisInitSummaryMs > 0u)
    {
        goto input_done;
    }
    if (chassisInitSummaryLastSecond != 0xFFu)
    {
        chassisInitSummaryLastSecond = 0xFFu;
        requestSurfaceReset();
    }

    /* 上电等待 RS-485 门控（A8，仿 core1 WAIT_LINK→HOME）：RS-485 未活且未进模式4 → 停在等待屏、
     * 吞按键不进菜单；链路活(core1 已连) 或 进模式4(失链兜底, 车本地可用) → 迁 HOME。 */
    if (chassisMenuState == CHASSIS_MENU_WAIT_RS485)
    {
        /* 放行亮度键(K2−/K3+，500ms合并存flash)，其余键吞掉(不进调参菜单) */
        if (paramLocked == 0u)
        {
            if (keyHit(MENU_KEY_2)) chassisMenuAdjustBrightness(-(int8_t) LIGHT_STRIP_STEP_COARSE);
            else if (keyHit(MENU_KEY_3)) chassisMenuAdjustBrightness(+(int8_t) LIGHT_STRIP_STEP_COARSE);
        }
        for (k = 0u; k < (uint8_t) MENU_KEY_COUNT; k++) menuKeyClear((menuKeyIndexEnum) k);
        /* 阻塞等 core0+core1 全链路：core1(RS-485 活) && core0(经 core1 转告 cmd bit4) 都活 → 进 HOME；
         * 或 MODE4 兜底(RS-485 失链>2s 进本地 LoRa 独立)。否则停等待屏、显示等待对象(仿 core1)。 */
        if ((chassisLinkIsAlive() && chassisLinkGetCore0Alive()) || runtimeSnapshot.standalone)
        {
            chassisMenuState = CHASSIS_MENU_HOME;
            requestSurfaceReset();
        }
        goto input_done;
    }

    /* 填充反馈保持期：吞按键 + 维持填充，不渲染 */
    if (chassisFeedbackHoldTicks > 0u)
    {
        feedbackWasActive = 1u;
        for (k = 0u; k < (uint8_t) MENU_KEY_COUNT; k++)
            menuKeyDiscardUntilRelease((menuKeyIndexEnum) k);
        goto input_done;
    }
    if (feedbackWasActive)
    {
        feedbackWasActive = 0u;
        chassisFeedbackRenderPending = 0u;
        requestSurfaceReset();
    }

    if (chassisParamSlotInspectPending != 0u &&
        chassisFeedbackHoldTicks == 0u &&
        core2RuntimeRequestGlobalParamAction(
            PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY,
            (uint8_t) chassisParamSlotSelection) != 0u)
        chassisParamSlotInspectPending = 0u;

    /* 按键状态机（每轮跑，响应及时） */
    switch (chassisMenuState)
    {
        case CHASSIS_MENU_HOME:        handleHomeKeys(); break;
        case CHASSIS_MENU_PAGE_LIST:   handlePageListKeys(); break;
        case CHASSIS_MENU_OPTION_LIST: handleOptionListKeys(); break;
        case CHASSIS_MENU_EDIT:        handleEditKeys(); break;
        default: break;
    }

    if (chassisFeedbackHoldTicks > 0u)
    {
        feedbackWasActive = 1u;
        goto input_done;
    }

input_done:
    return;
}

void chassisMenuServiceDeferred(void)
{
    serviceFlashAction();
    serviceBrightnessSave();
}

/* 前台渲染阶段：集中执行清屏/整屏反馈和dirty渲染。 */
void chassisMenuRenderTick(uint8_t displayDue)
{
    if (displayDue != 0u) chassisDirtyMask |= CHASSIS_MENU_DIRTY_HOME_FACTS;
    if (chassisInitSummaryMs > 0u)
    {
        uint8_t second = (uint8_t) ((chassisInitSummaryMs + 999u) / 1000u);
        if ((second != chassisInitSummaryLastSecond) || chassisForceRedraw)
        {
            chassisRenderInitFaultSummary(chassisInitFailedMask,
                chassisInitUnverifiedMask, second);
            chassisInitSummaryLastSecond = second;
        }
        return;
    }

    if (chassisFeedbackHoldTicks > 0u)
    {
        if (chassisFeedbackRenderPending != 0u)
        {
            ips114_full(chassisFeedbackColor);
            if (chassisFeedbackAction == PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY ||
                chassisFeedbackAction == PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME)
            {
                char slotText[16];
                ips114_set_color((chassisFeedbackColor == RGB565_GREEN) ?
                    RGB565_BLACK : RGB565_WHITE, chassisFeedbackColor);
                ips114_show_string(80u, 42u,
                    (chassisFeedbackAction ==
                        PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY) ?
                        "SAVE OK" : "LOAD OK");
                (void) snprintf(slotText, sizeof(slotText), "SLOT %u",
                    (unsigned) chassisFeedbackSlot);
                ips114_show_string(88u, 66u, slotText);
                ips114_set_color(RGB565_GREEN, RGB565_BLACK);
            }
            else if (chassisFeedbackAction == CHASSIS_MENU_FEEDBACK_LOCAL_SAVE ||
                     chassisFeedbackAction == CHASSIS_MENU_FEEDBACK_LOCAL_RESET)
            {
                const char *text = (chassisFeedbackAction ==
                    CHASSIS_MENU_FEEDBACK_LOCAL_SAVE) ?
                    (chassisFeedbackSlot ? "SAVE OK" : "SAVE FAIL") :
                    (chassisFeedbackSlot ? "RESET OK" : "RESET FAIL");
                ips114_set_color(RGB565_BLACK, chassisFeedbackColor);
                ips114_show_string(72u, 50u, text);
                ips114_set_color(RGB565_GREEN, RGB565_BLACK);
            }
            chassisFeedbackAction = PARAM_SYNC_GLOBAL_ACTION_NONE;
            chassisFeedbackSlot = 0u;
            chassisFeedbackRenderPending = 0u;
        }
        return;
    }

    if (chassisSurfaceResetPending != 0u)
    {
        chassisSurfaceResetPending = 0u;
        chassisMenuClearScreen();
    }

    if (chassisMenuState == CHASSIS_MENU_WAIT_RS485)
    {
        if (displayDue || chassisForceRedraw) chassisRenderWaitRs485();
        chassisDirtyMask = 0u;
        return;
    }

    /* 渲染节流：仅 20ms 到点、事件dirty或强制重绘才画（防闪烁机制②）。
     * HOME 态实时刷新底盘速度，故 displayDue 即画；其余态靠 forceRedraw + 内部变化检测。 */
    if (!displayDue && !chassisForceRedraw && (chassisDirtyMask == 0u)) return;

    switch (chassisMenuState)
    {
        case CHASSIS_MENU_HOME:        chassisRenderHome(); break;
        case CHASSIS_MENU_PAGE_LIST:   chassisRenderPageList(); break;
        case CHASSIS_MENU_OPTION_LIST: chassisRenderOptionList(0u); break;
        case CHASSIS_MENU_EDIT:        chassisRenderOptionList(1u); break;
        default: break;
    }
    chassisDirtyMask = 0u;
}

void chassisMenuSetInitHealth(uint8_t failedMask, uint8_t unverifiedMask)
{
    chassisInitFailedMask = failedMask;
    chassisInitUnverifiedMask = unverifiedMask;
    if ((failedMask | unverifiedMask) != 0u)
    {
        chassisInitSummaryMs = 3000u;
        chassisInitSummaryLastSecond = 0xFFu;
        chassisForceRedraw = 1u;
    }
}
