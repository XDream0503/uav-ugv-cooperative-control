#ifndef _CHASSIS_MENU_INTERNAL_H_
#define _CHASSIS_MENU_INTERNAL_H_

/*
 * chassisMenu 模块内部共享头（不对外，仅 chassisMenu*.c 引用）。仿 core0 menuInternal.h 简化：
 *   chassisMenu.c        状态唯一定义 + 公共 API(chassisMenuInit/PitTick/Tick) + 状态机分发
 *   chassisMenuModel.c   页表构建 + applyAfterEdit 热生效 + 保存/恢复(转调 chassisParamsFlash*)
 *   chassisMenuRender.c  IPS114 8×16 绘制原语 + 各状态渲染
 *
 * 菜单只编辑私有 working copy；每次业务编辑经 core2RuntimeSubmitParams 一次提交，
 * 不直接持有活动仓库或 owner 内部状态。
 */

#include <stdint.h>

#include "chassisParams.h"

/* ============================================================
 * 屏幕几何（8×16 字体，IPS114 240×135 横向，仿 core0）
 * ============================================================ */
#define LCD_W        (240u)
#define LCD_H        (135u)
#define FONT_W       (8u)
#define FONT_H       (16u)
#define ROW_Y(r)     ((uint16_t) ((r) * FONT_H))
#define COL_X(c)     ((uint16_t) ((c) * FONT_W))
#define VISIBLE_ROWS (7u)  /* 标题占第 0 行，列表可见 7 行 */

#define SCROLLBAR_W (4u)
#define SCROLLBAR_X ((uint16_t) (LCD_W - 1u - SCROLLBAR_W))

/* 保存绿/恢复红 整屏填充反馈保持时长。chassisMenuPitTick 由 ISR 1ms 节拍递减。 */
#define CHASSIS_MENU_FEEDBACK_HOLD_TICKS (300u)

#define CHASSIS_MENU_DIRTY_SURFACE         (1u << 0)
#define CHASSIS_MENU_DIRTY_TITLE           (1u << 1)
#define CHASSIS_MENU_DIRTY_SELECTION       (1u << 2)
#define CHASSIS_MENU_DIRTY_HOME_BRIGHTNESS (1u << 3)
#define CHASSIS_MENU_DIRTY_HOME_FACTS      (1u << 4)
#define CHASSIS_MENU_DIRTY_FEEDBACK        (1u << 5)
#define CHASSIS_MENU_DIRTY_ALL             (0x3Fu)

/* ============================================================
 * 菜单数据结构
 * ============================================================ */
#define CHASSIS_MENU_MAX_OPTIONS (16u)
#define CHASSIS_MENU_MAX_PAGES   (12u)  /* 四轮 + Common/Yaw/Heading/LoRa/Nav = 9 页，留余量 */

typedef struct
{
    const char* name;
    uint8_t optionCount;
    const char* optName[CHASSIS_MENU_MAX_OPTIONS];
    float* opt[CHASSIS_MENU_MAX_OPTIONS]; /* 仅指向菜单 working copy 字段 */
    float stepS[CHASSIS_MENU_MAX_OPTIONS];
    float stepL[CHASSIS_MENU_MAX_OPTIONS];
} chassisMenuPageStruct;

typedef enum
{
    CHASSIS_MENU_HOME = 0,
    CHASSIS_MENU_PAGE_LIST,
    CHASSIS_MENU_OPTION_LIST,
    CHASSIS_MENU_EDIT,
    CHASSIS_MENU_WAIT_RS485 /* 上电等待 RS-485 连 core1：未连且未进模式4 时停此态，不进菜单(A8) */
} chassisMenuStateEnum;

typedef enum
{
    CHASSIS_MENU_FLASH_ACTION_NONE = 0,
    CHASSIS_MENU_FLASH_ACTION_SAVE,
    CHASSIS_MENU_FLASH_ACTION_CLEAR,
    CHASSIS_MENU_FLASH_ACTION_CLEAR_WAIT
} chassisMenuFlashActionEnum;

#define CHASSIS_MENU_FEEDBACK_LOCAL_SAVE  (0x80u)
#define CHASSIS_MENU_FEEDBACK_LOCAL_RESET (0x81u)

/* ============================================================
 * 跨文件共享状态（唯一定义在 chassisMenu.c）
 * ============================================================ */
typedef struct
{
    chassisMenuStateEnum state;
    int8_t pageIdx;
    int8_t optIdx;
    uint8_t scrollTop;
    uint8_t forceRedraw;
    uint8_t dirtyMask;
    volatile uint16_t feedbackHoldTicks;
    uint8_t feedbackWasActive;
    uint8_t surfaceResetPending;
    uint8_t feedbackRenderPending;
    uint16_t feedbackColor;
    uint8_t feedbackAction;
    uint8_t feedbackSlot;
    uint8_t paramSlotInspectPending;
    uint32_t paramGlobalLastEvent;
    volatile uint16_t brightnessSaveDelayMs;
    uint8_t brightnessSavePending;
    uint8_t flashActionPending;
    chassisMenuPageStruct pages[CHASSIS_MENU_MAX_PAGES];
    uint8_t pageCount;
    chassisParamStruct workingParams;
    uint32_t workingRevision;
    uint8_t initFailedMask;
    uint8_t initUnverifiedMask;
    volatile uint16_t initSummaryMs;
    uint8_t initSummaryLastSecond;
    uint8_t paramSlotsPageIndex;
    float paramSlotSelection;
} chassisMenuContextStruct;

extern chassisMenuContextStruct chassisMenuContext;

/* 仅限本模块三个实现文件的私有兼容别名，调用方看不到 context。 */
#define chassisMenuState         (chassisMenuContext.state)
#define chassisPageIdx           (chassisMenuContext.pageIdx)
#define chassisOptIdx            (chassisMenuContext.optIdx)
#define chassisScrollTop         (chassisMenuContext.scrollTop)
#define chassisForceRedraw       (chassisMenuContext.forceRedraw)
#define chassisDirtyMask         (chassisMenuContext.dirtyMask)
#define chassisFeedbackHoldTicks (chassisMenuContext.feedbackHoldTicks)
#define feedbackWasActive        (chassisMenuContext.feedbackWasActive)
#define chassisSurfaceResetPending (chassisMenuContext.surfaceResetPending)
#define chassisFeedbackRenderPending (chassisMenuContext.feedbackRenderPending)
#define chassisFeedbackColor      (chassisMenuContext.feedbackColor)
#define chassisFeedbackAction     (chassisMenuContext.feedbackAction)
#define chassisFeedbackSlot       (chassisMenuContext.feedbackSlot)
#define chassisParamSlotInspectPending (chassisMenuContext.paramSlotInspectPending)
#define chassisParamGlobalLastEvent (chassisMenuContext.paramGlobalLastEvent)
#define chassisBrightnessSaveDelayMs (chassisMenuContext.brightnessSaveDelayMs)
#define chassisBrightnessSavePending (chassisMenuContext.brightnessSavePending)
#define chassisFlashActionPending (chassisMenuContext.flashActionPending)
#define chassisMenuPages         (chassisMenuContext.pages)
#define chassisMenuPageCount     (chassisMenuContext.pageCount)
#define chassisMenuWorkingParams (chassisMenuContext.workingParams)
#define chassisMenuWorkingRevision (chassisMenuContext.workingRevision)
#define chassisInitFailedMask     (chassisMenuContext.initFailedMask)
#define chassisInitUnverifiedMask (chassisMenuContext.initUnverifiedMask)
#define chassisInitSummaryMs      (chassisMenuContext.initSummaryMs)
#define chassisInitSummaryLastSecond (chassisMenuContext.initSummaryLastSecond)
#define chassisParamSlotsPageIndex (chassisMenuContext.paramSlotsPageIndex)
#define chassisParamSlotSelection (chassisMenuContext.paramSlotSelection)

/* ============================================================
 * 跨文件函数原型
 * ============================================================ */
/* chassisMenuModel.c */
void chassisMenuBuildPages(void);
uint8_t chassisMenuSyncWorkingCopy(void);
void chassisMenuApplyAfterEdit(void);
uint8_t chassisMenuSaveSettings(void);   /* 经 runtime 保存当前活动参数 */
uint8_t chassisMenuClearFlash(void);     /* runtime 恢复源码默认（HOME K1 长按） */

/* chassisMenuRender.c */
void chassisRenderHome(void);
void chassisRenderPageList(void);
void chassisRenderOptionList(uint8_t editing);
void chassisRenderWaitRs485(void);    /* 等待 RS-485 连 core1 等待屏(A8) */
void chassisRenderInitFaultSummary(uint8_t failedMask, uint8_t unverifiedMask, uint8_t secondsLeft);
void chassisMenuClearScreen(void);    /* 渲染阶段切状态全清 + forceRedraw */

/* chassisMenuInput.c 已并入 chassisMenu.c（core2 简化，按键 handler 在状态机文件） */

#endif /* _CHASSIS_MENU_INTERNAL_H_ */
