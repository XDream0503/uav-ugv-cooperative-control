#ifndef _MENU_INTERNAL_H_
#define _MENU_INTERNAL_H_

/*
 * menu 模块内部共享头（不对外，仅 menu*.c 引用）
 *   menu.c        状态唯一定义点 + 公共 API + 状态机分发 + arming 门控
 *   menuModel.c   参数默认值/本地热重载/下发 + 页表构建
 *   menuPersistence.c Flash blob/CRC/版本迁移 + 读写/擦除
 *   menuRender.c  IPS114 绘制原语 + 各状态渲染
 *   menuInput.c   按键 handler + 反馈/清屏/滚动维护
 *
 * 共享状态在 menu.c 唯一定义，此处 extern 声明并按归属分组。模块私有量
 * （menuModel 的 paramTx、menuPersistence 的 flash blob、menu.c 的刷新计数等）不在此暴露。
 */

#include <stdint.h>

#include "menu.h"              /* visionTuningStruct */
#include "flightParams.h"      /* flightParamsStruct */
#include "coreDataTransfer.h"  /* flightToVisionStruct */
#include "uartLinkProto.h"

/* ============================================================
 * 屏幕几何（8×16 字体，IPS114 240×135 横向）
 * ============================================================ */
#define LCD_W        (240u)
#define LCD_H        (135u)
#define FONT_W       (8u)
#define FONT_H       (16u)
#define ROW_Y(r)     ((uint16_t) ((r) * FONT_H))
#define COL_X(c)     ((uint16_t) ((c) * FONT_W))
#define VISIBLE_ROWS (7u)  /* 标题占第 0 行，列表可见 7 行 */

/* 滚动条（列表页右侧）几何：贴右内边框 */
#define SCROLLBAR_W (4u)
#define SCROLLBAR_X ((uint16_t) (LCD_W - 1u - SCROLLBAR_W)) /* 235 */

/* 发车页右侧文字区起始列（左图区 x2..117 + 竖分隔 x120） */
#define HOME_TXT_X (124u)

/* 阈值编辑器双图布局（240×135）：标题 row0；两图并排 y=18 起，各 118×75，
 * 最大化利用图片区；底部参数行。左原图 x=1，右检测预览图 x=121。 */
#define THR_IMG_Y   (18u)
#define THR_IMG_W   (118u)
#define THR_IMG_H   (75u)
#define THR_IMG_L_X (1u)
#define THR_IMG_R_X (121u)
#define THR_TXT_Y   (112u) /* 参数行 y（第 7 行 ROW_Y(7)=112） */

/* cm_7_0 safetyState 约定值（与 core0Loop / pidFlightController 对齐）。
 * 非枚举启动约定值单一真相源在 coreDataTransfer.h，此处引用避免重复硬编码。 */
#define FC_STATE_DISARM  (0u)
#define FC_STATE_FLYING  (1u)
#define FC_STATE_PROTECT (2u)
#define FC_STATE_ARMING  FLIGHT_SAFETY_ARMING
#define FC_STATE_IMUFAIL FLIGHT_SAFETY_IMUFAIL

/* 长按/保存填充反馈保持时长：×10ms PIT = 300ms，确定时长不受前台帧率影响 */
#define MENU_FEEDBACK_HOLD_TICKS (30u)

/* ============================================================
 * 菜单数据结构
 * ============================================================ */
#define MENU_MAX_OPTIONS (16u)
#define MENU_MAX_PAGES   (24u) /* menuPages[] 容量；新增页前确认不超此值 */

typedef struct
{
    const char* name;
    uint8_t optionCount;
    const char* optName[MENU_MAX_OPTIONS];
    float* opt[MENU_MAX_OPTIONS];
    float stepS[MENU_MAX_OPTIONS];
    float stepL[MENU_MAX_OPTIONS];
    uint8_t isVision[MENU_MAX_OPTIONS]; /* 1=视觉/相机本地参数；0=飞控参数推 cm_7_0 */
} menuPageStruct;

typedef enum
{
    MENU_HOME = 0,
    MENU_PAGE_LIST,
    MENU_OPTION_LIST,
    MENU_EDIT,
    MENU_THRESH_EDIT, /* 检测阈值编辑器：双图实时对照 + Lo/Hi/Exp 热调 */
    MENU_PARAM_SLOTS
} menuStateEnum;

typedef enum
{
    MENU_PARAM_GLOBAL_IDLE = 0u,
    MENU_PARAM_GLOBAL_QUEUED,
    MENU_PARAM_GLOBAL_PROGRESS,
    MENU_PARAM_GLOBAL_SUCCESS,
    MENU_PARAM_GLOBAL_FAILED
} menuParamGlobalUiState;

typedef struct
{
    uint8_t state;
    uint8_t phase;
    uint8_t target;
    uint8_t error;
    uint8_t action;
    uint8_t slot;
    uint8_t slotUiState;
    uint8_t reserved;
} menuParamGlobalUiSnapshot;

/* ============================================================
 * 跨文件共享状态（唯一定义在 menu.c）
 *   menuVisionTuning 见 menu.h（视觉侧亦消费）。此处声明其余跨模块量。
 * ============================================================ */
/* menu owner 跨实现文件共享的私有 context。调用方只见 menu.h facade。 */
typedef struct
{
    visionTuningStruct visionTuning;
    float cannyLowF;
    float cannyHighF;
    float exposureF;
    float detectModeF;
    float binaryCcLowF;
    float binaryCcHighF;
    float binaryCcAreaMinF;
    float binaryCcAreaMaxF;
    float binaryCcBrightnessMinF;
    float binaryCcEccMaxF;
    float binaryCcFillMinF;
    float binaryCcHuMaxF;
    float binaryCcOrientBrightMinF;
    float binaryCcOrientBorderMarginF;
    float binaryCcOrientConfidenceMinF;
    float binaryCcOrientHoldFramesF;
    float orientJumpMaxF;
    float orientRecoverF;
    float orientConfirmFramesF;
    float contourSizeMinF;
    float contourSizeMaxF;
    float contourHuLostF;
    float contourBrightnessMaxF;
    flightParamsStruct flightWork;
    float visionPosErrEnableF;
    float systemModeF;
    menuStateEnum state;
    int8_t pageIdx;
    int8_t optIdx;
    uint8_t scrollTop;
    uint8_t forceRedraw;
    uint8_t threshSel;
    uint8_t paramSlotPageIndex;
    uint8_t selectedParamSlot;
    uint8_t keyTargetCore;
    uint32_t kvmRouteEpoch;
    uint32_t remoteKeySeq;
    uint8_t remoteKeyId;
    uint8_t remoteKeyState;
    uint8_t remoteKeyPending;
    uint8_t remoteRouteRestartPending;
    uint8_t remoteEnterThresholdPending;
    uint8_t remoteDeferredKeyValid;
    uint8_t remoteDeferredKeyId;
    uint8_t remoteDeferredKeyState;
    uint32_t remoteDeferredKeyTickMs;
    uint8_t armBarLast;
    volatile uint8_t feedbackHoldTicks;
    uint32_t seqParam;
    uint32_t seqLaunch;
    uint32_t seqStandby;
    uint32_t seqClear;
    uint32_t bootEpoch;
    flightToVisionStruct flightRx;
    uint32_t flightLastGeneration;
    uint32_t flightLastAdvanceMs;
    uint8_t flightGenerationPrimed;
    uint8_t flightSnapshotAvailable;
    uint8_t mutationLockLast;
    kvmStatusToMenuStruct kvmRx;
    volatile uint32_t tickMs;
    uint32_t kvmReadFailureStartMs;
    uint8_t kvmReadFailureActive;
    menuPageStruct pages[MENU_MAX_PAGES];
    uint8_t pageCount;
    uint8_t bootArmingDone;
    uint8_t bootRenderState;
    uint8_t feedbackWasActive;
    volatile uint8_t lcdRefreshFlag;
    uint8_t lcdRefreshCount;
    uint8_t initFailedMask;
    uint8_t initUnverifiedMask;
    volatile uint16_t initSummaryTicks;
    uint16_t initSummaryLastSecond;
    uint8_t initSummaryPresented;
    uint8_t inputServiced;
    uint8_t pendingScreenClear;
    uint8_t pendingFeedback;
    uint16_t pendingFeedbackColor;
    uint8_t pendingFeedbackAction;
    uint8_t pendingFeedbackSlot;
    uint8_t pendingStorageAction;
    uint8_t faultPageActive;
    uint8_t faultAckPending;
    uint8_t faultDisplayReason;
    uint8_t faultRenderedReason;
    uint8_t faultRenderedSafetyState;
} menuContextStruct;

extern menuContextStruct menuContext;

#define menuVisionTuning              menuContext.visionTuning
#define cannyLowF                     menuContext.cannyLowF
#define cannyHighF                    menuContext.cannyHighF
#define exposureF                     menuContext.exposureF
#define detectModeF                   menuContext.detectModeF
#define binaryCcLowF                  menuContext.binaryCcLowF
#define binaryCcHighF                 menuContext.binaryCcHighF
#define binaryCcAreaMinF              menuContext.binaryCcAreaMinF
#define binaryCcAreaMaxF              menuContext.binaryCcAreaMaxF
#define binaryCcBrightnessMinF        menuContext.binaryCcBrightnessMinF
#define binaryCcEccMaxF               menuContext.binaryCcEccMaxF
#define binaryCcFillMinF              menuContext.binaryCcFillMinF
#define binaryCcHuMaxF                menuContext.binaryCcHuMaxF
#define binaryCcOrientBrightMinF      menuContext.binaryCcOrientBrightMinF
#define binaryCcOrientBorderMarginF   menuContext.binaryCcOrientBorderMarginF
#define binaryCcOrientConfidenceMinF  menuContext.binaryCcOrientConfidenceMinF
#define binaryCcOrientHoldFramesF     menuContext.binaryCcOrientHoldFramesF
#define orientJumpMaxF                menuContext.orientJumpMaxF
#define orientRecoverF                menuContext.orientRecoverF
#define orientConfirmFramesF          menuContext.orientConfirmFramesF
#define contourSizeMinF               menuContext.contourSizeMinF
#define contourSizeMaxF               menuContext.contourSizeMaxF
#define contourHuLostF                menuContext.contourHuLostF
#define contourBrightnessMaxF         menuContext.contourBrightnessMaxF
#define menuFlightWork                menuContext.flightWork
#define visionPosErrEnableF           menuContext.visionPosErrEnableF
#define systemModeF                   menuContext.systemModeF
#define menuState                     menuContext.state
#define pageIdx                       menuContext.pageIdx
#define optIdx                        menuContext.optIdx
#define scrollTop                     menuContext.scrollTop
#define forceRedraw                   menuContext.forceRedraw
#define threshSel                     menuContext.threshSel
#define paramSlotPageIndex            menuContext.paramSlotPageIndex
#define selectedParamSlot             menuContext.selectedParamSlot
#define menuKeyTargetCore             menuContext.keyTargetCore
#define menuKvmRouteEpoch             menuContext.kvmRouteEpoch
#define remoteKeySeq                  menuContext.remoteKeySeq
#define remoteKeyId                   menuContext.remoteKeyId
#define remoteKeyState                menuContext.remoteKeyState
#define remoteKeyPending              menuContext.remoteKeyPending
#define remoteRouteRestartPending     menuContext.remoteRouteRestartPending
#define remoteEnterThresholdPending   menuContext.remoteEnterThresholdPending
#define remoteDeferredKeyValid        menuContext.remoteDeferredKeyValid
#define remoteDeferredKeyId           menuContext.remoteDeferredKeyId
#define remoteDeferredKeyState        menuContext.remoteDeferredKeyState
#define remoteDeferredKeyTickMs       menuContext.remoteDeferredKeyTickMs
#define armBarLast                    menuContext.armBarLast
#define feedbackHoldTicks             menuContext.feedbackHoldTicks
#define seqParam                      menuContext.seqParam
#define seqLaunch                     menuContext.seqLaunch
#define seqStandby                    menuContext.seqStandby
#define seqClear                      menuContext.seqClear
#define bootEpoch                     menuContext.bootEpoch
#define flightRx                      menuContext.flightRx
#define flightLastGeneration          menuContext.flightLastGeneration
#define flightLastAdvanceMs           menuContext.flightLastAdvanceMs
#define flightGenerationPrimed        menuContext.flightGenerationPrimed
#define flightSnapshotAvailable       menuContext.flightSnapshotAvailable
#define mutationLockLast              menuContext.mutationLockLast
#define kvmRx                         menuContext.kvmRx
#define menuTickMs                    menuContext.tickMs
#define kvmReadFailureStartMs         menuContext.kvmReadFailureStartMs
#define kvmReadFailureActive          menuContext.kvmReadFailureActive
#define menuPages                     menuContext.pages
#define menuPageCount                 menuContext.pageCount
#define bootArmingDone                menuContext.bootArmingDone
#define bootRenderState               menuContext.bootRenderState
#define feedbackWasActive             menuContext.feedbackWasActive
#define lcdRefreshFlag                menuContext.lcdRefreshFlag
#define lcdRefreshCount               menuContext.lcdRefreshCount
#define menuInitFailedMask            menuContext.initFailedMask
#define menuInitUnverifiedMask        menuContext.initUnverifiedMask
#define menuInitSummaryTicks          menuContext.initSummaryTicks
#define menuInitSummaryLastSecond     menuContext.initSummaryLastSecond
#define menuInitSummaryPresented      menuContext.initSummaryPresented
#define menuInputServiced             menuContext.inputServiced
#define menuPendingScreenClear        menuContext.pendingScreenClear
#define menuPendingFeedback           menuContext.pendingFeedback
#define menuPendingFeedbackColor      menuContext.pendingFeedbackColor
#define menuPendingFeedbackAction     menuContext.pendingFeedbackAction
#define menuPendingFeedbackSlot       menuContext.pendingFeedbackSlot
#define menuPendingStorageAction      menuContext.pendingStorageAction
#define menuFaultPageActive           menuContext.faultPageActive
#define menuFaultAckPending           menuContext.faultAckPending
#define menuFaultDisplayReason        menuContext.faultDisplayReason
#define menuFaultRenderedReason       menuContext.faultRenderedReason
#define menuFaultRenderedSafetyState  menuContext.faultRenderedSafetyState

/* ============================================================
 * 跨文件函数原型
 * ============================================================ */
/* menuModel.c：参数模型 + 页表 */
void menuFillVisionTuningDefaults(visionTuningStruct* tuning);
void menuFillBinaryCcDefaults(void);
void menuLoadDefaults(void);
void applyVisionLocal(void);
void menuPushParams(void);
void menuBuildPages(void);
void applyAfterEdit(uint8_t isVisionOpt);
void menuSaveSettings(void);
void menuRestoreDefaults(void);
void menuRequestScreenClear(void);
void menuRequestFeedback(uint16_t color);
void menuRequestParamFeedback(uint16_t color, uint8_t action, uint8_t slot);
void menuRequestSaveSettings(void);
void menuRequestRestoreDefaults(void);

/* menuPersistence.c：Flash blob/CRC/版本迁移 + 读写/擦除 */
void menuFlashLoad(void);
void menuFlashSave(void);
void menuFlashErase(void);

/* menuRender.c：各状态渲染 */
void renderTofInit(void);
void renderArming(uint8_t progress);
void renderInitFaultSummary(uint8_t failedMask, uint8_t unverifiedMask, uint8_t secondsLeft);
void renderFaultReasonPage(uint8_t reason, uint8_t safetyState,
    uint8_t fullRedraw, uint8_t reasonChanged, uint8_t stateChanged);
void renderHome(void);
void renderThreshEdit(void);
void renderPageList(void);
void renderOptionList(uint8_t editing);
void renderParamSlots(void);
void menuRenderResetListSnapshot(void); /* 切状态/清屏复位列表渲染快照 → 下次列表渲染为结构性整页重绘 */

/* menuInput.c：按键 handler + 共享清屏 */
void clearScreenForState(void);
uint8_t handleFlightStandbyKey(void); /* 飞行态 K5 长按: 立即请求回 DISARMED 待机 */
uint8_t handleFaultReasonAck(void);   /* 故障原因页 K5 短按：只确认原因，不发车 */
void handleHomeKeys(void);
void handleRemoteForward(void); /* 远程操控模式: 转发按键给 core1(不进本地菜单) */
void handlePageListKeys(void);
void handleOptionListKeys(void);
void handleEditKeys(void);
void handleThreshEditKeys(void);
void handleParamSlotKeys(void);
void menuParamGlobalReset(void);
void menuParamGlobalPoll(void);
void menuParamGlobalGetUi(menuParamGlobalUiSnapshot *snapshot);

#endif /* _MENU_INTERNAL_H_ */
