#ifndef _MENU_INTERNAL_H_
#define _MENU_INTERNAL_H_

/*
 * core1 cm_7_1 菜单模块内部共享头（不对外，仅 menu*.c 引用）。
 * 移植自 core0 菜单框架, 精简为信标视觉参数(无飞控参数), 按键来自核间串口透传。
 *   menu.c          状态唯一定义 + 公共 API + 状态机分发 + 链路握手门控
 *   menuModel.c     视觉参数工作副本/默认/热重载到 visionParams + 页表 + flash(经 visionParams)
 *   menuRender.c    IPS114 8×16 渲染(发车页左图右字 + 阈值双图 + 列表) + 操控权绿/红边框
 *   menuInput.c     按键 handler + 清屏/反馈/滚动维护
 */

#include <stdint.h>

/* ============================================================
 * 屏幕几何（8×16 字体，IPS114 240×135 横向，与 core0 一致）
 * ============================================================ */
#define LCD_W        (240u)
#define LCD_H        (135u)
#define FONT_W       (8u)
#define FONT_H       (16u)
#define ROW_Y(r)     ((uint16_t) ((r) * FONT_H))
#define COL_X(c)     ((uint16_t) ((c) * FONT_W))
#define VISIBLE_ROWS (7u)

#define SCROLLBAR_W (4u)
#define SCROLLBAR_X ((uint16_t) (LCD_W - 1u - SCROLLBAR_W))

/* 阈值编辑器双图布局: 标题 row0; 两图并排 y=18, 各 110×70(贴近 188:120≈1.57 比例);
 * 左原图 x=2, 右 BinaryCC mask x=124; 底部参数行 row7。 */
#define THR_IMG_Y   (18u)
#define THR_IMG_W   (110u)
#define THR_IMG_H   (70u)
#define THR_IMG_L_X (2u)
#define THR_IMG_R_X (124u)
#define THR_TXT_Y   (112u)

/* 长按/保存填充反馈保持时长：×10ms PIT = 300ms */
#define MENU_FEEDBACK_HOLD_TICKS (30u)

/* 核间链路断联保护开关(与 core0 boardConfig.h 同名同义): 1=断联(core0 链路超时)→回等待页+提示;
 * 0=断联仅停止操控不强制回退(便于调试)。core1 据共享内存 linkUp 判 core0 在线。
 * 注意: core0 boardConfig.h 有同名宏, 两核改值须同步(语义对称, 缺一端则保护不对等)。 */
#ifndef INTER_CORE_LINK_GUARD_ENABLE
#define INTER_CORE_LINK_GUARD_ENABLE (1)
#endif

/* ============================================================
 * 菜单数据结构（与 core0 同构）
 * ============================================================ */
#define MENU_MAX_OPTIONS (16u)
#define MENU_MAX_PAGES   (20u)

typedef struct
{
    const char* name;
    uint8_t optionCount;
    const char* optName[MENU_MAX_OPTIONS];
    float* opt[MENU_MAX_OPTIONS];
    float stepS[MENU_MAX_OPTIONS];
    float stepL[MENU_MAX_OPTIONS];
    uint8_t decimals[MENU_MAX_OPTIONS]; /* 0=按当前值与细调步长自动推导 */
} menuPageStruct;

typedef enum
{
    MENU_WAIT_LINK = 0, /* 上电等核间通信确认(core0 链路在线)才进 HOME */
    MENU_HOME,
    MENU_PAGE_LIST,
    MENU_OPTION_LIST,
    MENU_EDIT,
    MENU_THRESH_EDIT
} menuStateEnum;

/* ============================================================
 * 跨文件共享状态（唯一定义在 menu.c）
 * ============================================================ */
typedef struct
{
    float detectModeF, cannyLowF, cannyHighF, legacyCannyLowF, legacyCannyHighF, exposureF;
    float beaconSizeMinF, beaconSizeMaxF, beaconEccMaxF, beaconBrightMinF;
    float beaconMaxEndpointsF, beaconFillMinF, beaconHuMaxF, beaconHuAreaMinF;
    float trackAssocDistF, trackSizeRatioF, trackConfirmHitsF, trackDropMissesF, trackCoastMissesF;
    float trackPositionAlphaF, trackSizeAlphaF, trackAreaVelAlphaF;
    float trackAssocScoreMaxF, trackAssocAreaWeightF, trackAssocAreaVelWeightF;
    float planningEdgePredictionHoldMsF;
    float c1EdgeBandLeftF, c1EdgeBandRightF, c1EdgeBandTopF, c1EdgeBandBottomF;
    float observerEdgeBandLeftF, observerEdgeBandRightF, observerEdgeBandTopF, observerEdgeBandBottomF;
    float c1BorderEnterLeftF, c1BorderExitLeftF, c1BorderEnterRightF, c1BorderExitRightF;
    float c1BorderEnterTopF, c1BorderExitTopF, c1BorderEnterBottomF, c1BorderExitBottomF;
    float observerBorderEnterLeftF, observerBorderExitLeftF, observerBorderEnterRightF, observerBorderExitRightF;
    float observerBorderEnterTopF, observerBorderExitTopF, observerBorderEnterBottomF, observerBorderExitBottomF;
    float planningKpVxF, planningKpVyF;
    float core3PlanningKpVxF, core3PlanningKpVyF, core3PlanningKpWzF;
    float planningVxMaxF, planningVyMaxF, planningWzMaxF;
    float planningVxSlewPerSF, planningVySlewPerSF, planningWzSlewPerSF;
    float planningVxMinF, planningVyMinF, planningWzMinF;
    float planningDeadzoneEnterF, planningDeadzoneExitF;
    float planningCore0PoseMinConfidenceF;
    float c1Core0PoseOffsetXF, c1Core0PoseOffsetYF;
    float planningCore0PoseHeadingOffsetRadF, planningCore0PoseHeadingSignF, poseHoldMsF;
    float planningVxSignF, planningVySignF, planningWzSignF;
    float planningDispatchEnableF, planningSearchEnableF, planningPlanTimeoutMsF;
    float planningSearchWzF, planningSearchTimeoutMsF;
    float planningPostTakeoffDelayMsF, planningFirstBeaconForwardSpeedF;
    float planningFirstBeaconForwardEnableF;
    float planningTdRvxF, planningTdRvyF, planningTdRwzF, planningTdNF;
    float planningTdVxEnableF, planningTdVyEnableF, planningTdWzEnableF;
    float maxBeaconsF, core3ObservationTimeoutMsF;
    float core3CenterXF, core3CenterYF, core3ScaleF, core3MountYawRadF, core3MirrorXF;
    float core3ErrorFwdSignF, core3ErrorRightSignF;
    float core3Core0PoseOffsetXF, core3Core0PoseOffsetYF;
    float core3PlanningVxSignF, core3PlanningVySignF, core3PlanningWzSignF;
    float c1FreshGateMsF, c3FreshGateMsF;
    float c4FreshGateMsF, c4ObservationTimeoutMsF;
    float c4EdgeBandLeftF, c4EdgeBandRightF, c4EdgeBandTopF, c4EdgeBandBottomF;
    float c4BorderEnterLeftF, c4BorderExitLeftF, c4BorderEnterRightF, c4BorderExitRightF;
    float c4BorderEnterTopF, c4BorderExitTopF, c4BorderEnterBottomF, c4BorderExitBottomF;
    float core4PlanningKpVxF, core4PlanningKpVyF, core4PlanningKpWzF;
    float core4CenterXF, core4CenterYF, core4ScaleF, core4MountYawRadF, core4MirrorXF;
    float core4ErrorFwdSignF, core4ErrorRightSignF;
    float core4Core0PoseOffsetXF, core4Core0PoseOffsetYF;
    float core4PlanningVxSignF, core4PlanningVySignF, core4PlanningWzSignF;
} menuWorkingParamsStruct;
/* 阈值编辑器当前项；枚举值即原 0/1/2，COUNT 供循环切换取模。 */
typedef enum
{
    THRESH_SEL_CANNY_LOW  = 0,
    THRESH_SEL_CANNY_HIGH = 1,
    THRESH_SEL_EXPOSURE   = 2,
    THRESH_SEL_COUNT      = 3
} threshSelEnum;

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
    uint32_t diagnostic;
} menuParamGlobalUiSnapshot;
typedef struct
{
    menuWorkingParamsStruct working;
    menuStateEnum state;
    int8_t pageIdx;
    int8_t optIdx;
    uint8_t scrollTop;
    uint8_t forceRedraw;
    threshSelEnum threshSel;
    uint8_t controlOwned;
    volatile uint8_t feedbackHoldTicks;
    volatile uint8_t lcdRefreshFlag;
    volatile uint8_t homeVisualRefreshFlag;
    menuPageStruct pages[MENU_MAX_PAGES];
    uint32_t kvmTickSeq;
    uint8_t pageCount;
    uint8_t feedbackWasActive;
    uint8_t lcdRefreshCount;
    uint8_t homeVisualRefreshCount;
    uint8_t waitLinkRendered;
    uint8_t initFailedMask;
    uint8_t initUnverifiedMask;
    volatile uint16_t initSummaryTicks;
    uint16_t initSummaryLastSecond;
    uint8_t inputServiced;
    uint8_t pendingScreenClear;
    uint8_t pendingFeedback;
    uint16_t pendingFeedbackColor;
    uint8_t pendingFeedbackAction;
    uint8_t pendingFeedbackSlot;
    uint8_t pendingStorageAction;
    uint8_t mutationLockLast;
    uint8_t kvmDesiredTargetPrimed;
    uint8_t lastValidKvmDesiredTarget;
    uint8_t paramSlotsPageIndex;
    float paramSlotSelection;
    uint32_t paramsRevision;
} menuContextStruct;

extern menuContextStruct menuContext;

#define detectModeF menuContext.working.detectModeF
#define cannyLowF menuContext.working.cannyLowF
#define cannyHighF menuContext.working.cannyHighF
#define legacyCannyLowF menuContext.working.legacyCannyLowF
#define legacyCannyHighF menuContext.working.legacyCannyHighF
#define exposureF menuContext.working.exposureF
#define beaconSizeMinF menuContext.working.beaconSizeMinF
#define beaconSizeMaxF menuContext.working.beaconSizeMaxF
#define beaconEccMaxF menuContext.working.beaconEccMaxF
#define beaconBrightMinF menuContext.working.beaconBrightMinF
#define beaconMaxEndpointsF menuContext.working.beaconMaxEndpointsF
#define beaconFillMinF menuContext.working.beaconFillMinF
#define beaconHuMaxF menuContext.working.beaconHuMaxF
#define beaconHuAreaMinF menuContext.working.beaconHuAreaMinF
#define trackAssocDistF menuContext.working.trackAssocDistF
#define trackSizeRatioF menuContext.working.trackSizeRatioF
#define trackConfirmHitsF menuContext.working.trackConfirmHitsF
#define trackDropMissesF menuContext.working.trackDropMissesF
#define trackCoastMissesF menuContext.working.trackCoastMissesF
#define trackPositionAlphaF menuContext.working.trackPositionAlphaF
#define trackSizeAlphaF menuContext.working.trackSizeAlphaF
#define trackAreaVelAlphaF menuContext.working.trackAreaVelAlphaF
#define trackAssocScoreMaxF menuContext.working.trackAssocScoreMaxF
#define trackAssocAreaWeightF menuContext.working.trackAssocAreaWeightF
#define trackAssocAreaVelWeightF menuContext.working.trackAssocAreaVelWeightF
#define planningEdgePredictionHoldMsF menuContext.working.planningEdgePredictionHoldMsF
#define c1EdgeBandLeftF menuContext.working.c1EdgeBandLeftF
#define c1EdgeBandRightF menuContext.working.c1EdgeBandRightF
#define c1EdgeBandTopF menuContext.working.c1EdgeBandTopF
#define c1EdgeBandBottomF menuContext.working.c1EdgeBandBottomF
#define observerEdgeBandLeftF menuContext.working.observerEdgeBandLeftF
#define observerEdgeBandRightF menuContext.working.observerEdgeBandRightF
#define observerEdgeBandTopF menuContext.working.observerEdgeBandTopF
#define observerEdgeBandBottomF menuContext.working.observerEdgeBandBottomF
#define c1BorderEnterLeftF menuContext.working.c1BorderEnterLeftF
#define c1BorderExitLeftF menuContext.working.c1BorderExitLeftF
#define c1BorderEnterRightF menuContext.working.c1BorderEnterRightF
#define c1BorderExitRightF menuContext.working.c1BorderExitRightF
#define c1BorderEnterTopF menuContext.working.c1BorderEnterTopF
#define c1BorderExitTopF menuContext.working.c1BorderExitTopF
#define c1BorderEnterBottomF menuContext.working.c1BorderEnterBottomF
#define c1BorderExitBottomF menuContext.working.c1BorderExitBottomF
#define observerBorderEnterLeftF menuContext.working.observerBorderEnterLeftF
#define observerBorderExitLeftF menuContext.working.observerBorderExitLeftF
#define observerBorderEnterRightF menuContext.working.observerBorderEnterRightF
#define observerBorderExitRightF menuContext.working.observerBorderExitRightF
#define observerBorderEnterTopF menuContext.working.observerBorderEnterTopF
#define observerBorderExitTopF menuContext.working.observerBorderExitTopF
#define observerBorderEnterBottomF menuContext.working.observerBorderEnterBottomF
#define observerBorderExitBottomF menuContext.working.observerBorderExitBottomF
#define planningKpVxF menuContext.working.planningKpVxF
#define planningKpVyF menuContext.working.planningKpVyF
#define core3PlanningKpVxF menuContext.working.core3PlanningKpVxF
#define core3PlanningKpVyF menuContext.working.core3PlanningKpVyF
#define core3PlanningKpWzF menuContext.working.core3PlanningKpWzF
#define planningVxMaxF menuContext.working.planningVxMaxF
#define planningVyMaxF menuContext.working.planningVyMaxF
#define planningWzMaxF menuContext.working.planningWzMaxF
#define planningVxSlewPerSF menuContext.working.planningVxSlewPerSF
#define planningVySlewPerSF menuContext.working.planningVySlewPerSF
#define planningWzSlewPerSF menuContext.working.planningWzSlewPerSF
#define planningVxMinF menuContext.working.planningVxMinF
#define planningVyMinF menuContext.working.planningVyMinF
#define planningWzMinF menuContext.working.planningWzMinF
#define planningDeadzoneEnterF menuContext.working.planningDeadzoneEnterF
#define planningDeadzoneExitF menuContext.working.planningDeadzoneExitF
#define planningCore0PoseMinConfidenceF menuContext.working.planningCore0PoseMinConfidenceF
#define c1Core0PoseOffsetXF menuContext.working.c1Core0PoseOffsetXF
#define c1Core0PoseOffsetYF menuContext.working.c1Core0PoseOffsetYF
#define planningCore0PoseHeadingOffsetRadF menuContext.working.planningCore0PoseHeadingOffsetRadF
#define planningCore0PoseHeadingSignF menuContext.working.planningCore0PoseHeadingSignF
#define poseHoldMsF menuContext.working.poseHoldMsF
#define planningVxSignF menuContext.working.planningVxSignF
#define planningVySignF menuContext.working.planningVySignF
#define planningWzSignF menuContext.working.planningWzSignF
#define planningDispatchEnableF menuContext.working.planningDispatchEnableF
#define planningSearchEnableF menuContext.working.planningSearchEnableF
#define planningPlanTimeoutMsF menuContext.working.planningPlanTimeoutMsF
#define planningSearchWzF menuContext.working.planningSearchWzF
#define planningSearchTimeoutMsF menuContext.working.planningSearchTimeoutMsF
#define planningPostTakeoffDelayMsF menuContext.working.planningPostTakeoffDelayMsF
#define planningFirstBeaconForwardSpeedF menuContext.working.planningFirstBeaconForwardSpeedF
#define planningFirstBeaconForwardEnableF menuContext.working.planningFirstBeaconForwardEnableF
#define planningTdRvxF menuContext.working.planningTdRvxF
#define planningTdRvyF menuContext.working.planningTdRvyF
#define planningTdRwzF menuContext.working.planningTdRwzF
#define planningTdNF menuContext.working.planningTdNF
#define planningTdVxEnableF menuContext.working.planningTdVxEnableF
#define planningTdVyEnableF menuContext.working.planningTdVyEnableF
#define planningTdWzEnableF menuContext.working.planningTdWzEnableF
#define maxBeaconsF menuContext.working.maxBeaconsF
#define core3ObservationTimeoutMsF menuContext.working.core3ObservationTimeoutMsF
#define core3CenterXF menuContext.working.core3CenterXF
#define core3CenterYF menuContext.working.core3CenterYF
#define core3ScaleF menuContext.working.core3ScaleF
#define core3MountYawRadF menuContext.working.core3MountYawRadF
#define core3MirrorXF menuContext.working.core3MirrorXF
#define core3ErrorFwdSignF menuContext.working.core3ErrorFwdSignF
#define core3ErrorRightSignF menuContext.working.core3ErrorRightSignF
#define core3Core0PoseOffsetXF menuContext.working.core3Core0PoseOffsetXF
#define core3Core0PoseOffsetYF menuContext.working.core3Core0PoseOffsetYF
#define core3PlanningVxSignF menuContext.working.core3PlanningVxSignF
#define core3PlanningVySignF menuContext.working.core3PlanningVySignF
#define core3PlanningWzSignF menuContext.working.core3PlanningWzSignF
#define c1FreshGateMsF menuContext.working.c1FreshGateMsF
#define c3FreshGateMsF menuContext.working.c3FreshGateMsF
#define c4FreshGateMsF menuContext.working.c4FreshGateMsF
#define c4ObservationTimeoutMsF menuContext.working.c4ObservationTimeoutMsF
#define c4EdgeBandLeftF menuContext.working.c4EdgeBandLeftF
#define c4EdgeBandRightF menuContext.working.c4EdgeBandRightF
#define c4EdgeBandTopF menuContext.working.c4EdgeBandTopF
#define c4EdgeBandBottomF menuContext.working.c4EdgeBandBottomF
#define c4BorderEnterLeftF menuContext.working.c4BorderEnterLeftF
#define c4BorderExitLeftF menuContext.working.c4BorderExitLeftF
#define c4BorderEnterRightF menuContext.working.c4BorderEnterRightF
#define c4BorderExitRightF menuContext.working.c4BorderExitRightF
#define c4BorderEnterTopF menuContext.working.c4BorderEnterTopF
#define c4BorderExitTopF menuContext.working.c4BorderExitTopF
#define c4BorderEnterBottomF menuContext.working.c4BorderEnterBottomF
#define c4BorderExitBottomF menuContext.working.c4BorderExitBottomF
#define core4PlanningKpVxF menuContext.working.core4PlanningKpVxF
#define core4PlanningKpVyF menuContext.working.core4PlanningKpVyF
#define core4PlanningKpWzF menuContext.working.core4PlanningKpWzF
#define core4CenterXF menuContext.working.core4CenterXF
#define core4CenterYF menuContext.working.core4CenterYF
#define core4ScaleF menuContext.working.core4ScaleF
#define core4MountYawRadF menuContext.working.core4MountYawRadF
#define core4MirrorXF menuContext.working.core4MirrorXF
#define core4ErrorFwdSignF menuContext.working.core4ErrorFwdSignF
#define core4ErrorRightSignF menuContext.working.core4ErrorRightSignF
#define core4Core0PoseOffsetXF menuContext.working.core4Core0PoseOffsetXF
#define core4Core0PoseOffsetYF menuContext.working.core4Core0PoseOffsetYF
#define core4PlanningVxSignF menuContext.working.core4PlanningVxSignF
#define core4PlanningVySignF menuContext.working.core4PlanningVySignF
#define core4PlanningWzSignF menuContext.working.core4PlanningWzSignF
#define menuCurrentState menuContext.state
#define pageIdx menuContext.pageIdx
#define optIdx menuContext.optIdx
#define scrollTop menuContext.scrollTop
#define forceRedraw menuContext.forceRedraw
#define threshSel menuContext.threshSel
#define controlOwned menuContext.controlOwned
#define feedbackHoldTicks menuContext.feedbackHoldTicks
#define lcdRefreshFlag menuContext.lcdRefreshFlag
#define homeVisualRefreshFlag menuContext.homeVisualRefreshFlag
#define menuPages menuContext.pages
#define menuPageCount menuContext.pageCount
#define kvmTickSeq menuContext.kvmTickSeq
#define feedbackWasActive menuContext.feedbackWasActive
#define lcdRefreshCount menuContext.lcdRefreshCount
#define homeVisualRefreshCount menuContext.homeVisualRefreshCount
#define waitLinkRendered menuContext.waitLinkRendered
#define initFailedMask menuContext.initFailedMask
#define initUnverifiedMask menuContext.initUnverifiedMask
#define initSummaryTicks menuContext.initSummaryTicks
#define initSummaryLastSecond menuContext.initSummaryLastSecond
#define menuInputServiced menuContext.inputServiced
#define menuPendingScreenClear menuContext.pendingScreenClear
#define menuPendingFeedback menuContext.pendingFeedback
#define menuPendingFeedbackColor menuContext.pendingFeedbackColor
#define menuPendingFeedbackAction menuContext.pendingFeedbackAction
#define menuPendingFeedbackSlot menuContext.pendingFeedbackSlot
#define menuPendingStorageAction menuContext.pendingStorageAction
#define mutationLockLast menuContext.mutationLockLast
#define kvmDesiredTargetPrimed menuContext.kvmDesiredTargetPrimed
#define lastValidKvmDesiredTarget menuContext.lastValidKvmDesiredTarget
#define paramSlotsPageIndex menuContext.paramSlotsPageIndex
#define paramSlotSelection menuContext.paramSlotSelection

/* ============================================================
 * 跨文件函数原型
 * ============================================================ */
/* menuModel.c */
void menuSyncFromParams(void);   /* 工作副本 ← 当前 visionParams */
void applyVisionLocal(void);     /* 工作副本钳位 → 写回 visionParams → visionParamsApply 热重载 */
void menuBuildPages(void);
void menuSaveSettings(void);     /* applyVisionLocal + visionParamsSave(flash) */
void menuRestoreDefaults(void);  /* visionParamsRestoreDefaults(载默认→apply→擦盘) + 同步工作副本 */
void menuRequestScreenClear(void);
void menuRequestFeedback(uint16_t color);
void menuRequestParamFeedback(uint16_t color, uint8_t action, uint8_t slot);
void menuRequestSaveSettings(void);
void menuRequestRestoreDefaults(void);
void menuObserveKvmDesiredTarget(uint8_t snapshotValid, uint8_t desiredTarget);

/* menuRender.c */
void renderWaitLink(void);
void renderInitFaultSummary(uint8_t failedMask, uint8_t unverifiedMask, uint8_t secondsLeft);
void renderHome(uint8_t visualDue);
void renderThreshEdit(uint8_t visualDue);
void renderPageList(void);
void renderOptionList(uint8_t editing);
void menuRenderResetListSnapshot(void); /* 切状态/清屏复位列表渲染快照 → 下次列表渲染为结构性整页重绘 */

/* menuInput.c */
void clearScreenForState(void);
void handleHomeKeys(void);
void handlePageListKeys(void);
void handleOptionListKeys(void);
void handleEditKeys(void);
void handleThreshEditKeys(void);
void menuParamGlobalReset(void);
void menuParamGlobalPoll(void);
void menuParamGlobalGetUi(menuParamGlobalUiSnapshot *snapshot);

/* 当前菜单分割线/边框颜色(操控权: 被控=绿 未控=红)。render 各页统一调用。 */
uint16_t menuBorderColor(void);

#endif /* _MENU_INTERNAL_H_ */
