#include "menu.h"
#include "menuInternal.h"

#include "commonDef.h"     /* clampf */
#include "visionParams.h"  /* 私有参数仓库 facade + DTO */
#include "configBeaconDetect.h"   /* VISION_CANNY_THRESHOLD_MIN/MAX/GAP + VISION_EXPOSURE_* */
#include "configBeaconTrack.h"    /* VISION_TRACK_* 范围/步长 + 关联 alpha */
#include "configBeaconPlanning.h" /* PLANNING_* 规划运行时默认/约束 + TD/sign/派发 */
#include "configBeaconFusion.h"
#include "core3LinkCore1.h"
#include "core4LinkCore1.h"
#include "core1Loop.h"

/*
 * core1 menuModel.c — 视觉参数模型层: float 工作副本 ↔ visionParams 结构, 分页页表,
 *   热重载(写回 visionParams + visionParamsApply), flash 持久化(经 visionParams)。
 *   不触屏、不读按键。参数覆盖信标视觉(BinaryCC/beacon/track)与规划(planning), 无飞控参数。
 *
 * 工作副本用 float 是为复用 core0 菜单"float* opt[] 指针编辑 + 步进"的通用 EDIT 框架;
 * 应用时钳位 + 转回 visionParams 的定宽类型。
 */

/* BinaryCC 阈值编辑约束(MIN/MAX/GAP)已移至 config/configBeaconDetect.h(VISION_CANNY_THRESHOLD_*)。 */

static float sanitizeMenuFloat(float v, float def, float lo, float hi)
{
    if (v != v || v > 1.0e30f || v < -1.0e30f) v = def;
    return clampf(v, lo, hi);
}

static void clampBorderPairF(float *enter, float *exit, float maxValue)
{
    if ((enter == 0) || (exit == 0)) return;

    if (*enter < 0.5f)
    {
        *enter = 0.0f;
        *exit = 0.0f;
        return;
    }
    *enter = clampf(*enter, 1.0f, maxValue);
    *exit = clampf(*exit, 0.0f, *enter - 1.0f);
}

/* 工作副本 ← 当前 visionParams(定宽→float) */
void menuSyncFromParams(void)
{
    visionParamsStruct candidate;
    visionParamsGetActive(&candidate);
    detectModeF = (float) candidate.detectMode;
    cannyLowF = (float) candidate.cannyLow;
    cannyHighF = (float) candidate.cannyHigh;
    legacyCannyLowF = (float) candidate.legacyCannyLow;
    legacyCannyHighF = (float) candidate.legacyCannyHigh;
    exposureF = (float) candidate.exposure;
    beaconSizeMinF = (float) candidate.beaconSizeMin;
    beaconSizeMaxF = (float) candidate.beaconSizeMax;
    beaconEccMaxF = candidate.beaconEccMax;
    beaconBrightMinF = (float) candidate.beaconBrightnessMin;
    beaconMaxEndpointsF = (float) candidate.beaconMaxEndpoints;
    beaconFillMinF = candidate.beaconFillMin;
    beaconHuMaxF = candidate.beaconHuMax;
    beaconHuAreaMinF = (float) candidate.beaconHuAreaMin;
    trackAssocDistF = candidate.trackMaxAssocDist;
    trackSizeRatioF = candidate.trackSizeRatioMax;
    trackConfirmHitsF = (float) candidate.trackConfirmHits;
    trackDropMissesF = (float) candidate.trackDropMisses;
    trackCoastMissesF = (float) candidate.trackCoastMisses;
    trackPositionAlphaF = candidate.trackPositionAlpha;
    trackSizeAlphaF = candidate.trackSizeAlpha;
    trackAreaVelAlphaF = candidate.trackAreaVelAlpha;
    trackAssocScoreMaxF = candidate.trackAssocScoreMax;
    trackAssocAreaWeightF = candidate.trackAssocAreaWeight;
    trackAssocAreaVelWeightF = candidate.trackAssocAreaVelWeight;
    planningEdgePredictionHoldMsF = (float) candidate.planningEdgePredictionHoldMs;
    c1EdgeBandLeftF = (float) candidate.c1EdgeBandLeft;
    c1EdgeBandRightF = (float) candidate.c1EdgeBandRight;
    c1EdgeBandTopF = (float) candidate.c1EdgeBandTop;
    c1EdgeBandBottomF = (float) candidate.c1EdgeBandBottom;
    observerEdgeBandLeftF = (float) candidate.observerEdgeBandLeft;
    observerEdgeBandRightF = (float) candidate.observerEdgeBandRight;
    observerEdgeBandTopF = (float) candidate.observerEdgeBandTop;
    observerEdgeBandBottomF = (float) candidate.observerEdgeBandBottom;
    c1BorderEnterLeftF = (float) candidate.c1BorderEnterLeft;
    c1BorderExitLeftF = (float) candidate.c1BorderExitLeft;
    c1BorderEnterRightF = (float) candidate.c1BorderEnterRight;
    c1BorderExitRightF = (float) candidate.c1BorderExitRight;
    c1BorderEnterTopF = (float) candidate.c1BorderEnterTop;
    c1BorderExitTopF = (float) candidate.c1BorderExitTop;
    c1BorderEnterBottomF = (float) candidate.c1BorderEnterBottom;
    c1BorderExitBottomF = (float) candidate.c1BorderExitBottom;
    observerBorderEnterLeftF = (float) candidate.observerBorderEnterLeft;
    observerBorderExitLeftF = (float) candidate.observerBorderExitLeft;
    observerBorderEnterRightF = (float) candidate.observerBorderEnterRight;
    observerBorderExitRightF = (float) candidate.observerBorderExitRight;
    observerBorderEnterTopF = (float) candidate.observerBorderEnterTop;
    observerBorderExitTopF = (float) candidate.observerBorderExitTop;
    observerBorderEnterBottomF = (float) candidate.observerBorderEnterBottom;
    observerBorderExitBottomF = (float) candidate.observerBorderExitBottom;
    planningKpVxF = candidate.planningKpVx;
    planningKpVyF = candidate.planningKpVy;
    core3PlanningKpVxF = candidate.core3PlanningKpVx;
    core3PlanningKpVyF = candidate.core3PlanningKpVy;
    core3PlanningKpWzF = candidate.core3PlanningKpWz;
    planningVxMaxF = candidate.planningVxMax;
    planningVyMaxF = candidate.planningVyMax;
    planningWzMaxF = candidate.planningWzMax;
    planningVxSlewPerSF = candidate.planningVxSlewPerS;
    planningVySlewPerSF = candidate.planningVySlewPerS;
    planningWzSlewPerSF = candidate.planningWzSlewPerS;
    planningVxMinF = candidate.planningVxMin;
    planningVyMinF = candidate.planningVyMin;
    planningWzMinF = candidate.planningWzMin;
    planningDeadzoneEnterF = candidate.planningDeadzoneEnterPx;
    planningDeadzoneExitF = candidate.planningDeadzoneExitPx;
    planningCore0PoseMinConfidenceF = candidate.planningCore0PoseMinConfidence;
    c1Core0PoseOffsetXF = candidate.c1Core0PoseOffsetX;
    c1Core0PoseOffsetYF = candidate.c1Core0PoseOffsetY;
    planningCore0PoseHeadingOffsetRadF = candidate.planningCore0PoseHeadingOffsetRad;
    planningCore0PoseHeadingSignF = (float) candidate.planningCore0PoseHeadingSign;
    poseHoldMsF = (float) candidate.poseHoldMs;
    planningVxSignF = (float) candidate.planningVxSign;
    planningVySignF = (float) candidate.planningVySign;
    planningWzSignF = (float) candidate.planningWzSign;
    planningDispatchEnableF = (float) candidate.planningDispatchEnable;
    planningSearchEnableF = (float) candidate.planningSearchEnable;
    planningPlanTimeoutMsF = (float) candidate.planningPlanTimeoutMs;
    planningSearchWzF = candidate.planningSearchWz;
    planningSearchTimeoutMsF = (float) candidate.planningSearchTimeoutMs;
    planningPostTakeoffDelayMsF = (float) candidate.planningPostTakeoffDelayMs;
    planningFirstBeaconForwardSpeedF = candidate.planningFirstBeaconForwardSpeed;
    planningFirstBeaconForwardEnableF =
        (float) candidate.planningFirstBeaconForwardEnable;
    planningTdRvxF = candidate.planningTdRvx;
    planningTdRvyF = candidate.planningTdRvy;
    planningTdRwzF = candidate.planningTdRwz;
    planningTdNF = candidate.planningTdN;
    planningTdVxEnableF = (float) candidate.planningTdVxEnable;
    planningTdVyEnableF = (float) candidate.planningTdVyEnable;
    planningTdWzEnableF = (float) candidate.planningTdWzEnable;
    maxBeaconsF = (float) candidate.maxBeacons;
    core3ObservationTimeoutMsF = (float) candidate.core3ObservationTimeoutMs;
    core3CenterXF = candidate.core3CenterX;
    core3CenterYF = candidate.core3CenterY;
    core3ScaleF = candidate.core3Scale;
    core3MountYawRadF = candidate.core3MountYawRad;
    core3MirrorXF = (float) candidate.core3MirrorX;
    core3ErrorFwdSignF = (float) candidate.core3ErrorFwdSign;
    core3ErrorRightSignF = (float) candidate.core3ErrorRightSign;
    core3Core0PoseOffsetXF = candidate.core3Core0PoseOffsetX;
    core3Core0PoseOffsetYF = candidate.core3Core0PoseOffsetY;
    core3PlanningVxSignF = (float) candidate.core3PlanningVxSign;
    core3PlanningVySignF = (float) candidate.core3PlanningVySign;
    core3PlanningWzSignF = (float) candidate.core3PlanningWzSign;
    c1FreshGateMsF = (float) candidate.c1FreshGateMs;
    c3FreshGateMsF = (float) candidate.c3FreshGateMs;
    c4FreshGateMsF = (float) candidate.c4FreshGateMs;
    c4ObservationTimeoutMsF = (float) candidate.c4ObservationTimeoutMs;
    c4EdgeBandLeftF = (float) candidate.c4EdgeBandLeft;
    c4EdgeBandRightF = (float) candidate.c4EdgeBandRight;
    c4EdgeBandTopF = (float) candidate.c4EdgeBandTop;
    c4EdgeBandBottomF = (float) candidate.c4EdgeBandBottom;
    c4BorderEnterLeftF = (float) candidate.c4BorderEnterLeft;
    c4BorderExitLeftF = (float) candidate.c4BorderExitLeft;
    c4BorderEnterRightF = (float) candidate.c4BorderEnterRight;
    c4BorderExitRightF = (float) candidate.c4BorderExitRight;
    c4BorderEnterTopF = (float) candidate.c4BorderEnterTop;
    c4BorderExitTopF = (float) candidate.c4BorderExitTop;
    c4BorderEnterBottomF = (float) candidate.c4BorderEnterBottom;
    c4BorderExitBottomF = (float) candidate.c4BorderExitBottom;
    core4PlanningKpVxF = candidate.core4PlanningKpVx;
    core4PlanningKpVyF = candidate.core4PlanningKpVy;
    core4PlanningKpWzF = candidate.core4PlanningKpWz;
    core4CenterXF = candidate.core4CenterX;
    core4CenterYF = candidate.core4CenterY;
    core4ScaleF = candidate.core4Scale;
    core4MountYawRadF = candidate.core4MountYawRad;
    core4MirrorXF = (float) candidate.core4MirrorX;
    core4ErrorFwdSignF = (float) candidate.core4ErrorFwdSign;
    core4ErrorRightSignF = (float) candidate.core4ErrorRightSign;
    core4Core0PoseOffsetXF = candidate.core4Core0PoseOffsetX;
    core4Core0PoseOffsetYF = candidate.core4Core0PoseOffsetY;
    core4PlanningVxSignF = (float) candidate.core4PlanningVxSign;
    core4PlanningVySignF = (float) candidate.core4PlanningVySign;
    core4PlanningWzSignF = (float) candidate.core4PlanningWzSign;
}

/* 工作副本钳位 → 写回 visionParams → 热重载到 BinaryCC/track 检测器(立即生效)。 */
void applyVisionLocal(void)
{
    visionParamsStruct candidate;
    visionParamsGetActive(&candidate);
    detectModeF = (detectModeF >= 0.5f) ? (float) VISION_DETECT_MODE_LEGACY_CANNY
                                        : (float) VISION_DETECT_MODE_BINARYCC;

    /* BinaryCC 阈值钳位: MIN/MAX/GAP(low+GAP<=high)。 */
    if (cannyLowF < VISION_CANNY_THRESHOLD_MIN) cannyLowF = VISION_CANNY_THRESHOLD_MIN;
    if (cannyHighF > VISION_CANNY_THRESHOLD_MAX) cannyHighF = VISION_CANNY_THRESHOLD_MAX;
    if (cannyLowF + VISION_CANNY_THRESHOLD_GAP > cannyHighF)
    {
        if (cannyHighF > (VISION_CANNY_THRESHOLD_MIN + VISION_CANNY_THRESHOLD_GAP))
        {
            cannyLowF = cannyHighF - VISION_CANNY_THRESHOLD_GAP;
        }
        else
        {
            cannyLowF = VISION_CANNY_THRESHOLD_MIN;
            cannyHighF = VISION_CANNY_THRESHOLD_MIN + VISION_CANNY_THRESHOLD_GAP;
        }
    }
    if (legacyCannyLowF < VISION_LEGACY_CANNY_THRESHOLD_MIN) legacyCannyLowF = VISION_LEGACY_CANNY_THRESHOLD_MIN;
    if (legacyCannyHighF > VISION_LEGACY_CANNY_THRESHOLD_MAX) legacyCannyHighF = VISION_LEGACY_CANNY_THRESHOLD_MAX;
    if (legacyCannyLowF + VISION_LEGACY_CANNY_THRESHOLD_GAP > legacyCannyHighF)
    {
        if (legacyCannyHighF > (VISION_LEGACY_CANNY_THRESHOLD_MIN + VISION_LEGACY_CANNY_THRESHOLD_GAP))
        {
            legacyCannyLowF = legacyCannyHighF - VISION_LEGACY_CANNY_THRESHOLD_GAP;
        }
        else
        {
            legacyCannyLowF = VISION_LEGACY_CANNY_THRESHOLD_MIN;
            legacyCannyHighF = VISION_LEGACY_CANNY_THRESHOLD_MIN + VISION_LEGACY_CANNY_THRESHOLD_GAP;
        }
    }
    exposureF = clampf(exposureF, (float) VISION_EXPOSURE_MIN, (float) VISION_EXPOSURE_MAX);

    /* beacon 钳位: sizeMin<sizeMax 且都在 uint16; ecc>=1; bright/endpoints 范围。 */
    beaconSizeMinF = clampf(beaconSizeMinF, 1.0f, 59999.0f);
    beaconSizeMaxF = clampf(beaconSizeMaxF, beaconSizeMinF + 1.0f, 60000.0f);
    beaconEccMaxF = clampf(beaconEccMaxF, 0.0f, 20.0f);
    beaconBrightMinF = clampf(beaconBrightMinF, 0.0f, 255.0f);
    beaconMaxEndpointsF = clampf(beaconMaxEndpointsF, 0.0f, 200.0f);
    beaconFillMinF = clampf(beaconFillMinF, 0.0f, 1.0f);
    beaconHuMaxF = clampf(beaconHuMaxF, VISION_BEACON_HU_MAX_MIN, VISION_BEACON_HU_MAX_MAX);
    beaconHuAreaMinF = clampf(beaconHuAreaMinF,
        VISION_BEACON_HU_AREA_MIN_MIN, VISION_BEACON_HU_AREA_MIN_MAX);

    /* track 钳位: assocDist>0; sizeRatio>1; confirm/drop/coast>=1; 关联 alpha 0.01..1。 */
    trackAssocDistF = clampf(trackAssocDistF, 1.0f, 100.0f);
    trackSizeRatioF = clampf(trackSizeRatioF, 1.1f, 10.0f);
    trackConfirmHitsF = clampf(trackConfirmHitsF, 1.0f, 60.0f);
    trackDropMissesF = clampf(trackDropMissesF, 1.0f, 60.0f);
    trackCoastMissesF = clampf(trackCoastMissesF, 1.0f, 60.0f);
    trackPositionAlphaF = clampf(trackPositionAlphaF, VISION_TRACK_ALPHA_MIN, VISION_TRACK_ALPHA_MAX);
    trackSizeAlphaF = clampf(trackSizeAlphaF, VISION_TRACK_ALPHA_MIN, VISION_TRACK_ALPHA_MAX);
    trackAreaVelAlphaF = clampf(trackAreaVelAlphaF, VISION_TRACK_ALPHA_MIN, VISION_TRACK_ALPHA_MAX);
    trackAssocScoreMaxF = clampf(trackAssocScoreMaxF,
        VISION_TRACK_ASSOC_SCORE_MAX_MIN, VISION_TRACK_ASSOC_SCORE_MAX_MAX);
    trackAssocAreaWeightF = clampf(trackAssocAreaWeightF,
        VISION_TRACK_ASSOC_WEIGHT_MIN, VISION_TRACK_ASSOC_WEIGHT_MAX);
    trackAssocAreaVelWeightF = clampf(trackAssocAreaVelWeightF,
        VISION_TRACK_ASSOC_WEIGHT_MIN, VISION_TRACK_ASSOC_WEIGHT_MAX);
    planningEdgePredictionHoldMsF = clampf(planningEdgePredictionHoldMsF,
        VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MIN,
        VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MAX);
    c1EdgeBandLeftF = clampf(c1EdgeBandLeftF, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    c1EdgeBandRightF = clampf(c1EdgeBandRightF, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    c1EdgeBandTopF = clampf(c1EdgeBandTopF, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    c1EdgeBandBottomF = clampf(c1EdgeBandBottomF, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    observerEdgeBandLeftF = clampf(observerEdgeBandLeftF, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    observerEdgeBandRightF = clampf(observerEdgeBandRightF, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    observerEdgeBandTopF = clampf(observerEdgeBandTopF, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    observerEdgeBandBottomF = clampf(observerEdgeBandBottomF, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    clampBorderPairF(&c1BorderEnterLeftF, &c1BorderExitLeftF, (float) VISION_TRACK_BORDER_X_MAX);
    clampBorderPairF(&c1BorderEnterRightF, &c1BorderExitRightF, (float) VISION_TRACK_BORDER_X_MAX);
    clampBorderPairF(&c1BorderEnterTopF, &c1BorderExitTopF, (float) VISION_TRACK_BORDER_Y_MAX);
    clampBorderPairF(&c1BorderEnterBottomF, &c1BorderExitBottomF, (float) VISION_TRACK_BORDER_Y_MAX);
    clampBorderPairF(&observerBorderEnterLeftF, &observerBorderExitLeftF, (float) VISION_TRACK_BORDER_X_MAX);
    clampBorderPairF(&observerBorderEnterRightF, &observerBorderExitRightF, (float) VISION_TRACK_BORDER_X_MAX);
    clampBorderPairF(&observerBorderEnterTopF, &observerBorderExitTopF, (float) VISION_TRACK_BORDER_Y_MAX);
    clampBorderPairF(&observerBorderEnterBottomF, &observerBorderExitBottomF, (float) VISION_TRACK_BORDER_Y_MAX);

    /* planning 钳位：中心/增益/限幅/Min/施密特死区/保持阈值/TD 均为运行时参数。 */
    planningKpVxF = clampf(planningKpVxF, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    planningKpVyF = clampf(planningKpVyF, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    core3PlanningKpVxF = clampf(core3PlanningKpVxF, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    core3PlanningKpVyF = clampf(core3PlanningKpVyF, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    core3PlanningKpWzF = clampf(core3PlanningKpWzF, PLANNING_KP_WZ_MIN, PLANNING_KP_WZ_MAX);
    planningVxMaxF = sanitizeMenuFloat(planningVxMaxF,
        PLANNING_VX_MAX_DEFAULT, PLANNING_V_LINEAR_LIMIT_MIN, PLANNING_V_LINEAR_LIMIT_MAX);
    planningVyMaxF = sanitizeMenuFloat(planningVyMaxF,
        PLANNING_VY_MAX_DEFAULT, PLANNING_V_LINEAR_LIMIT_MIN, PLANNING_V_LINEAR_LIMIT_MAX);
    planningWzMaxF = sanitizeMenuFloat(planningWzMaxF,
        PLANNING_WZ_MAX_DEFAULT, PLANNING_WZ_LIMIT_MIN, PLANNING_WZ_LIMIT_MAX);
    planningVxSlewPerSF = sanitizeMenuFloat(planningVxSlewPerSF,
        PLANNING_VX_SLEW_DEFAULT, PLANNING_SLEW_MIN, PLANNING_SLEW_MAX);
    planningVySlewPerSF = sanitizeMenuFloat(planningVySlewPerSF,
        PLANNING_VY_SLEW_DEFAULT, PLANNING_SLEW_MIN, PLANNING_SLEW_MAX);
    planningWzSlewPerSF = sanitizeMenuFloat(planningWzSlewPerSF,
        PLANNING_WZ_SLEW_DEFAULT, PLANNING_SLEW_MIN, PLANNING_SLEW_MAX);
    planningVxMinF = sanitizeMenuFloat(planningVxMinF, PLANNING_VX_MIN_DEFAULT, 0.0f, planningVxMaxF);
    planningVyMinF = sanitizeMenuFloat(planningVyMinF, PLANNING_VY_MIN_DEFAULT, 0.0f, planningVyMaxF);
    planningWzMinF = sanitizeMenuFloat(planningWzMinF, PLANNING_WZ_MIN_DEFAULT, 0.0f, planningWzMaxF);
    /* deadzone：先钳 enter、后钳 exit（exit 上界依赖已钳位的 enter，exit <= enter - GAP_MIN），顺序不可换。 */
    planningDeadzoneEnterF = clampf(planningDeadzoneEnterF,
        PLANNING_DEADZONE_ENTER_MIN, PLANNING_DEADZONE_ENTER_MAX);
    planningDeadzoneExitF = clampf(planningDeadzoneExitF,
        PLANNING_DEADZONE_EXIT_MIN, planningDeadzoneEnterF - PLANNING_DEADZONE_GAP_MIN);
    planningCore0PoseMinConfidenceF = clampf(planningCore0PoseMinConfidenceF,
        PLANNING_CORE0_POSE_MIN_CONF_MIN, PLANNING_CORE0_POSE_MIN_CONF_MAX);
    c1Core0PoseOffsetXF = clampf(c1Core0PoseOffsetXF,
        PLANNING_CORE0_POSE_OFFSET_X_MIN, PLANNING_CORE0_POSE_OFFSET_X_MAX);
    c1Core0PoseOffsetYF = clampf(c1Core0PoseOffsetYF,
        PLANNING_CORE0_POSE_OFFSET_Y_MIN, PLANNING_CORE0_POSE_OFFSET_Y_MAX);
    planningCore0PoseHeadingOffsetRadF = clampf(planningCore0PoseHeadingOffsetRadF,
        PLANNING_CORE0_POSE_HEADING_OFFSET_MIN, PLANNING_CORE0_POSE_HEADING_OFFSET_MAX);
    planningCore0PoseHeadingSignF = (planningCore0PoseHeadingSignF >= 0.0f) ? 1.0f : -1.0f;
    poseHoldMsF = clampf(poseHoldMsF,
        PLANNING_CORE0_POSE_HOLD_MS_MIN, PLANNING_CORE0_POSE_HOLD_MS_MAX);
    /* 离散 sign 归一化 -1/+1（step 2 翻转）；派发开关归一化 0/1；派发超时/TD 钳到范围。 */
    planningVxSignF = (planningVxSignF >= 0.0f) ? 1.0f : -1.0f;
    planningVySignF = (planningVySignF >= 0.0f) ? 1.0f : -1.0f;
    planningWzSignF = (planningWzSignF >= 0.0f) ? 1.0f : -1.0f;
    planningDispatchEnableF = (planningDispatchEnableF >= 0.5f) ? 1.0f : 0.0f;
    planningSearchEnableF = (planningSearchEnableF >= 0.5f) ? 1.0f : 0.0f;
    planningPlanTimeoutMsF = clampf(planningPlanTimeoutMsF,
        PLANNING_PLAN_TIMEOUT_MS_MIN, PLANNING_PLAN_TIMEOUT_MS_MAX);
    planningSearchWzF = sanitizeMenuFloat(planningSearchWzF,
        PLANNING_SEARCH_WZ_DEFAULT, PLANNING_SEARCH_WZ_MIN, PLANNING_SEARCH_WZ_MAX);
    planningSearchTimeoutMsF = clampf(planningSearchTimeoutMsF,
        PLANNING_SEARCH_TIMEOUT_MS_MIN, PLANNING_SEARCH_TIMEOUT_MS_MAX);
    planningPostTakeoffDelayMsF = sanitizeMenuFloat(
        planningPostTakeoffDelayMsF,
        (float) PLANNING_POST_TAKEOFF_DELAY_MS_DEFAULT,
        PLANNING_POST_TAKEOFF_DELAY_MS_MIN,
        PLANNING_POST_TAKEOFF_DELAY_MS_MAX);
    planningFirstBeaconForwardSpeedF = sanitizeMenuFloat(
        planningFirstBeaconForwardSpeedF,
        PLANNING_FIRST_BEACON_FORWARD_SPEED_DEFAULT,
        PLANNING_FIRST_BEACON_FORWARD_SPEED_MIN, planningVxMaxF);
    planningFirstBeaconForwardEnableF =
        (planningFirstBeaconForwardEnableF >= 0.5f) ? 1.0f : 0.0f;
    planningTdRvxF = clampf(planningTdRvxF, PLANNING_TD_R_MIN, PLANNING_TD_R_MAX);
    planningTdRvyF = clampf(planningTdRvyF, PLANNING_TD_R_MIN, PLANNING_TD_R_MAX);
    planningTdRwzF = clampf(planningTdRwzF, PLANNING_TD_R_MIN, PLANNING_TD_R_MAX);
    planningTdNF = clampf(planningTdNF, PLANNING_TD_N_MIN, PLANNING_TD_N_MAX);
    planningTdVxEnableF = (planningTdVxEnableF >= 0.5f) ? 1.0f : 0.0f;
    planningTdVyEnableF = (planningTdVyEnableF >= 0.5f) ? 1.0f : 0.0f;
    planningTdWzEnableF = (planningTdWzEnableF >= 0.5f) ? 1.0f : 0.0f;
    maxBeaconsF = clampf(maxBeaconsF,
        (float) BEACON_MAX_BEACONS_MIN, (float) BEACON_MAX_BEACONS_MAX);
    core3ObservationTimeoutMsF = clampf(core3ObservationTimeoutMsF,
        (float) CORE3_OBSERVATION_TIMEOUT_MS_MIN,
        (float) CORE3_OBSERVATION_TIMEOUT_MS_MAX);
    core3CenterXF = sanitizeMenuFloat(core3CenterXF,
        CORE3_CALIBRATION_CENTER_X_DEFAULT,
        CORE3_CALIBRATION_CENTER_X_MIN, CORE3_CALIBRATION_CENTER_X_MAX);
    core3CenterYF = sanitizeMenuFloat(core3CenterYF,
        CORE3_CALIBRATION_CENTER_Y_DEFAULT,
        CORE3_CALIBRATION_CENTER_Y_MIN, CORE3_CALIBRATION_CENTER_Y_MAX);
    core3ScaleF = sanitizeMenuFloat(core3ScaleF,
        CORE3_CALIBRATION_SCALE_DEFAULT,
        CORE3_CALIBRATION_SCALE_MIN, CORE3_CALIBRATION_SCALE_MAX);
    core3MountYawRadF = sanitizeMenuFloat(core3MountYawRadF,
        CORE3_CALIBRATION_YAW_RAD_DEFAULT,
        CORE3_CALIBRATION_YAW_RAD_MIN, CORE3_CALIBRATION_YAW_RAD_MAX);
    core3MirrorXF = (core3MirrorXF >= 0.5f) ? 1.0f : 0.0f;
    core3ErrorFwdSignF = (core3ErrorFwdSignF >= 0.0f) ? 1.0f : -1.0f;
    core3ErrorRightSignF = (core3ErrorRightSignF >= 0.0f) ? 1.0f : -1.0f;
    core3Core0PoseOffsetXF = sanitizeMenuFloat(core3Core0PoseOffsetXF,
        CORE3_CORE0_POSE_OFFSET_X_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_X_MIN, PLANNING_CORE0_POSE_OFFSET_X_MAX);
    core3Core0PoseOffsetYF = sanitizeMenuFloat(core3Core0PoseOffsetYF,
        CORE3_CORE0_POSE_OFFSET_Y_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_Y_MIN, PLANNING_CORE0_POSE_OFFSET_Y_MAX);
    core3PlanningVxSignF = (core3PlanningVxSignF >= 0.0f) ? 1.0f : -1.0f;
    core3PlanningVySignF = (core3PlanningVySignF >= 0.0f) ? 1.0f : -1.0f;
    core3PlanningWzSignF = (core3PlanningWzSignF >= 0.0f) ? 1.0f : -1.0f;
    c1FreshGateMsF = clampf(c1FreshGateMsF,
        (float) SOURCE_FRESH_GATE_MS_MIN, (float) SOURCE_FRESH_GATE_MS_MAX);
    c3FreshGateMsF = clampf(c3FreshGateMsF,
        (float) SOURCE_FRESH_GATE_MS_MIN, (float) SOURCE_FRESH_GATE_MS_MAX);
    c4FreshGateMsF = clampf(c4FreshGateMsF,
        (float) SOURCE_FRESH_GATE_MS_MIN, (float) SOURCE_FRESH_GATE_MS_MAX);
    c4ObservationTimeoutMsF = clampf(c4ObservationTimeoutMsF,
        (float) CORE4_OBSERVATION_TIMEOUT_MS_MIN,
        (float) CORE4_OBSERVATION_TIMEOUT_MS_MAX);
    c4EdgeBandLeftF = clampf(c4EdgeBandLeftF, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    c4EdgeBandRightF = clampf(c4EdgeBandRightF, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    c4EdgeBandTopF = clampf(c4EdgeBandTopF, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    c4EdgeBandBottomF = clampf(c4EdgeBandBottomF, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    clampBorderPairF(&c4BorderEnterLeftF, &c4BorderExitLeftF, (float) VISION_TRACK_BORDER_X_MAX);
    clampBorderPairF(&c4BorderEnterRightF, &c4BorderExitRightF, (float) VISION_TRACK_BORDER_X_MAX);
    clampBorderPairF(&c4BorderEnterTopF, &c4BorderExitTopF, (float) VISION_TRACK_BORDER_Y_MAX);
    clampBorderPairF(&c4BorderEnterBottomF, &c4BorderExitBottomF, (float) VISION_TRACK_BORDER_Y_MAX);
    core4PlanningKpVxF = clampf(core4PlanningKpVxF, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    core4PlanningKpVyF = clampf(core4PlanningKpVyF, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    core4PlanningKpWzF = clampf(core4PlanningKpWzF, PLANNING_KP_WZ_MIN, PLANNING_KP_WZ_MAX);
    core4CenterXF = sanitizeMenuFloat(core4CenterXF, CORE4_CALIBRATION_CENTER_X_DEFAULT,
        CORE3_CALIBRATION_CENTER_X_MIN, CORE3_CALIBRATION_CENTER_X_MAX);
    core4CenterYF = sanitizeMenuFloat(core4CenterYF, CORE4_CALIBRATION_CENTER_Y_DEFAULT,
        CORE3_CALIBRATION_CENTER_Y_MIN, CORE3_CALIBRATION_CENTER_Y_MAX);
    core4ScaleF = sanitizeMenuFloat(core4ScaleF, CORE4_CALIBRATION_SCALE_DEFAULT,
        CORE3_CALIBRATION_SCALE_MIN, CORE3_CALIBRATION_SCALE_MAX);
    core4MountYawRadF = sanitizeMenuFloat(core4MountYawRadF,
        CORE4_CALIBRATION_YAW_RAD_DEFAULT,
        CORE3_CALIBRATION_YAW_RAD_MIN, CORE3_CALIBRATION_YAW_RAD_MAX);
    core4MirrorXF = (core4MirrorXF >= 0.5f) ? 1.0f : 0.0f;
    core4ErrorFwdSignF = (core4ErrorFwdSignF >= 0.0f) ? 1.0f : -1.0f;
    core4ErrorRightSignF = (core4ErrorRightSignF >= 0.0f) ? 1.0f : -1.0f;
    core4Core0PoseOffsetXF = clampf(core4Core0PoseOffsetXF,
        PLANNING_CORE0_POSE_OFFSET_X_MIN, PLANNING_CORE0_POSE_OFFSET_X_MAX);
    core4Core0PoseOffsetYF = clampf(core4Core0PoseOffsetYF,
        PLANNING_CORE0_POSE_OFFSET_Y_MIN, PLANNING_CORE0_POSE_OFFSET_Y_MAX);
    core4PlanningVxSignF = (core4PlanningVxSignF >= 0.0f) ? 1.0f : -1.0f;
    core4PlanningVySignF = (core4PlanningVySignF >= 0.0f) ? 1.0f : -1.0f;
    core4PlanningWzSignF = (core4PlanningWzSignF >= 0.0f) ? 1.0f : -1.0f;

    /* 写回 visionParams(float→定宽, +0.5f 四舍五入) */
    candidate.detectMode = (uint8_t) detectModeF;
    candidate.cannyLow = (uint16_t) (cannyLowF + 0.5f);
    candidate.cannyHigh = (uint16_t) (cannyHighF + 0.5f);
    candidate.legacyCannyLow = (uint16_t) (legacyCannyLowF + 0.5f);
    candidate.legacyCannyHigh = (uint16_t) (legacyCannyHighF + 0.5f);
    candidate.exposure = (uint16_t) (exposureF + 0.5f);
    candidate.beaconSizeMin = (uint16_t) (beaconSizeMinF + 0.5f);
    candidate.beaconSizeMax = (uint16_t) (beaconSizeMaxF + 0.5f);
    candidate.beaconEccMax = beaconEccMaxF;
    candidate.beaconBrightnessMin = (uint8_t) (beaconBrightMinF + 0.5f);
    candidate.beaconMaxEndpoints = (uint16_t) (beaconMaxEndpointsF + 0.5f);
    candidate.beaconFillMin = beaconFillMinF;
    candidate.beaconHuMax = beaconHuMaxF;
    candidate.beaconHuAreaMin = (uint16_t) (beaconHuAreaMinF + 0.5f);
    candidate.trackMaxAssocDist = trackAssocDistF;
    candidate.trackSizeRatioMax = trackSizeRatioF;
    candidate.trackConfirmHits = (uint16_t) (trackConfirmHitsF + 0.5f);
    candidate.trackDropMisses = (uint16_t) (trackDropMissesF + 0.5f);
    candidate.trackCoastMisses = (uint16_t) (trackCoastMissesF + 0.5f);
    candidate.trackPositionAlpha = trackPositionAlphaF;
    candidate.trackSizeAlpha = trackSizeAlphaF;
    candidate.trackAreaVelAlpha = trackAreaVelAlphaF;
    candidate.trackAssocScoreMax = trackAssocScoreMaxF;
    candidate.trackAssocAreaWeight = trackAssocAreaWeightF;
    candidate.trackAssocAreaVelWeight = trackAssocAreaVelWeightF;
    candidate.planningEdgePredictionHoldMs = (uint16_t) (planningEdgePredictionHoldMsF + 0.5f);
    candidate.c1EdgeBandLeft = (uint8_t) (c1EdgeBandLeftF + 0.5f);
    candidate.c1EdgeBandRight = (uint8_t) (c1EdgeBandRightF + 0.5f);
    candidate.c1EdgeBandTop = (uint8_t) (c1EdgeBandTopF + 0.5f);
    candidate.c1EdgeBandBottom = (uint8_t) (c1EdgeBandBottomF + 0.5f);
    candidate.observerEdgeBandLeft = (uint8_t) (observerEdgeBandLeftF + 0.5f);
    candidate.observerEdgeBandRight = (uint8_t) (observerEdgeBandRightF + 0.5f);
    candidate.observerEdgeBandTop = (uint8_t) (observerEdgeBandTopF + 0.5f);
    candidate.observerEdgeBandBottom = (uint8_t) (observerEdgeBandBottomF + 0.5f);
    candidate.c1BorderEnterLeft = (uint8_t) (c1BorderEnterLeftF + 0.5f);
    candidate.c1BorderExitLeft = (uint8_t) (c1BorderExitLeftF + 0.5f);
    candidate.c1BorderEnterRight = (uint8_t) (c1BorderEnterRightF + 0.5f);
    candidate.c1BorderExitRight = (uint8_t) (c1BorderExitRightF + 0.5f);
    candidate.c1BorderEnterTop = (uint8_t) (c1BorderEnterTopF + 0.5f);
    candidate.c1BorderExitTop = (uint8_t) (c1BorderExitTopF + 0.5f);
    candidate.c1BorderEnterBottom = (uint8_t) (c1BorderEnterBottomF + 0.5f);
    candidate.c1BorderExitBottom = (uint8_t) (c1BorderExitBottomF + 0.5f);
    candidate.observerBorderEnterLeft = (uint8_t) (observerBorderEnterLeftF + 0.5f);
    candidate.observerBorderExitLeft = (uint8_t) (observerBorderExitLeftF + 0.5f);
    candidate.observerBorderEnterRight = (uint8_t) (observerBorderEnterRightF + 0.5f);
    candidate.observerBorderExitRight = (uint8_t) (observerBorderExitRightF + 0.5f);
    candidate.observerBorderEnterTop = (uint8_t) (observerBorderEnterTopF + 0.5f);
    candidate.observerBorderExitTop = (uint8_t) (observerBorderExitTopF + 0.5f);
    candidate.observerBorderEnterBottom = (uint8_t) (observerBorderEnterBottomF + 0.5f);
    candidate.observerBorderExitBottom = (uint8_t) (observerBorderExitBottomF + 0.5f);
    candidate.planningKpVx = planningKpVxF;
    candidate.planningKpVy = planningKpVyF;
    candidate.core3PlanningKpVx = core3PlanningKpVxF;
    candidate.core3PlanningKpVy = core3PlanningKpVyF;
    candidate.core3PlanningKpWz = core3PlanningKpWzF;
    candidate.planningVxMax = planningVxMaxF;
    candidate.planningVyMax = planningVyMaxF;
    candidate.planningWzMax = planningWzMaxF;
    candidate.planningVxSlewPerS = planningVxSlewPerSF;
    candidate.planningVySlewPerS = planningVySlewPerSF;
    candidate.planningWzSlewPerS = planningWzSlewPerSF;
    candidate.planningVxMin = planningVxMinF;
    candidate.planningVyMin = planningVyMinF;
    candidate.planningWzMin = planningWzMinF;
    candidate.planningDeadzoneEnterPx = planningDeadzoneEnterF;
    candidate.planningDeadzoneExitPx = planningDeadzoneExitF;
    candidate.planningCore0PoseMinConfidence = planningCore0PoseMinConfidenceF;
    candidate.c1Core0PoseOffsetX = c1Core0PoseOffsetXF;
    candidate.c1Core0PoseOffsetY = c1Core0PoseOffsetYF;
    candidate.planningCore0PoseHeadingOffsetRad = planningCore0PoseHeadingOffsetRadF;
    candidate.planningCore0PoseHeadingSign = (int8_t) planningCore0PoseHeadingSignF;
    candidate.poseHoldMs = (uint16_t) (poseHoldMsF + 0.5f);
    candidate.planningVxSign = (int8_t) planningVxSignF;
    candidate.planningVySign = (int8_t) planningVySignF;
    candidate.planningWzSign = (int8_t) planningWzSignF;
    candidate.planningDispatchEnable = (uint8_t) planningDispatchEnableF;
    candidate.planningSearchEnable = (uint8_t) planningSearchEnableF;
    candidate.planningPlanTimeoutMs = (uint16_t) (planningPlanTimeoutMsF + 0.5f);
    candidate.planningSearchWz = planningSearchWzF;
    candidate.planningSearchTimeoutMs = (uint16_t) (planningSearchTimeoutMsF + 0.5f);
    candidate.planningPostTakeoffDelayMs =
        (uint16_t) (planningPostTakeoffDelayMsF + 0.5f);
    candidate.planningFirstBeaconForwardSpeed =
        planningFirstBeaconForwardSpeedF;
    candidate.planningFirstBeaconForwardEnable =
        (uint8_t) planningFirstBeaconForwardEnableF;
    candidate.planningTdRvx = planningTdRvxF;
    candidate.planningTdRvy = planningTdRvyF;
    candidate.planningTdRwz = planningTdRwzF;
    candidate.planningTdN = planningTdNF;
    candidate.planningTdVxEnable = (uint8_t) planningTdVxEnableF;
    candidate.planningTdVyEnable = (uint8_t) planningTdVyEnableF;
    candidate.planningTdWzEnable = (uint8_t) planningTdWzEnableF;
    candidate.maxBeacons = (uint8_t) (maxBeaconsF + 0.5f);
    candidate.core3ObservationTimeoutMs = (uint16_t) (core3ObservationTimeoutMsF + 0.5f);
    candidate.core3CenterX = core3CenterXF;
    candidate.core3CenterY = core3CenterYF;
    candidate.core3Scale = core3ScaleF;
    candidate.core3MountYawRad = core3MountYawRadF;
    candidate.core3MirrorX = (uint8_t) core3MirrorXF;
    candidate.core3ErrorFwdSign = (int8_t) core3ErrorFwdSignF;
    candidate.core3ErrorRightSign = (int8_t) core3ErrorRightSignF;
    candidate.core3Core0PoseOffsetX = core3Core0PoseOffsetXF;
    candidate.core3Core0PoseOffsetY = core3Core0PoseOffsetYF;
    candidate.core3PlanningVxSign = (int8_t) core3PlanningVxSignF;
    candidate.core3PlanningVySign = (int8_t) core3PlanningVySignF;
    candidate.core3PlanningWzSign = (int8_t) core3PlanningWzSignF;
    candidate.c1FreshGateMs = (uint16_t) (c1FreshGateMsF + 0.5f);
    candidate.c3FreshGateMs = (uint16_t) (c3FreshGateMsF + 0.5f);
    candidate.c4FreshGateMs = (uint16_t) (c4FreshGateMsF + 0.5f);
    candidate.c4ObservationTimeoutMs = (uint16_t) (c4ObservationTimeoutMsF + 0.5f);
    candidate.c4EdgeBandLeft = (uint8_t) (c4EdgeBandLeftF + 0.5f);
    candidate.c4EdgeBandRight = (uint8_t) (c4EdgeBandRightF + 0.5f);
    candidate.c4EdgeBandTop = (uint8_t) (c4EdgeBandTopF + 0.5f);
    candidate.c4EdgeBandBottom = (uint8_t) (c4EdgeBandBottomF + 0.5f);
    candidate.c4BorderEnterLeft = (uint8_t) (c4BorderEnterLeftF + 0.5f);
    candidate.c4BorderExitLeft = (uint8_t) (c4BorderExitLeftF + 0.5f);
    candidate.c4BorderEnterRight = (uint8_t) (c4BorderEnterRightF + 0.5f);
    candidate.c4BorderExitRight = (uint8_t) (c4BorderExitRightF + 0.5f);
    candidate.c4BorderEnterTop = (uint8_t) (c4BorderEnterTopF + 0.5f);
    candidate.c4BorderExitTop = (uint8_t) (c4BorderExitTopF + 0.5f);
    candidate.c4BorderEnterBottom = (uint8_t) (c4BorderEnterBottomF + 0.5f);
    candidate.c4BorderExitBottom = (uint8_t) (c4BorderExitBottomF + 0.5f);
    candidate.core4PlanningKpVx = core4PlanningKpVxF;
    candidate.core4PlanningKpVy = core4PlanningKpVyF;
    candidate.core4PlanningKpWz = core4PlanningKpWzF;
    candidate.core4CenterX = core4CenterXF;
    candidate.core4CenterY = core4CenterYF;
    candidate.core4Scale = core4ScaleF;
    candidate.core4MountYawRad = core4MountYawRadF;
    candidate.core4MirrorX = (uint8_t) core4MirrorXF;
    candidate.core4ErrorFwdSign = (int8_t) core4ErrorFwdSignF;
    candidate.core4ErrorRightSign = (int8_t) core4ErrorRightSignF;
    candidate.core4Core0PoseOffsetX = core4Core0PoseOffsetXF;
    candidate.core4Core0PoseOffsetY = core4Core0PoseOffsetYF;
    candidate.core4PlanningVxSign = (int8_t) core4PlanningVxSignF;
    candidate.core4PlanningVySign = (int8_t) core4PlanningVySignF;
    candidate.core4PlanningWzSign = (int8_t) core4PlanningWzSignF;

    (void) visionParamsCommit(&candidate); /* 单次提交并热重载全部 owner */
}

/* 保存: 钳位应用 + 落 flash。 */
void menuSaveSettings(void)
{
    applyVisionLocal();
    core3LinkCore1SyncDesiredIdentity();
    core4LinkCore1SyncDesiredIdentity();
    visionParamsSave();
}

/* 恢复默认: visionParams 次序(载默认→apply→擦盘, 擦后立即按默认运行) + 同步工作副本。 */
void menuRestoreDefaults(void)
{
    visionParamsRestoreDefaults();
    menuSyncFromParams();
}

/* ============================================================
 * 分页页表(信标视觉 + 规划参数)
 * ============================================================ */
static menuPageStruct* addPage(const char* name)
{
    menuPageStruct* pg;
    if (menuPageCount >= MENU_MAX_PAGES) return 0;
    pg = &menuPages[menuPageCount];
    pg->name = name;
    pg->optionCount = 0u;
    menuPageCount++;
    return pg;
}

static void addPageOption(menuPageStruct* pg, uint8_t* index, const char* name,
    float* value, float stepShort, float stepLong)
{
    uint8_t i = *index;
    pg->optName[i] = name;
    pg->opt[i] = value;
    pg->stepS[i] = stepShort;
    pg->stepL[i] = stepLong;
    pg->decimals[i] = 0u;
    *index = (uint8_t) (i + 1u);
}

static void addPageOptionDecimal(menuPageStruct* pg, uint8_t* index, const char* name,
    float* value, float stepShort, float stepLong, uint8_t decimals)
{
    uint8_t i = *index;
    pg->optName[i] = name;
    pg->opt[i] = value;
    pg->stepS[i] = stepShort;
    pg->stepL[i] = stepLong;
    pg->decimals[i] = decimals;
    *index = (uint8_t) (i + 1u);
}

void menuBuildPages(void)
{
    menuPageCount = 0u;

    /* 页1: DetectMode + Threshold + Camera */
    {
        menuPageStruct* pg = addPage("Bin/Cam");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "Mode", &detectModeF, 1.0f, 1.0f);
        addPageOption(pg, &i, "Bin Low", &cannyLowF, VISION_CANNY_STEP_SHORT, VISION_CANNY_STEP_LONG);
        addPageOption(pg, &i, "Bin High", &cannyHighF, VISION_CANNY_STEP_SHORT, VISION_CANNY_STEP_LONG);
        addPageOption(pg, &i, "Can Low", &legacyCannyLowF, VISION_CANNY_STEP_SHORT, VISION_CANNY_STEP_LONG);
        addPageOption(pg, &i, "Can High", &legacyCannyHighF, VISION_CANNY_STEP_SHORT, VISION_CANNY_STEP_LONG);
        addPageOption(pg, &i, "Exposure", &exposureF, VISION_EXPOSURE_STEP_SHORT, VISION_EXPOSURE_STEP_LONG);
        pg->optionCount = i;
    }

    /* 页2: BeaconCC 检测 */
    {
        menuPageStruct* pg = addPage("Beacon");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "SizeMin", &beaconSizeMinF, 1.0f, 10.0f);
        addPageOption(pg, &i, "SizeMax", &beaconSizeMaxF, 10.0f, 100.0f);
        addPageOption(pg, &i, "EccMax", &beaconEccMaxF, 0.1f, 1.0f);
        addPageOption(pg, &i, "BrightMin", &beaconBrightMinF, 1.0f, 10.0f);
        addPageOption(pg, &i, "MaxEndpt", &beaconMaxEndpointsF, 1.0f, 5.0f);
        addPageOptionDecimal(pg, &i, "FillMin", &beaconFillMinF, 0.01f, 0.10f, 2u);
        addPageOptionDecimal(pg, &i, "HuMax", &beaconHuMaxF, VISION_BEACON_HU_MAX_STEP_SHORT, VISION_BEACON_HU_MAX_STEP_LONG, 1u);
        addPageOption(pg, &i, "HuAreaMin", &beaconHuAreaMinF, VISION_BEACON_HU_AREA_MIN_STEP_SHORT, VISION_BEACON_HU_AREA_MIN_STEP_LONG);
        pg->optionCount = i;
    }

    /* 页3: Track 跟踪 */
    {
        menuPageStruct* pg = addPage("Track");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "AssocDist", &trackAssocDistF, 0.5f, 2.0f);
        addPageOption(pg, &i, "SizeRatio", &trackSizeRatioF, 0.1f, 0.5f);
        addPageOption(pg, &i, "ConfirmHit", &trackConfirmHitsF, 1.0f, 2.0f);
        addPageOption(pg, &i, "DropMiss", &trackDropMissesF, 1.0f, 2.0f);
        addPageOption(pg, &i, "CoastMiss", &trackCoastMissesF, 1.0f, 2.0f);
        addPageOptionDecimal(pg, &i, "PosAlpha", &trackPositionAlphaF, VISION_TRACK_ALPHA_STEP_SHORT, VISION_TRACK_ALPHA_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "SizeAlpha", &trackSizeAlphaF, VISION_TRACK_ALPHA_STEP_SHORT, VISION_TRACK_ALPHA_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "AreaVelA", &trackAreaVelAlphaF, VISION_TRACK_ALPHA_STEP_SHORT, VISION_TRACK_ALPHA_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "AssocScr", &trackAssocScoreMaxF, VISION_TRACK_ASSOC_SCORE_MAX_STEP_SHORT, VISION_TRACK_ASSOC_SCORE_MAX_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "AreaW", &trackAssocAreaWeightF, VISION_TRACK_ASSOC_WEIGHT_STEP_SHORT, VISION_TRACK_ASSOC_WEIGHT_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "AreaVelW", &trackAssocAreaVelWeightF, VISION_TRACK_ASSOC_WEIGHT_STEP_SHORT, VISION_TRACK_ASSOC_WEIGHT_STEP_LONG, 2u);
        addPageOption(pg, &i, "EdgeHoldMs", &planningEdgePredictionHoldMsF,
            VISION_TRACK_EDGE_PREDICTION_HOLD_STEP_SHORT,
            VISION_TRACK_EDGE_PREDICTION_HOLD_STEP_LONG);
        pg->optionCount = i;
    }

    /* Core1 独立四边发布边界施密特门。 */
    {
        menuPageStruct* pg = addPage("C1 Border");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "LIn", &c1BorderEnterLeftF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "LOut", &c1BorderExitLeftF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "RIn", &c1BorderEnterRightF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "ROut", &c1BorderExitRightF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "TIn", &c1BorderEnterTopF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "TOut", &c1BorderExitTopF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BIn", &c1BorderEnterBottomF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BOut", &c1BorderExitBottomF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BandL", &c1EdgeBandLeftF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandR", &c1EdgeBandRightF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandT", &c1EdgeBandTopF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandB", &c1EdgeBandBottomF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        pg->optionCount = i;
    }

    /* Core3 独立四边发布边界施密特门，经 Core1 专线同步。 */
    {
        menuPageStruct* pg = addPage("C3 Border");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "LIn", &observerBorderEnterLeftF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "LOut", &observerBorderExitLeftF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "RIn", &observerBorderEnterRightF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "ROut", &observerBorderExitRightF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "TIn", &observerBorderEnterTopF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "TOut", &observerBorderExitTopF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BIn", &observerBorderEnterBottomF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BOut", &observerBorderExitBottomF,
            VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BandL", &observerEdgeBandLeftF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandR", &observerEdgeBandRightF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandT", &observerEdgeBandTopF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandB", &observerEdgeBandBottomF,
            VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        pg->optionCount = i;
    }

    /* Core4 独立四边发布边界与 EdgeBand，经独立 endpoint 同步。 */
    {
        menuPageStruct* pg = addPage("C4 Border");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "LIn", &c4BorderEnterLeftF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "LOut", &c4BorderExitLeftF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "RIn", &c4BorderEnterRightF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "ROut", &c4BorderExitRightF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "TIn", &c4BorderEnterTopF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "TOut", &c4BorderExitTopF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BIn", &c4BorderEnterBottomF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BOut", &c4BorderExitBottomF, VISION_TRACK_BORDER_STEP_SHORT, VISION_TRACK_BORDER_STEP_LONG);
        addPageOption(pg, &i, "BandL", &c4EdgeBandLeftF, VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandR", &c4EdgeBandRightF, VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandT", &c4EdgeBandTopF, VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        addPageOption(pg, &i, "BandB", &c4EdgeBandBottomF, VISION_TRACK_EDGE_BAND_STEP_SHORT, VISION_TRACK_EDGE_BAND_STEP_LONG);
        pg->optionCount = i;
    }

    /* 三来源 TRACK 只编辑平移增益；旋转只由 SEARCH 产生。 */
    {
        menuPageStruct* pg = addPage("C1 Gain");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOptionDecimal(pg, &i, "KpVx", &planningKpVxF, PLANNING_KP_VX_STEP_SHORT, PLANNING_KP_VX_STEP_LONG, 3u);
        addPageOptionDecimal(pg, &i, "KpVy", &planningKpVyF, PLANNING_KP_VY_STEP_SHORT, PLANNING_KP_VY_STEP_LONG, 3u);
        pg->optionCount = i;
    }

    {
        menuPageStruct* pg = addPage("C3 Gain");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOptionDecimal(pg, &i, "KpVx", &core3PlanningKpVxF, PLANNING_KP_VX_STEP_SHORT, PLANNING_KP_VX_STEP_LONG, 3u);
        addPageOptionDecimal(pg, &i, "KpVy", &core3PlanningKpVyF, PLANNING_KP_VY_STEP_SHORT, PLANNING_KP_VY_STEP_LONG, 3u);
        addPageOptionDecimal(pg, &i, "KpWz", &core3PlanningKpWzF, PLANNING_KP_WZ_STEP_SHORT, PLANNING_KP_WZ_STEP_LONG, 3u);
        addPageOption(pg, &i, "SignWz", &core3PlanningWzSignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        pg->optionCount = i;
    }

    {
        menuPageStruct* pg = addPage("C4 Gain");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOptionDecimal(pg, &i, "KpVx", &core4PlanningKpVxF, PLANNING_KP_VX_STEP_SHORT, PLANNING_KP_VX_STEP_LONG, 3u);
        addPageOptionDecimal(pg, &i, "KpVy", &core4PlanningKpVyF, PLANNING_KP_VY_STEP_SHORT, PLANNING_KP_VY_STEP_LONG, 3u);
        addPageOptionDecimal(pg, &i, "KpWz", &core4PlanningKpWzF, PLANNING_KP_WZ_STEP_SHORT, PLANNING_KP_WZ_STEP_LONG, 3u);
        addPageOption(pg, &i, "SignWz", &core4PlanningWzSignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        pg->optionCount = i;
    }

    /* Plan Limit：Max对齐Core2接收上限，Min是可选TD之后的最终非零下发约束。 */
    {
        menuPageStruct* pg = addPage("Plan Limit");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOptionDecimal(pg, &i, "VxMax", &planningVxMaxF, PLANNING_V_LIMIT_STEP_SHORT, PLANNING_V_LIMIT_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "VyMax", &planningVyMaxF, PLANNING_V_LIMIT_STEP_SHORT, PLANNING_V_LIMIT_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "WzMax", &planningWzMaxF, PLANNING_WZ_LIMIT_STEP_SHORT, PLANNING_WZ_LIMIT_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "VxMin", &planningVxMinF, PLANNING_V_MIN_STEP_SHORT, PLANNING_V_MIN_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "VyMin", &planningVyMinF, PLANNING_V_MIN_STEP_SHORT, PLANNING_V_MIN_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "WzMin", &planningWzMinF, PLANNING_WZ_MIN_STEP_SHORT, PLANNING_WZ_MIN_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "VxSlew", &planningVxSlewPerSF, PLANNING_SLEW_STEP_SHORT, PLANNING_SLEW_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "VySlew", &planningVySlewPerSF, PLANNING_SLEW_STEP_SHORT, PLANNING_SLEW_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "WzSlew", &planningWzSlewPerSF, PLANNING_SLEW_STEP_SHORT, PLANNING_SLEW_STEP_LONG, 1u);
        pg->optionCount = i;
    }

    /* Plan Shape：固定中心已删除，仅保留共享输出形状参数。 */
    {
        menuPageStruct* pg = addPage("Plan Shape");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOptionDecimal(pg, &i, "DZ Enter", &planningDeadzoneEnterF, PLANNING_DEADZONE_STEP_SHORT, PLANNING_DEADZONE_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "DZ Exit", &planningDeadzoneExitF, PLANNING_DEADZONE_STEP_SHORT, PLANNING_DEADZONE_STEP_LONG, 1u);
        pg->optionCount = i;
    }

    /* Plan Pose：三来源中心永久由 Core0RawPose + 各自 offset 得到。 */
    {
        menuPageStruct* pg = addPage("Plan Pose");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOptionDecimal(pg, &i, "HeadConf", &planningCore0PoseMinConfidenceF, PLANNING_CORE0_POSE_CONF_STEP_SHORT, PLANNING_CORE0_POSE_CONF_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "C1 PoseX", &c1Core0PoseOffsetXF, PLANNING_CORE0_POSE_OFFSET_STEP_SHORT, PLANNING_CORE0_POSE_OFFSET_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "C1 PoseY", &c1Core0PoseOffsetYF, PLANNING_CORE0_POSE_OFFSET_STEP_SHORT, PLANNING_CORE0_POSE_OFFSET_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "C3 PoseX", &core3Core0PoseOffsetXF, PLANNING_CORE0_POSE_OFFSET_STEP_SHORT, PLANNING_CORE0_POSE_OFFSET_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "C3 PoseY", &core3Core0PoseOffsetYF, PLANNING_CORE0_POSE_OFFSET_STEP_SHORT, PLANNING_CORE0_POSE_OFFSET_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "C4 PoseX", &core4Core0PoseOffsetXF, PLANNING_CORE0_POSE_OFFSET_STEP_SHORT, PLANNING_CORE0_POSE_OFFSET_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "C4 PoseY", &core4Core0PoseOffsetYF, PLANNING_CORE0_POSE_OFFSET_STEP_SHORT, PLANNING_CORE0_POSE_OFFSET_STEP_LONG, 1u);
        addPageOptionDecimal(pg, &i, "HeadOff", &planningCore0PoseHeadingOffsetRadF, PLANNING_CORE0_POSE_HEADING_STEP_SHORT, PLANNING_CORE0_POSE_HEADING_STEP_LONG, 2u);
        addPageOption(pg, &i, "HeadSign", &planningCore0PoseHeadingSignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        addPageOption(pg, &i, "HoldMs", &poseHoldMsF, PLANNING_CORE0_POSE_HOLD_MS_STEP_SHORT, PLANNING_CORE0_POSE_HOLD_MS_STEP_LONG);
        addPageOption(pg, &i, "C1 Fresh", &c1FreshGateMsF, SOURCE_FRESH_GATE_STEP_SHORT, SOURCE_FRESH_GATE_STEP_LONG);
        addPageOption(pg, &i, "C3 Fresh", &c3FreshGateMsF, SOURCE_FRESH_GATE_STEP_SHORT, SOURCE_FRESH_GATE_STEP_LONG);
        pg->optionCount = i;
    }

    /* 页9: Plan Sign（离散极性 -1/+1，step 2 翻转） */
    {
        menuPageStruct* pg = addPage("Plan Sign");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "SignVx", &planningVxSignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        addPageOption(pg, &i, "SignVy", &planningVySignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        addPageOption(pg, &i, "SearchSign", &planningWzSignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        addPageOption(pg, &i, "C3 SignVx", &core3PlanningVxSignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        addPageOption(pg, &i, "C3 SignVy", &core3PlanningVySignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        addPageOption(pg, &i, "C4 SignVx", &core4PlanningVxSignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        addPageOption(pg, &i, "C4 SignVy", &core4PlanningVySignF, PLANNING_SIGN_STEP, PLANNING_SIGN_STEP);
        pg->optionCount = i;
    }

    /* 页10: Plan TD（输出跟踪微分器 R 三轴独立 + N 共享） */
    {
        menuPageStruct* pg = addPage("Plan TD");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOptionDecimal(pg, &i, "TD Rvx", &planningTdRvxF, PLANNING_TD_R_STEP_SHORT, PLANNING_TD_R_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "TD Rvy", &planningTdRvyF, PLANNING_TD_R_STEP_SHORT, PLANNING_TD_R_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "TD Rwz", &planningTdRwzF, PLANNING_TD_R_STEP_SHORT, PLANNING_TD_R_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "TD N", &planningTdNF, PLANNING_TD_N_STEP_SHORT, PLANNING_TD_N_STEP_LONG, 1u);
        addPageOption(pg, &i, "TD Vx", &planningTdVxEnableF, PLANNING_ENABLE_STEP, PLANNING_ENABLE_STEP);
        addPageOption(pg, &i, "TD Vy", &planningTdVyEnableF, PLANNING_ENABLE_STEP, PLANNING_ENABLE_STEP);
        addPageOption(pg, &i, "TD Wz", &planningTdWzEnableF, PLANNING_ENABLE_STEP, PLANNING_ENABLE_STEP);
        pg->optionCount = i;
    }

    /* 页11: Plan Disp（派发总开关/搜索参数/启动运动门/派发超时） */
    {
        menuPageStruct* pg = addPage("Plan Disp");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "Dispatch", &planningDispatchEnableF, PLANNING_ENABLE_STEP, PLANNING_ENABLE_STEP);
        addPageOption(pg, &i, "Search", &planningSearchEnableF, PLANNING_ENABLE_STEP, PLANNING_ENABLE_STEP);
        addPageOptionDecimal(pg, &i, "SearchWz", &planningSearchWzF, PLANNING_SEARCH_WZ_STEP_SHORT, PLANNING_SEARCH_WZ_STEP_LONG, 2u);
        addPageOption(pg, &i, "SearchTo", &planningSearchTimeoutMsF, PLANNING_SEARCH_TIMEOUT_STEP_SHORT, PLANNING_SEARCH_TIMEOUT_STEP_LONG);
        addPageOption(pg, &i, "Timeout", &planningPlanTimeoutMsF, PLANNING_PLAN_TIMEOUT_STEP_SHORT, PLANNING_PLAN_TIMEOUT_STEP_LONG);
        addPageOption(pg, &i, "UnlockMs", &planningPostTakeoffDelayMsF,
            PLANNING_POST_TAKEOFF_DELAY_STEP_SHORT,
            PLANNING_POST_TAKEOFF_DELAY_STEP_LONG);
        addPageOptionDecimal(pg, &i, "FirstVx",
            &planningFirstBeaconForwardSpeedF,
            PLANNING_FIRST_BEACON_FORWARD_SPEED_STEP_SHORT,
            PLANNING_FIRST_BEACON_FORWARD_SPEED_STEP_LONG, 2u);
        addPageOption(pg, &i, "FirstGo",
            &planningFirstBeaconForwardEnableF,
            PLANNING_ENABLE_STEP, PLANNING_ENABLE_STEP);
        pg->optionCount = i;
    }

    /* Core3 独立标定/观察超时。 */
    {
        menuPageStruct* pg = addPage("C3 Profile");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "MaxB", &maxBeaconsF, 1.0f, 4.0f);
        addPageOption(pg, &i, "Timeout", &core3ObservationTimeoutMsF,
            CORE3_OBSERVATION_TIMEOUT_STEP_SHORT, CORE3_OBSERVATION_TIMEOUT_STEP_LONG);
        addPageOption(pg, &i, "C3 CenterX", &core3CenterXF,
            CORE3_CALIBRATION_CENTER_STEP_SHORT, CORE3_CALIBRATION_CENTER_STEP_LONG);
        addPageOption(pg, &i, "C3 CenterY", &core3CenterYF,
            CORE3_CALIBRATION_CENTER_STEP_SHORT, CORE3_CALIBRATION_CENTER_STEP_LONG);
        addPageOptionDecimal(pg, &i, "C3 Scale", &core3ScaleF,
            CORE3_CALIBRATION_SCALE_STEP_SHORT, CORE3_CALIBRATION_SCALE_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "C3 Yaw", &core3MountYawRadF,
            CORE3_CALIBRATION_YAW_STEP_SHORT, CORE3_CALIBRATION_YAW_STEP_LONG, 2u);
        addPageOption(pg, &i, "C3 Mirror", &core3MirrorXF, 1.0f, 1.0f);
        addPageOption(pg, &i, "C3 FSign", &core3ErrorFwdSignF, 2.0f, 2.0f);
        addPageOption(pg, &i, "C3 RSign", &core3ErrorRightSignF, 2.0f, 2.0f);
        pg->optionCount = i;
    }

    /* Core4 独立标定/新鲜度，不能复用 Core3 工作副本。 */
    {
        menuPageStruct* pg = addPage("C4 Profile");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "Fresh", &c4FreshGateMsF,
            SOURCE_FRESH_GATE_STEP_SHORT, SOURCE_FRESH_GATE_STEP_LONG);
        addPageOption(pg, &i, "Timeout", &c4ObservationTimeoutMsF,
            SOURCE_OBSERVATION_TIMEOUT_STEP_SHORT, SOURCE_OBSERVATION_TIMEOUT_STEP_LONG);
        addPageOption(pg, &i, "CenterX", &core4CenterXF,
            CORE3_CALIBRATION_CENTER_STEP_SHORT, CORE3_CALIBRATION_CENTER_STEP_LONG);
        addPageOption(pg, &i, "CenterY", &core4CenterYF,
            CORE3_CALIBRATION_CENTER_STEP_SHORT, CORE3_CALIBRATION_CENTER_STEP_LONG);
        addPageOptionDecimal(pg, &i, "Scale", &core4ScaleF,
            CORE3_CALIBRATION_SCALE_STEP_SHORT, CORE3_CALIBRATION_SCALE_STEP_LONG, 2u);
        addPageOptionDecimal(pg, &i, "Yaw", &core4MountYawRadF,
            CORE3_CALIBRATION_YAW_STEP_SHORT, CORE3_CALIBRATION_YAW_STEP_LONG, 2u);
        addPageOption(pg, &i, "Mirror", &core4MirrorXF, 1.0f, 1.0f);
        addPageOption(pg, &i, "FSign", &core4ErrorFwdSignF, 2.0f, 2.0f);
        addPageOption(pg, &i, "RSign", &core4ErrorRightSignF, 2.0f, 2.0f);
        pg->optionCount = i;
    }

    paramSlotsPageIndex = menuPageCount;
    paramSlotSelection = 1.0f;
    {
        menuPageStruct* pg = addPage("Param Slots");
        uint8_t i = 0u;
        if (pg == 0) return;
        addPageOption(pg, &i, "Slot", &paramSlotSelection, 1.0f, 1.0f);
        pg->optionCount = i;
    }
}
