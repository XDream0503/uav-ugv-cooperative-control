#include "visionParams.h"

#include <string.h>

#include "visionParamsInternal.h"

#include "commonDef.h"            /* clampf */
#include "configBeaconDetect.h"   /* VISION_CANNY_* / VISION_EXPOSURE_* / VISION_BEACON_* 默认宏 */
#include "configBeaconTrack.h"    /* VISION_TRACK_* 默认/范围 + 关联 alpha */
#include "configBeaconPlanning.h" /* PLANNING_* 运行时默认/约束 + TD/sign/派发 */
#include "configBeaconFusion.h"
#include "beaconTrack.h"          /* beaconTrackSetParams */
#include "beaconNavigator.h"
#include "image.h"                /* imageSetExposure */
#include "openMorph.h"            /* cannySetThreshold / beaconDetectInit */
#include "om_beaconcc.h"          /* beaconCcSetConfig / beaconCcSetTemplate */

/*
 * visionParams.c — core1 视觉参数运行时模型。
 *   持有参数实体、默认加载、sanitize/clamp 与运行时 Apply。
 *   不触屏/不读按键; 全部前台调用。
 */

typedef struct
{
    visionParamsStruct active;
    uint32_t revision;
    uint8_t initialized;
} visionParamsRepositoryStruct;

static visionParamsRepositoryStruct visionParamsRepository;

visionParamsStruct *visionParamsRepositoryMutable(void)
{
    return &visionParamsRepository.active;
}

void visionParamsGetActive(visionParamsStruct *out)
{
    if (out == 0) return;
    *out = visionParamsRepository.active;
}

uint32_t visionParamsGetRevision(void)
{
    return visionParamsRepository.revision;
}

uint8_t visionParamsCommit(const visionParamsStruct *candidate)
{
    if (candidate == 0) return 0u;
    visionParamsRepository.active = *candidate;
    visionParamsApply();
    return 1u;
}

uint8_t visionParamsUpdateSharedIdentity(uint32_t revision, uint32_t hash)
{
    if (revision == 0u) return 0u;
    if ((visionParams.sharedConfigRevision == revision) &&
        (visionParams.sharedConfigHash == hash))
    {
        return 1u;
    }
    visionParams.sharedConfigRevision = revision;
    visionParams.sharedConfigHash = hash;
    visionParamsRepository.revision++;
    if (visionParamsRepository.revision == 0u) visionParamsRepository.revision = 1u;
    return 1u;
}

/* NaN/Inf 回默认再 clamp（clampf 对 NaN 返回 NaN，需先剔除；不引入 math.h）。 */
static float sanitizeFloat(float v, float def, float lo, float hi)
{
    if (v != v || v > 1.0e30f || v < -1.0e30f) v = def;
    return clampf(v, lo, hi);
}

static void sanitizeBorderPair(uint8_t *enter, uint8_t *exit, uint8_t maxValue,
    uint8_t defaultEnter, uint8_t defaultExit)
{
    if ((enter == 0) || (exit == 0)) return;

    if ((*enter == 0u) && (*exit == 0u))
    {
        return;
    }
    if ((*enter < 1u) || (*enter > maxValue) || (*exit >= *enter))
    {
        *enter = defaultEnter;
        *exit = defaultExit;
    }
}

void visionParamsClamp(void)
{
    visionParams.detectMode = (visionParams.detectMode == VISION_DETECT_MODE_LEGACY_CANNY)
                                  ? VISION_DETECT_MODE_LEGACY_CANNY
                                  : VISION_DETECT_MODE_BINARYCC;

    if (visionParams.cannyLow < VISION_CANNY_THRESHOLD_MIN) visionParams.cannyLow = VISION_CANNY_THRESHOLD_MIN;
    if (visionParams.cannyHigh > VISION_CANNY_THRESHOLD_MAX) visionParams.cannyHigh = VISION_CANNY_THRESHOLD_MAX;
    if ((uint16_t) (visionParams.cannyLow + VISION_CANNY_THRESHOLD_GAP) > visionParams.cannyHigh)
    {
        if (visionParams.cannyHigh > (uint16_t) (VISION_CANNY_THRESHOLD_MIN + VISION_CANNY_THRESHOLD_GAP))
        {
            visionParams.cannyLow = (uint16_t) (visionParams.cannyHigh - VISION_CANNY_THRESHOLD_GAP);
        }
        else
        {
            visionParams.cannyLow = VISION_CANNY_THRESHOLD_MIN;
            visionParams.cannyHigh = (uint16_t) (VISION_CANNY_THRESHOLD_MIN + VISION_CANNY_THRESHOLD_GAP);
        }
    }
    if (visionParams.exposure < VISION_EXPOSURE_MIN) visionParams.exposure = VISION_EXPOSURE_MIN;
    if (visionParams.exposure > VISION_EXPOSURE_MAX) visionParams.exposure = VISION_EXPOSURE_MAX;
    if (visionParams.legacyCannyLow < VISION_LEGACY_CANNY_THRESHOLD_MIN)
        visionParams.legacyCannyLow = VISION_LEGACY_CANNY_THRESHOLD_MIN;
    if (visionParams.legacyCannyHigh > VISION_LEGACY_CANNY_THRESHOLD_MAX)
        visionParams.legacyCannyHigh = VISION_LEGACY_CANNY_THRESHOLD_MAX;
    if ((uint16_t) (visionParams.legacyCannyLow + VISION_LEGACY_CANNY_THRESHOLD_GAP) > visionParams.legacyCannyHigh)
    {
        if (visionParams.legacyCannyHigh > (uint16_t) (VISION_LEGACY_CANNY_THRESHOLD_MIN + VISION_LEGACY_CANNY_THRESHOLD_GAP))
        {
            visionParams.legacyCannyLow = (uint16_t) (visionParams.legacyCannyHigh - VISION_LEGACY_CANNY_THRESHOLD_GAP);
        }
        else
        {
            visionParams.legacyCannyLow = VISION_LEGACY_CANNY_THRESHOLD_MIN;
            visionParams.legacyCannyHigh = (uint16_t) (VISION_LEGACY_CANNY_THRESHOLD_MIN + VISION_LEGACY_CANNY_THRESHOLD_GAP);
        }
    }

    if (visionParams.beaconSizeMin < 1u) visionParams.beaconSizeMin = 1u;
    if (visionParams.beaconSizeMin > 59999u) visionParams.beaconSizeMin = 59999u;
    if (visionParams.beaconSizeMax <= visionParams.beaconSizeMin)
        visionParams.beaconSizeMax = (uint16_t) (visionParams.beaconSizeMin + 1u);
    if (visionParams.beaconSizeMax > 60000u) visionParams.beaconSizeMax = 60000u;
    visionParams.beaconEccMax = sanitizeFloat(visionParams.beaconEccMax,
        VISION_BEACON_ECC_MAX_DEFAULT, 0.0f, 20.0f);
    if (visionParams.beaconMaxEndpoints > 200u) visionParams.beaconMaxEndpoints = 200u;
    visionParams.beaconFillMin = sanitizeFloat(visionParams.beaconFillMin,
        VISION_BEACON_FILL_MIN_DEFAULT, 0.0f, 1.0f);
    visionParams.beaconHuMax = sanitizeFloat(visionParams.beaconHuMax,
        VISION_BEACON_HU_MAX_DEFAULT, VISION_BEACON_HU_MAX_MIN, VISION_BEACON_HU_MAX_MAX);
    visionParams.beaconHuAreaMin = (uint16_t) clampf((float) visionParams.beaconHuAreaMin,
        VISION_BEACON_HU_AREA_MIN_MIN, VISION_BEACON_HU_AREA_MIN_MAX);

    visionParams.trackMaxAssocDist = sanitizeFloat(visionParams.trackMaxAssocDist,
        VISION_TRACK_MAX_ASSOC_DIST_DEFAULT, 1.0f, 100.0f);
    visionParams.trackSizeRatioMax = sanitizeFloat(visionParams.trackSizeRatioMax,
        VISION_TRACK_SIZE_RATIO_MAX_DEFAULT, 1.1f, 10.0f);
    visionParams.trackConfirmHits = (uint16_t) clampf((float) visionParams.trackConfirmHits, 1.0f, 60.0f);
    visionParams.trackDropMisses = (uint16_t) clampf((float) visionParams.trackDropMisses, 1.0f, 60.0f);
    visionParams.trackCoastMisses = (uint16_t) clampf((float) visionParams.trackCoastMisses, 1.0f, 60.0f);
    visionParams.trackPositionAlpha = sanitizeFloat(visionParams.trackPositionAlpha,
        VISION_TRACK_POSITION_ALPHA_DEFAULT, VISION_TRACK_ALPHA_MIN, VISION_TRACK_ALPHA_MAX);
    visionParams.trackSizeAlpha = sanitizeFloat(visionParams.trackSizeAlpha,
        VISION_TRACK_SIZE_ALPHA_DEFAULT, VISION_TRACK_ALPHA_MIN, VISION_TRACK_ALPHA_MAX);
    visionParams.planningEdgePredictionHoldMs = (uint16_t) clampf(
        (float) visionParams.planningEdgePredictionHoldMs,
        VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MIN,
        VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MAX);
    visionParams.c1EdgeBandLeft = (uint8_t) clampf((float) visionParams.c1EdgeBandLeft, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    visionParams.c1EdgeBandRight = (uint8_t) clampf((float) visionParams.c1EdgeBandRight, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    visionParams.c1EdgeBandTop = (uint8_t) clampf((float) visionParams.c1EdgeBandTop, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    visionParams.c1EdgeBandBottom = (uint8_t) clampf((float) visionParams.c1EdgeBandBottom, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    visionParams.observerEdgeBandLeft = (uint8_t) clampf((float) visionParams.observerEdgeBandLeft, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    visionParams.observerEdgeBandRight = (uint8_t) clampf((float) visionParams.observerEdgeBandRight, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    visionParams.observerEdgeBandTop = (uint8_t) clampf((float) visionParams.observerEdgeBandTop, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    visionParams.observerEdgeBandBottom = (uint8_t) clampf((float) visionParams.observerEdgeBandBottom, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    visionParams.c4EdgeBandLeft = (uint8_t) clampf((float) visionParams.c4EdgeBandLeft, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    visionParams.c4EdgeBandRight = (uint8_t) clampf((float) visionParams.c4EdgeBandRight, 0.0f, VISION_TRACK_EDGE_BAND_X_MAX);
    visionParams.c4EdgeBandTop = (uint8_t) clampf((float) visionParams.c4EdgeBandTop, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);
    visionParams.c4EdgeBandBottom = (uint8_t) clampf((float) visionParams.c4EdgeBandBottom, 0.0f, VISION_TRACK_EDGE_BAND_Y_MAX);

    visionParams.planningKpVx = sanitizeFloat(visionParams.planningKpVx,
        PLANNING_KP_VX_DEFAULT, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    visionParams.planningKpVy = sanitizeFloat(visionParams.planningKpVy,
        PLANNING_KP_VY_DEFAULT, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    visionParams.core3PlanningKpVx = sanitizeFloat(visionParams.core3PlanningKpVx,
        CORE3_PLANNING_KP_VX_DEFAULT, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    visionParams.core3PlanningKpVy = sanitizeFloat(visionParams.core3PlanningKpVy,
        CORE3_PLANNING_KP_VY_DEFAULT, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    visionParams.core3PlanningKpWz = sanitizeFloat(visionParams.core3PlanningKpWz,
        CORE3_PLANNING_KP_WZ_DEFAULT, PLANNING_KP_WZ_MIN, PLANNING_KP_WZ_MAX);
    visionParams.core4PlanningKpVx = sanitizeFloat(visionParams.core4PlanningKpVx,
        CORE4_PLANNING_KP_VX_DEFAULT, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    visionParams.core4PlanningKpVy = sanitizeFloat(visionParams.core4PlanningKpVy,
        CORE4_PLANNING_KP_VY_DEFAULT, PLANNING_KP_LINEAR_MIN, PLANNING_KP_LINEAR_MAX);
    visionParams.core4PlanningKpWz = sanitizeFloat(visionParams.core4PlanningKpWz,
        CORE4_PLANNING_KP_WZ_DEFAULT, PLANNING_KP_WZ_MIN, PLANNING_KP_WZ_MAX);
    visionParams.planningVxMax = sanitizeFloat(visionParams.planningVxMax,
        PLANNING_VX_MAX_DEFAULT, PLANNING_V_LINEAR_LIMIT_MIN, PLANNING_V_LINEAR_LIMIT_MAX);
    visionParams.planningVyMax = sanitizeFloat(visionParams.planningVyMax,
        PLANNING_VY_MAX_DEFAULT, PLANNING_V_LINEAR_LIMIT_MIN, PLANNING_V_LINEAR_LIMIT_MAX);
    visionParams.planningWzMax = sanitizeFloat(visionParams.planningWzMax,
        PLANNING_WZ_MAX_DEFAULT, PLANNING_WZ_LIMIT_MIN, PLANNING_WZ_LIMIT_MAX);
    visionParams.planningVxSlewPerS = sanitizeFloat(visionParams.planningVxSlewPerS,
        PLANNING_VX_SLEW_DEFAULT, PLANNING_SLEW_MIN, PLANNING_SLEW_MAX);
    visionParams.planningVySlewPerS = sanitizeFloat(visionParams.planningVySlewPerS,
        PLANNING_VY_SLEW_DEFAULT, PLANNING_SLEW_MIN, PLANNING_SLEW_MAX);
    visionParams.planningWzSlewPerS = sanitizeFloat(visionParams.planningWzSlewPerS,
        PLANNING_WZ_SLEW_DEFAULT, PLANNING_SLEW_MIN, PLANNING_SLEW_MAX);
    visionParams.planningVxMin = sanitizeFloat(visionParams.planningVxMin,
        PLANNING_VX_MIN_DEFAULT, 0.0f, visionParams.planningVxMax);
    visionParams.planningVyMin = sanitizeFloat(visionParams.planningVyMin,
        PLANNING_VY_MIN_DEFAULT, 0.0f, visionParams.planningVyMax);
    visionParams.planningWzMin = sanitizeFloat(visionParams.planningWzMin,
        PLANNING_WZ_MIN_DEFAULT, 0.0f, visionParams.planningWzMax);
    visionParams.planningFirstBeaconForwardSpeed = sanitizeFloat(
        visionParams.planningFirstBeaconForwardSpeed,
        PLANNING_FIRST_BEACON_FORWARD_SPEED_DEFAULT,
        PLANNING_FIRST_BEACON_FORWARD_SPEED_MIN,
        visionParams.planningVxMax);
    visionParams.planningPostTakeoffDelayMs = (uint16_t) clampf(
        (float) visionParams.planningPostTakeoffDelayMs,
        PLANNING_POST_TAKEOFF_DELAY_MS_MIN,
        PLANNING_POST_TAKEOFF_DELAY_MS_MAX);
    visionParams.planningFirstBeaconForwardEnable =
        (visionParams.planningFirstBeaconForwardEnable != 0u) ? 1u : 0u;
    /* deadzone：先钳 enter、后钳 exit（exit 上界依赖已钳位的 enter，保证 exit <= enter - GAP_MIN），顺序不可换。 */
    visionParams.planningDeadzoneEnterPx = sanitizeFloat(
        visionParams.planningDeadzoneEnterPx, PLANNING_DEADZONE_ENTER_DEFAULT,
        PLANNING_DEADZONE_ENTER_MIN, PLANNING_DEADZONE_ENTER_MAX);
    visionParams.planningDeadzoneExitPx = sanitizeFloat(
        visionParams.planningDeadzoneExitPx, PLANNING_DEADZONE_EXIT_DEFAULT,
        PLANNING_DEADZONE_EXIT_MIN,
        visionParams.planningDeadzoneEnterPx - PLANNING_DEADZONE_GAP_MIN);
    visionParams.planningCore0PoseMinConfidence = sanitizeFloat(visionParams.planningCore0PoseMinConfidence,
        PLANNING_CORE0_POSE_MIN_CONF_DEFAULT,
        PLANNING_CORE0_POSE_MIN_CONF_MIN,
        PLANNING_CORE0_POSE_MIN_CONF_MAX);
    visionParams.c1Core0PoseOffsetX = sanitizeFloat(visionParams.c1Core0PoseOffsetX,
        PLANNING_CORE0_POSE_OFFSET_X_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_X_MIN,
        PLANNING_CORE0_POSE_OFFSET_X_MAX);
    visionParams.c1Core0PoseOffsetY = sanitizeFloat(visionParams.c1Core0PoseOffsetY,
        PLANNING_CORE0_POSE_OFFSET_Y_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_Y_MIN,
        PLANNING_CORE0_POSE_OFFSET_Y_MAX);
    visionParams.planningCore0PoseHeadingOffsetRad = sanitizeFloat(visionParams.planningCore0PoseHeadingOffsetRad,
        PLANNING_CORE0_POSE_HEADING_OFFSET_DEFAULT,
        PLANNING_CORE0_POSE_HEADING_OFFSET_MIN,
        PLANNING_CORE0_POSE_HEADING_OFFSET_MAX);
    visionParams.planningCore0PoseHeadingSign =
        (visionParams.planningCore0PoseHeadingSign >= 0) ? (int8_t) 1 : (int8_t) -1;
    visionParams.poseHoldMs = (uint16_t) clampf((float) visionParams.poseHoldMs,
        PLANNING_CORE0_POSE_HOLD_MS_MIN, PLANNING_CORE0_POSE_HOLD_MS_MAX);

    /* 离散极性 sign：仅 -1/+1（>=0 归 +1）。 */
    visionParams.planningVxSign = (visionParams.planningVxSign >= 0) ? (int8_t) 1 : (int8_t) -1;
    visionParams.planningVySign = (visionParams.planningVySign >= 0) ? (int8_t) 1 : (int8_t) -1;
    visionParams.planningWzSign = (visionParams.planningWzSign >= 0) ? (int8_t) 1 : (int8_t) -1;

    /* 派发开关归一化 0/1；派发超时钳到范围。 */
    visionParams.planningDispatchEnable = (visionParams.planningDispatchEnable != 0u) ? 1u : 0u;
    visionParams.planningSearchEnable = (visionParams.planningSearchEnable != 0u) ? 1u : 0u;
    visionParams.planningPlanTimeoutMs = (uint16_t) clampf((float) visionParams.planningPlanTimeoutMs,
        PLANNING_PLAN_TIMEOUT_MS_MIN, PLANNING_PLAN_TIMEOUT_MS_MAX);
    visionParams.planningSearchWz = sanitizeFloat(visionParams.planningSearchWz,
        PLANNING_SEARCH_WZ_DEFAULT, PLANNING_SEARCH_WZ_MIN, PLANNING_SEARCH_WZ_MAX);
    visionParams.planningSearchTimeoutMs = (uint16_t) clampf((float) visionParams.planningSearchTimeoutMs,
        PLANNING_SEARCH_TIMEOUT_MS_MIN, PLANNING_SEARCH_TIMEOUT_MS_MAX);

    /* 输出 TD：NaN/Inf 回默认再 clamp。 */
    visionParams.planningTdRvx = sanitizeFloat(visionParams.planningTdRvx,
        PLANNING_TD_RVX_DEFAULT, PLANNING_TD_R_MIN, PLANNING_TD_R_MAX);
    visionParams.planningTdRvy = sanitizeFloat(visionParams.planningTdRvy,
        PLANNING_TD_RVY_DEFAULT, PLANNING_TD_R_MIN, PLANNING_TD_R_MAX);
    visionParams.planningTdRwz = sanitizeFloat(visionParams.planningTdRwz,
        PLANNING_TD_RWZ_DEFAULT, PLANNING_TD_R_MIN, PLANNING_TD_R_MAX);
    visionParams.planningTdN = sanitizeFloat(visionParams.planningTdN,
        PLANNING_TD_N_DEFAULT, PLANNING_TD_N_MIN, PLANNING_TD_N_MAX);
    visionParams.planningTdVxEnable = (visionParams.planningTdVxEnable != 0u) ? 1u : 0u;
    visionParams.planningTdVyEnable = (visionParams.planningTdVyEnable != 0u) ? 1u : 0u;
    visionParams.planningTdWzEnable = (visionParams.planningTdWzEnable != 0u) ? 1u : 0u;

    visionParams.trackAreaVelAlpha = sanitizeFloat(visionParams.trackAreaVelAlpha,
        VISION_TRACK_AREA_VEL_ALPHA_DEFAULT, VISION_TRACK_ALPHA_MIN, VISION_TRACK_ALPHA_MAX);
    visionParams.trackAssocScoreMax = sanitizeFloat(visionParams.trackAssocScoreMax,
        VISION_TRACK_ASSOC_SCORE_MAX_DEFAULT,
        VISION_TRACK_ASSOC_SCORE_MAX_MIN,
        VISION_TRACK_ASSOC_SCORE_MAX_MAX);
    visionParams.trackAssocAreaWeight = sanitizeFloat(visionParams.trackAssocAreaWeight,
        VISION_TRACK_ASSOC_AREA_WEIGHT_DEFAULT,
        VISION_TRACK_ASSOC_WEIGHT_MIN,
        VISION_TRACK_ASSOC_WEIGHT_MAX);
    visionParams.trackAssocAreaVelWeight = sanitizeFloat(visionParams.trackAssocAreaVelWeight,
        VISION_TRACK_ASSOC_AREA_VEL_WEIGHT_DEFAULT,
        VISION_TRACK_ASSOC_WEIGHT_MIN,
        VISION_TRACK_ASSOC_WEIGHT_MAX);
    if (visionParams.sharedConfigRevision == 0u) visionParams.sharedConfigRevision = 1u;
    visionParams.core3CenterX = sanitizeFloat(visionParams.core3CenterX,
        CORE3_CALIBRATION_CENTER_X_DEFAULT,
        CORE3_CALIBRATION_CENTER_X_MIN, CORE3_CALIBRATION_CENTER_X_MAX);
    visionParams.core3CenterY = sanitizeFloat(visionParams.core3CenterY,
        CORE3_CALIBRATION_CENTER_Y_DEFAULT,
        CORE3_CALIBRATION_CENTER_Y_MIN, CORE3_CALIBRATION_CENTER_Y_MAX);
    visionParams.core3Scale = sanitizeFloat(visionParams.core3Scale,
        CORE3_CALIBRATION_SCALE_DEFAULT,
        CORE3_CALIBRATION_SCALE_MIN, CORE3_CALIBRATION_SCALE_MAX);
    visionParams.core3MountYawRad = sanitizeFloat(visionParams.core3MountYawRad,
        CORE3_CALIBRATION_YAW_RAD_DEFAULT,
        CORE3_CALIBRATION_YAW_RAD_MIN, CORE3_CALIBRATION_YAW_RAD_MAX);
    visionParams.core3ObservationTimeoutMs = (uint16_t) clampf(
        (float) visionParams.core3ObservationTimeoutMs,
        (float) CORE3_OBSERVATION_TIMEOUT_MS_MIN,
        (float) CORE3_OBSERVATION_TIMEOUT_MS_MAX);
    if (visionParams.maxBeacons < BEACON_MAX_BEACONS_MIN)
        visionParams.maxBeacons = BEACON_MAX_BEACONS_MIN;
    if (visionParams.maxBeacons > BEACON_MAX_BEACONS_MAX)
        visionParams.maxBeacons = BEACON_MAX_BEACONS_MAX;
    visionParams.core3MirrorX = (visionParams.core3MirrorX != 0u) ? 1u : 0u;
    visionParams.core3ErrorFwdSign = (visionParams.core3ErrorFwdSign >= 0) ? 1 : -1;
    visionParams.core3ErrorRightSign = (visionParams.core3ErrorRightSign >= 0) ? 1 : -1;
    sanitizeBorderPair(&visionParams.c1BorderEnterLeft, &visionParams.c1BorderExitLeft,
        VISION_TRACK_BORDER_X_MAX,
        VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT, VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT);
    sanitizeBorderPair(&visionParams.c1BorderEnterRight, &visionParams.c1BorderExitRight,
        VISION_TRACK_BORDER_X_MAX,
        VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT, VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT);
    sanitizeBorderPair(&visionParams.c1BorderEnterTop, &visionParams.c1BorderExitTop,
        VISION_TRACK_BORDER_Y_MAX,
        VISION_TRACK_BORDER_ENTER_TOP_DEFAULT, VISION_TRACK_BORDER_EXIT_TOP_DEFAULT);
    sanitizeBorderPair(&visionParams.c1BorderEnterBottom, &visionParams.c1BorderExitBottom,
        VISION_TRACK_BORDER_Y_MAX,
        VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT, VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT);
    sanitizeBorderPair(&visionParams.observerBorderEnterLeft, &visionParams.observerBorderExitLeft,
        VISION_TRACK_BORDER_X_MAX,
        VISION_TRACK_CORE3_BORDER_ENTER_LEFT_DEFAULT, VISION_TRACK_CORE3_BORDER_EXIT_LEFT_DEFAULT);
    sanitizeBorderPair(&visionParams.observerBorderEnterRight, &visionParams.observerBorderExitRight,
        VISION_TRACK_BORDER_X_MAX,
        VISION_TRACK_CORE3_BORDER_ENTER_RIGHT_DEFAULT, VISION_TRACK_CORE3_BORDER_EXIT_RIGHT_DEFAULT);
    sanitizeBorderPair(&visionParams.observerBorderEnterTop, &visionParams.observerBorderExitTop,
        VISION_TRACK_BORDER_Y_MAX,
        VISION_TRACK_CORE3_BORDER_ENTER_TOP_DEFAULT, VISION_TRACK_CORE3_BORDER_EXIT_TOP_DEFAULT);
    sanitizeBorderPair(&visionParams.observerBorderEnterBottom, &visionParams.observerBorderExitBottom,
        VISION_TRACK_BORDER_Y_MAX,
        VISION_TRACK_CORE3_BORDER_ENTER_BOTTOM_DEFAULT, VISION_TRACK_CORE3_BORDER_EXIT_BOTTOM_DEFAULT);
    visionParams.core3Core0PoseOffsetX = sanitizeFloat(
        visionParams.core3Core0PoseOffsetX,
        CORE3_CORE0_POSE_OFFSET_X_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_X_MIN,
        PLANNING_CORE0_POSE_OFFSET_X_MAX);
    visionParams.core3Core0PoseOffsetY = sanitizeFloat(
        visionParams.core3Core0PoseOffsetY,
        CORE3_CORE0_POSE_OFFSET_Y_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_Y_MIN,
        PLANNING_CORE0_POSE_OFFSET_Y_MAX);
    visionParams.core3PlanningVxSign =
        (visionParams.core3PlanningVxSign >= 0) ? (int8_t) 1 : (int8_t) -1;
    visionParams.core3PlanningVySign =
        (visionParams.core3PlanningVySign >= 0) ? (int8_t) 1 : (int8_t) -1;
    visionParams.core3PlanningWzSign =
        (visionParams.core3PlanningWzSign >= 0) ? (int8_t) 1 : (int8_t) -1;

    visionParams.c1FreshGateMs = (uint16_t) clampf((float) visionParams.c1FreshGateMs,
        (float) SOURCE_FRESH_GATE_MS_MIN, (float) SOURCE_FRESH_GATE_MS_MAX);
    visionParams.c3FreshGateMs = (uint16_t) clampf((float) visionParams.c3FreshGateMs,
        (float) SOURCE_FRESH_GATE_MS_MIN, (float) SOURCE_FRESH_GATE_MS_MAX);
    visionParams.c4FreshGateMs = (uint16_t) clampf((float) visionParams.c4FreshGateMs,
        (float) SOURCE_FRESH_GATE_MS_MIN, (float) SOURCE_FRESH_GATE_MS_MAX);
    visionParams.c4ObservationTimeoutMs = (uint16_t) clampf(
        (float) visionParams.c4ObservationTimeoutMs,
        (float) CORE4_OBSERVATION_TIMEOUT_MS_MIN,
        (float) CORE4_OBSERVATION_TIMEOUT_MS_MAX);
    visionParams.core4CenterX = sanitizeFloat(visionParams.core4CenterX,
        CORE4_CALIBRATION_CENTER_X_DEFAULT,
        CORE3_CALIBRATION_CENTER_X_MIN, CORE3_CALIBRATION_CENTER_X_MAX);
    visionParams.core4CenterY = sanitizeFloat(visionParams.core4CenterY,
        CORE4_CALIBRATION_CENTER_Y_DEFAULT,
        CORE3_CALIBRATION_CENTER_Y_MIN, CORE3_CALIBRATION_CENTER_Y_MAX);
    visionParams.core4Scale = sanitizeFloat(visionParams.core4Scale,
        CORE4_CALIBRATION_SCALE_DEFAULT,
        CORE3_CALIBRATION_SCALE_MIN, CORE3_CALIBRATION_SCALE_MAX);
    visionParams.core4MountYawRad = sanitizeFloat(visionParams.core4MountYawRad,
        CORE4_CALIBRATION_YAW_RAD_DEFAULT,
        CORE3_CALIBRATION_YAW_RAD_MIN, CORE3_CALIBRATION_YAW_RAD_MAX);
    visionParams.core4MirrorX = (visionParams.core4MirrorX != 0u) ? 1u : 0u;
    visionParams.core4ErrorFwdSign = (visionParams.core4ErrorFwdSign >= 0) ? 1 : -1;
    visionParams.core4ErrorRightSign = (visionParams.core4ErrorRightSign >= 0) ? 1 : -1;
    sanitizeBorderPair(&visionParams.c4BorderEnterLeft, &visionParams.c4BorderExitLeft,
        VISION_TRACK_BORDER_X_MAX,
        VISION_TRACK_CORE4_BORDER_ENTER_LEFT_DEFAULT, VISION_TRACK_CORE4_BORDER_EXIT_LEFT_DEFAULT);
    sanitizeBorderPair(&visionParams.c4BorderEnterRight, &visionParams.c4BorderExitRight,
        VISION_TRACK_BORDER_X_MAX,
        VISION_TRACK_CORE4_BORDER_ENTER_RIGHT_DEFAULT, VISION_TRACK_CORE4_BORDER_EXIT_RIGHT_DEFAULT);
    sanitizeBorderPair(&visionParams.c4BorderEnterTop, &visionParams.c4BorderExitTop,
        VISION_TRACK_BORDER_Y_MAX,
        VISION_TRACK_CORE4_BORDER_ENTER_TOP_DEFAULT, VISION_TRACK_CORE4_BORDER_EXIT_TOP_DEFAULT);
    sanitizeBorderPair(&visionParams.c4BorderEnterBottom, &visionParams.c4BorderExitBottom,
        VISION_TRACK_BORDER_Y_MAX,
        VISION_TRACK_CORE4_BORDER_ENTER_BOTTOM_DEFAULT, VISION_TRACK_CORE4_BORDER_EXIT_BOTTOM_DEFAULT);
    visionParams.core4Core0PoseOffsetX = sanitizeFloat(
        visionParams.core4Core0PoseOffsetX, CORE4_CORE0_POSE_OFFSET_X_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_X_MIN, PLANNING_CORE0_POSE_OFFSET_X_MAX);
    visionParams.core4Core0PoseOffsetY = sanitizeFloat(
        visionParams.core4Core0PoseOffsetY, CORE4_CORE0_POSE_OFFSET_Y_DEFAULT,
        PLANNING_CORE0_POSE_OFFSET_Y_MIN, PLANNING_CORE0_POSE_OFFSET_Y_MAX);
    visionParams.core4PlanningVxSign =
        (visionParams.core4PlanningVxSign >= 0) ? (int8_t) 1 : (int8_t) -1;
    visionParams.core4PlanningVySign =
        (visionParams.core4PlanningVySign >= 0) ? (int8_t) 1 : (int8_t) -1;
    visionParams.core4PlanningWzSign =
        (visionParams.core4PlanningWzSign >= 0) ? (int8_t) 1 : (int8_t) -1;
}

void visionParamsLoadDefaults(void)
{
    memset(&visionParams, 0, sizeof(visionParams));
    visionParams.detectMode = VISION_DETECT_MODE_DEFAULT;
    visionParams.cannyLow = VISION_CANNY_LOW_DEFAULT;
    visionParams.cannyHigh = VISION_CANNY_HIGH_DEFAULT;
    visionParams.exposure = VISION_EXPOSURE_DEFAULT;
    visionParams.beaconSizeMin = VISION_BEACON_SIZE_MIN_DEFAULT;
    visionParams.beaconSizeMax = VISION_BEACON_SIZE_MAX_DEFAULT;
    visionParams.beaconEccMax = VISION_BEACON_ECC_MAX_DEFAULT;
    visionParams.beaconBrightnessMin = VISION_BEACON_BRIGHTNESS_MIN_DEFAULT;
    visionParams.beaconMaxEndpoints = VISION_BEACON_MAX_ENDPOINTS_DEFAULT;
    visionParams.trackMaxAssocDist = VISION_TRACK_MAX_ASSOC_DIST_DEFAULT;
    visionParams.trackSizeRatioMax = VISION_TRACK_SIZE_RATIO_MAX_DEFAULT;
    visionParams.trackConfirmHits = VISION_TRACK_CONFIRM_HITS_DEFAULT;
    visionParams.trackDropMisses = VISION_TRACK_DROP_MISSES_DEFAULT;
    visionParams.trackCoastMisses = VISION_TRACK_COAST_MISSES_DEFAULT;
    visionParams.trackPositionAlpha = VISION_TRACK_POSITION_ALPHA_DEFAULT;
    visionParams.trackSizeAlpha = VISION_TRACK_SIZE_ALPHA_DEFAULT;
    visionParams.planningEdgePredictionHoldMs = VISION_TRACK_EDGE_PREDICTION_HOLD_MS_DEFAULT;
    visionParams.c1EdgeBandLeft = VISION_TRACK_EDGE_BAND_C1_LEFT_DEFAULT;
    visionParams.c1EdgeBandRight = VISION_TRACK_EDGE_BAND_C1_RIGHT_DEFAULT;
    visionParams.c1EdgeBandTop = VISION_TRACK_EDGE_BAND_C1_TOP_DEFAULT;
    visionParams.c1EdgeBandBottom = VISION_TRACK_EDGE_BAND_C1_BOTTOM_DEFAULT;
    visionParams.observerEdgeBandLeft = VISION_TRACK_EDGE_BAND_C3_LEFT_DEFAULT;
    visionParams.observerEdgeBandRight = VISION_TRACK_EDGE_BAND_C3_RIGHT_DEFAULT;
    visionParams.observerEdgeBandTop = VISION_TRACK_EDGE_BAND_C3_TOP_DEFAULT;
    visionParams.observerEdgeBandBottom = VISION_TRACK_EDGE_BAND_C3_BOTTOM_DEFAULT;
    visionParams.planningKpVx = PLANNING_KP_VX_DEFAULT;
    visionParams.planningKpVy = PLANNING_KP_VY_DEFAULT;
    visionParams.core3PlanningKpVx = CORE3_PLANNING_KP_VX_DEFAULT;
    visionParams.core3PlanningKpVy = CORE3_PLANNING_KP_VY_DEFAULT;
    visionParams.core3PlanningKpWz = CORE3_PLANNING_KP_WZ_DEFAULT;
    visionParams.planningVxMax = PLANNING_VX_MAX_DEFAULT;
    visionParams.planningVyMax = PLANNING_VY_MAX_DEFAULT;
    visionParams.planningWzMax = PLANNING_WZ_MAX_DEFAULT;
    visionParams.planningVxSlewPerS = PLANNING_VX_SLEW_DEFAULT;
    visionParams.planningVySlewPerS = PLANNING_VY_SLEW_DEFAULT;
    visionParams.planningWzSlewPerS = PLANNING_WZ_SLEW_DEFAULT;
    visionParams.planningVxMin = PLANNING_VX_MIN_DEFAULT;
    visionParams.planningVyMin = PLANNING_VY_MIN_DEFAULT;
    visionParams.planningWzMin = PLANNING_WZ_MIN_DEFAULT;
    visionParams.planningDeadzoneEnterPx = PLANNING_DEADZONE_ENTER_DEFAULT;
    visionParams.planningDeadzoneExitPx = PLANNING_DEADZONE_EXIT_DEFAULT;
    visionParams.planningCore0PoseMinConfidence = PLANNING_CORE0_POSE_MIN_CONF_DEFAULT;
    visionParams.c1Core0PoseOffsetX = PLANNING_CORE0_POSE_OFFSET_X_DEFAULT;
    visionParams.c1Core0PoseOffsetY = PLANNING_CORE0_POSE_OFFSET_Y_DEFAULT;
    visionParams.planningCore0PoseHeadingOffsetRad = PLANNING_CORE0_POSE_HEADING_OFFSET_DEFAULT;
    visionParams.planningCore0PoseHeadingSign = (int8_t) PLANNING_CORE0_POSE_HEADING_SIGN_DEFAULT;
    visionParams.poseHoldMs = PLANNING_CORE0_POSE_HOLD_MS_DEFAULT;
    visionParams.planningVxSign = (int8_t) PLANNING_VX_SIGN_DEFAULT;
    visionParams.planningVySign = (int8_t) PLANNING_VY_SIGN_DEFAULT;
    visionParams.planningWzSign = (int8_t) PLANNING_WZ_SIGN_DEFAULT;
    visionParams.planningDispatchEnable = PLANNING_DISPATCH_ENABLE_DEFAULT;
    visionParams.planningSearchEnable = PLANNING_SEARCH_ENABLE_DEFAULT;
    visionParams.planningPlanTimeoutMs = PLANNING_PLAN_TIMEOUT_MS_DEFAULT;
    visionParams.planningSearchWz = PLANNING_SEARCH_WZ_DEFAULT;
    visionParams.planningSearchTimeoutMs = PLANNING_SEARCH_TIMEOUT_MS_DEFAULT;
    visionParams.planningTdRvx = PLANNING_TD_RVX_DEFAULT;
    visionParams.planningTdRvy = PLANNING_TD_RVY_DEFAULT;
    visionParams.planningTdRwz = PLANNING_TD_RWZ_DEFAULT;
    visionParams.planningTdN = PLANNING_TD_N_DEFAULT;
    visionParams.planningTdVxEnable = PLANNING_TD_VX_ENABLE_DEFAULT;
    visionParams.planningTdVyEnable = PLANNING_TD_VY_ENABLE_DEFAULT;
    visionParams.planningTdWzEnable = PLANNING_TD_WZ_ENABLE_DEFAULT;
    visionParams.trackAreaVelAlpha = VISION_TRACK_AREA_VEL_ALPHA_DEFAULT;
    visionParams.trackAssocScoreMax = VISION_TRACK_ASSOC_SCORE_MAX_DEFAULT;
    visionParams.trackAssocAreaWeight = VISION_TRACK_ASSOC_AREA_WEIGHT_DEFAULT;
    visionParams.trackAssocAreaVelWeight = VISION_TRACK_ASSOC_AREA_VEL_WEIGHT_DEFAULT;
    visionParams.beaconFillMin = VISION_BEACON_FILL_MIN_DEFAULT;
    visionParams.beaconHuMax = VISION_BEACON_HU_MAX_DEFAULT;
    visionParams.beaconHuAreaMin = VISION_BEACON_HU_AREA_MIN_DEFAULT;
    visionParams.legacyCannyLow = VISION_LEGACY_CANNY_LOW_DEFAULT;
    visionParams.legacyCannyHigh = VISION_LEGACY_CANNY_HIGH_DEFAULT;
    visionParams.sharedConfigRevision = 1u;
    visionParams.sharedConfigHash = 0u;
    visionParams.core3CenterX = CORE3_CALIBRATION_CENTER_X_DEFAULT;
    visionParams.core3CenterY = CORE3_CALIBRATION_CENTER_Y_DEFAULT;
    visionParams.core3Scale = CORE3_CALIBRATION_SCALE_DEFAULT;
    visionParams.core3MountYawRad = CORE3_CALIBRATION_YAW_RAD_DEFAULT;
    visionParams.core3ObservationTimeoutMs = CORE3_OBSERVATION_TIMEOUT_MS_DEFAULT;
    visionParams.maxBeacons = BEACON_MAX_BEACONS_DEFAULT;
    visionParams.core3MirrorX = CORE3_CALIBRATION_MIRROR_X_DEFAULT;
    visionParams.core3ErrorFwdSign = CORE3_CALIBRATION_FWD_SIGN_DEFAULT;
    visionParams.core3ErrorRightSign = CORE3_CALIBRATION_RIGHT_SIGN_DEFAULT;
    visionParams.c1BorderEnterLeft = VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT;
    visionParams.c1BorderEnterRight = VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT;
    visionParams.c1BorderEnterTop = VISION_TRACK_BORDER_ENTER_TOP_DEFAULT;
    visionParams.c1BorderEnterBottom = VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT;
    visionParams.c1BorderExitLeft = VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT;
    visionParams.c1BorderExitRight = VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT;
    visionParams.c1BorderExitTop = VISION_TRACK_BORDER_EXIT_TOP_DEFAULT;
    visionParams.c1BorderExitBottom = VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT;
    visionParams.observerBorderEnterLeft = VISION_TRACK_CORE3_BORDER_ENTER_LEFT_DEFAULT;
    visionParams.observerBorderEnterRight = VISION_TRACK_CORE3_BORDER_ENTER_RIGHT_DEFAULT;
    visionParams.observerBorderEnterTop = VISION_TRACK_CORE3_BORDER_ENTER_TOP_DEFAULT;
    visionParams.observerBorderEnterBottom = VISION_TRACK_CORE3_BORDER_ENTER_BOTTOM_DEFAULT;
    visionParams.observerBorderExitLeft = VISION_TRACK_CORE3_BORDER_EXIT_LEFT_DEFAULT;
    visionParams.observerBorderExitRight = VISION_TRACK_CORE3_BORDER_EXIT_RIGHT_DEFAULT;
    visionParams.observerBorderExitTop = VISION_TRACK_CORE3_BORDER_EXIT_TOP_DEFAULT;
    visionParams.observerBorderExitBottom = VISION_TRACK_CORE3_BORDER_EXIT_BOTTOM_DEFAULT;
    visionParams.core3Core0PoseOffsetX = CORE3_CORE0_POSE_OFFSET_X_DEFAULT;
    visionParams.core3Core0PoseOffsetY = CORE3_CORE0_POSE_OFFSET_Y_DEFAULT;
    visionParams.core3PlanningVxSign = (int8_t) CORE3_PLANNING_VX_SIGN_DEFAULT;
    visionParams.core3PlanningVySign = (int8_t) CORE3_PLANNING_VY_SIGN_DEFAULT;
    visionParams.core3PlanningWzSign = (int8_t) CORE3_PLANNING_WZ_SIGN_DEFAULT;
    visionParams.planningFirstBeaconForwardSpeed =
        PLANNING_FIRST_BEACON_FORWARD_SPEED_DEFAULT;
    visionParams.planningPostTakeoffDelayMs =
        PLANNING_POST_TAKEOFF_DELAY_MS_DEFAULT;
    visionParams.planningFirstBeaconForwardEnable =
        PLANNING_FIRST_BEACON_FORWARD_ENABLE_DEFAULT;
    visionParams.c1FreshGateMs = C1_SOURCE_FRESH_GATE_MS_DEFAULT;
    visionParams.c3FreshGateMs = C3_SOURCE_FRESH_GATE_MS_DEFAULT;
    visionParams.c4FreshGateMs = C4_SOURCE_FRESH_GATE_MS_DEFAULT;
    visionParams.c4ObservationTimeoutMs = CORE4_OBSERVATION_TIMEOUT_MS_DEFAULT;
    visionParams.c4EdgeBandLeft = VISION_TRACK_EDGE_BAND_C4_LEFT_DEFAULT;
    visionParams.c4EdgeBandRight = VISION_TRACK_EDGE_BAND_C4_RIGHT_DEFAULT;
    visionParams.c4EdgeBandTop = VISION_TRACK_EDGE_BAND_C4_TOP_DEFAULT;
    visionParams.c4EdgeBandBottom = VISION_TRACK_EDGE_BAND_C4_BOTTOM_DEFAULT;
    visionParams.core4PlanningKpVx = CORE4_PLANNING_KP_VX_DEFAULT;
    visionParams.core4PlanningKpVy = CORE4_PLANNING_KP_VY_DEFAULT;
    visionParams.core4PlanningKpWz = CORE4_PLANNING_KP_WZ_DEFAULT;
    visionParams.core4CenterX = CORE4_CALIBRATION_CENTER_X_DEFAULT;
    visionParams.core4CenterY = CORE4_CALIBRATION_CENTER_Y_DEFAULT;
    visionParams.core4Scale = CORE4_CALIBRATION_SCALE_DEFAULT;
    visionParams.core4MountYawRad = CORE4_CALIBRATION_YAW_RAD_DEFAULT;
    visionParams.core4MirrorX = CORE4_CALIBRATION_MIRROR_X_DEFAULT;
    visionParams.core4ErrorFwdSign = CORE4_CALIBRATION_FWD_SIGN_DEFAULT;
    visionParams.core4ErrorRightSign = CORE4_CALIBRATION_RIGHT_SIGN_DEFAULT;
    visionParams.c4BorderEnterLeft = VISION_TRACK_CORE4_BORDER_ENTER_LEFT_DEFAULT;
    visionParams.c4BorderEnterRight = VISION_TRACK_CORE4_BORDER_ENTER_RIGHT_DEFAULT;
    visionParams.c4BorderEnterTop = VISION_TRACK_CORE4_BORDER_ENTER_TOP_DEFAULT;
    visionParams.c4BorderEnterBottom = VISION_TRACK_CORE4_BORDER_ENTER_BOTTOM_DEFAULT;
    visionParams.c4BorderExitLeft = VISION_TRACK_CORE4_BORDER_EXIT_LEFT_DEFAULT;
    visionParams.c4BorderExitRight = VISION_TRACK_CORE4_BORDER_EXIT_RIGHT_DEFAULT;
    visionParams.c4BorderExitTop = VISION_TRACK_CORE4_BORDER_EXIT_TOP_DEFAULT;
    visionParams.c4BorderExitBottom = VISION_TRACK_CORE4_BORDER_EXIT_BOTTOM_DEFAULT;
    visionParams.core4Core0PoseOffsetX = CORE4_CORE0_POSE_OFFSET_X_DEFAULT;
    visionParams.core4Core0PoseOffsetY = CORE4_CORE0_POSE_OFFSET_Y_DEFAULT;
    visionParams.core4PlanningVxSign = (int8_t) CORE4_PLANNING_VX_SIGN_DEFAULT;
    visionParams.core4PlanningVySign = (int8_t) CORE4_PLANNING_VY_SIGN_DEFAULT;
    visionParams.core4PlanningWzSign = (int8_t) CORE4_PLANNING_WZ_SIGN_DEFAULT;
}

void visionParamsApply(void)
{
    static const float beaconHuTemplate[7] = {
        VISION_BEACON_HU_TEMPLATE_0,
        VISION_BEACON_HU_TEMPLATE_1,
        VISION_BEACON_HU_TEMPLATE_2,
        VISION_BEACON_HU_TEMPLATE_3,
        VISION_BEACON_HU_TEMPLATE_4,
        VISION_BEACON_HU_TEMPLATE_5,
        VISION_BEACON_HU_TEMPLATE_6};
    BEACONCC_CONFIG_STRUCT beaconCcConfig;
    beaconNavigatorParamViewStruct navigator;
    beaconTrackBorderConfigStruct c1Border;
    beaconTrackEdgePredictionConfigStruct c1Edge;

    visionParamsClamp();

    beaconCcConfig.thresholdLow = (uint8_t) visionParams.cannyLow;
    beaconCcConfig.thresholdHigh = (uint8_t) visionParams.cannyHigh;
    beaconCcConfig.areaMin = visionParams.beaconSizeMin;
    beaconCcConfig.areaMax = visionParams.beaconSizeMax;
    beaconCcConfig.brightnessMin = visionParams.beaconBrightnessMin;
    beaconCcConfig.eccMax = visionParams.beaconEccMax;
    beaconCcConfig.fillMin = visionParams.beaconFillMin;
    beaconCcConfig.huMax = visionParams.beaconHuMax;
    beaconCcConfig.huAreaMin = visionParams.beaconHuAreaMin;
    beaconCcSetConfig(&beaconCcConfig);
    beaconCcSetTemplate(beaconHuTemplate, visionParams.beaconHuMax);
    cannySetThreshold(visionParams.legacyCannyLow, visionParams.legacyCannyHigh);
    beaconDetectInit(visionParams.beaconSizeMin, visionParams.beaconSizeMax,
        visionParams.beaconEccMax, visionParams.beaconBrightnessMin,
        visionParams.beaconMaxEndpoints);
    imageSetDetectMode(visionParams.detectMode);

    /* track: 热重载跟踪门控参数 + 关联平滑 alpha。 */
    beaconTrackSetParams(visionParams.trackMaxAssocDist, visionParams.trackSizeRatioMax,
        visionParams.trackConfirmHits, visionParams.trackDropMisses,
        visionParams.trackCoastMisses,
        visionParams.trackPositionAlpha, visionParams.trackSizeAlpha,
        visionParams.trackAreaVelAlpha, visionParams.trackAssocScoreMax,
        visionParams.trackAssocAreaWeight, visionParams.trackAssocAreaVelWeight);
    c1Border.enter.left = visionParams.c1BorderEnterLeft;
    c1Border.enter.right = visionParams.c1BorderEnterRight;
    c1Border.enter.top = visionParams.c1BorderEnterTop;
    c1Border.enter.bottom = visionParams.c1BorderEnterBottom;
    c1Border.exit.left = visionParams.c1BorderExitLeft;
    c1Border.exit.right = visionParams.c1BorderExitRight;
    c1Border.exit.top = visionParams.c1BorderExitTop;
    c1Border.exit.bottom = visionParams.c1BorderExitBottom;
    beaconTrackSetBorderMargins(&c1Border);
    c1Edge.holdMs = visionParams.planningEdgePredictionHoldMs;
    c1Edge.bands.left = visionParams.c1EdgeBandLeft;
    c1Edge.bands.right = visionParams.c1EdgeBandRight;
    c1Edge.bands.top = visionParams.c1EdgeBandTop;
    c1Edge.bands.bottom = visionParams.c1EdgeBandBottom;
    beaconTrackSetEdgePredictionConfig(&c1Edge);

    navigator.planningKpVx = visionParams.planningKpVx;
    navigator.planningKpVy = visionParams.planningKpVy;
    navigator.core3PlanningKpVx = visionParams.core3PlanningKpVx;
    navigator.core3PlanningKpVy = visionParams.core3PlanningKpVy;
    navigator.core3PlanningKpWz = visionParams.core3PlanningKpWz;
    navigator.core4PlanningKpVx = visionParams.core4PlanningKpVx;
    navigator.core4PlanningKpVy = visionParams.core4PlanningKpVy;
    navigator.core4PlanningKpWz = visionParams.core4PlanningKpWz;
    navigator.planningVxMax = visionParams.planningVxMax;
    navigator.planningVyMax = visionParams.planningVyMax;
    navigator.planningWzMax = visionParams.planningWzMax;
    navigator.planningVxMin = visionParams.planningVxMin;
    navigator.planningVyMin = visionParams.planningVyMin;
    navigator.planningWzMin = visionParams.planningWzMin;
    navigator.planningVxSlewPerS = visionParams.planningVxSlewPerS;
    navigator.planningVySlewPerS = visionParams.planningVySlewPerS;
    navigator.planningWzSlewPerS = visionParams.planningWzSlewPerS;
    navigator.planningDeadzoneEnterPx = visionParams.planningDeadzoneEnterPx;
    navigator.planningDeadzoneExitPx = visionParams.planningDeadzoneExitPx;
    navigator.planningTdRvx = visionParams.planningTdRvx;
    navigator.planningTdRvy = visionParams.planningTdRvy;
    navigator.planningTdRwz = visionParams.planningTdRwz;
    navigator.planningTdN = visionParams.planningTdN;
    navigator.planningSearchWz = visionParams.planningSearchWz;
    navigator.planningFirstBeaconForwardSpeed = visionParams.planningFirstBeaconForwardSpeed;
    navigator.planningVxSign = visionParams.planningVxSign;
    navigator.planningVySign = visionParams.planningVySign;
    navigator.planningWzSign = visionParams.planningWzSign;
    navigator.core3PlanningVxSign = visionParams.core3PlanningVxSign;
    navigator.core3PlanningVySign = visionParams.core3PlanningVySign;
    navigator.core3PlanningWzSign = visionParams.core3PlanningWzSign;
    navigator.core4PlanningVxSign = visionParams.core4PlanningVxSign;
    navigator.core4PlanningVySign = visionParams.core4PlanningVySign;
    navigator.core4PlanningWzSign = visionParams.core4PlanningWzSign;
    navigator.planningSearchEnable = visionParams.planningSearchEnable;
    navigator.planningTdVxEnable = visionParams.planningTdVxEnable;
    navigator.planningTdVyEnable = visionParams.planningTdVyEnable;
    navigator.planningTdWzEnable = visionParams.planningTdWzEnable;
    navigator.planningFirstBeaconForwardEnable = visionParams.planningFirstBeaconForwardEnable;
    beaconNavigatorApplyParams(&navigator);

    imageSetExposure(visionParams.exposure);

    visionParamsRepository.initialized = 1u;
    visionParamsRepository.revision++;
    if (visionParamsRepository.revision == 0u) visionParamsRepository.revision = 1u;
}
