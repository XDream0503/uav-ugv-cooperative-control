#include <assert.h>
#include <math.h>

#include "configBeaconDetect.h"
#include "configBeaconPlanning.h"
#include "configBeaconTrack.h"
#include "beaconNavigator.h"
#include "beaconTrack.h"
#include "image.h"
#include "om_beaconcc.h"
#include "openMorph.h"
#include "menuInternal.h"
#include "visionParams.h"
#include "visionParamsInternal.h"

menuContextStruct menuContext;

void beaconCcSetConfig(const BEACONCC_CONFIG_STRUCT *config) { (void) config; }
void beaconCcSetTemplate(const float hu[7], float huMax)
{ (void) hu; (void) huMax; }
void cannySetThreshold(uint16_t low, uint16_t high)
{ (void) low; (void) high; }
void beaconDetectInit(uint16_t sizeMin, uint16_t sizeMax, float eccMax,
    uint8_t brightnessMin, uint16_t maxEndpoints)
{
    (void) sizeMin; (void) sizeMax; (void) eccMax;
    (void) brightnessMin; (void) maxEndpoints;
}
void imageSetDetectMode(uint8_t mode) { (void) mode; }
void imageSetExposure(uint16_t exposure) { (void) exposure; }
void beaconTrackSetParams(float maxAssocDist, float sizeRatioMax,
    uint16_t confirmHits, uint16_t dropMisses, uint16_t coastMisses,
    float positionAlpha, float sizeAlpha, float areaVelAlpha,
    float assocScoreMax, float assocAreaWeight, float assocAreaVelWeight)
{
    (void) maxAssocDist; (void) sizeRatioMax; (void) confirmHits;
    (void) dropMisses; (void) coastMisses; (void) positionAlpha;
    (void) sizeAlpha; (void) areaVelAlpha; (void) assocScoreMax;
    (void) assocAreaWeight; (void) assocAreaVelWeight;
}
void beaconTrackSetBorderMargins(const beaconTrackBorderConfigStruct *margins)
{ (void) margins; }
void beaconTrackSetEdgePredictionConfig(
    const beaconTrackEdgePredictionConfigStruct *config) { (void) config; }
void beaconNavigatorApplyParams(const beaconNavigatorParamViewStruct *params)
{ (void) params; }
void core3LinkCore1SyncDesiredIdentity(void) {}
void core4LinkCore1SyncDesiredIdentity(void) {}
void visionParamsSave(void) {}
void visionParamsRestoreDefaults(void) {}

#include "../../core1_cyt4bb7/project/code/app/menuModel.c"

int main(void)
{
    visionParamsStruct *params = visionParamsRepositoryMutable();
    visionParamsStruct committed;
    visionParamsStruct loaded;
    uint32_t revision;
    visionParamsLoadDefaults();
    assert(params->c1Core0PoseOffsetX == PLANNING_CORE0_POSE_OFFSET_X_DEFAULT);
    assert(params->c1Core0PoseOffsetY == PLANNING_CORE0_POSE_OFFSET_Y_DEFAULT);
    assert(params->c1EdgeBandLeft == 0U);
    assert(params->c1EdgeBandRight == 0U);
    assert(params->c1EdgeBandTop == 0U);
    assert(params->c1EdgeBandBottom == 0U);
    assert(params->c1BorderEnterLeft == 0U);
    assert(params->c1BorderEnterRight == 0U);
    assert(params->c1BorderEnterTop == 0U);
    assert(params->c1BorderEnterBottom == 0U);
    assert(params->c1BorderExitLeft == 0U);
    assert(params->c1BorderExitRight == 0U);
    assert(params->c1BorderExitTop == 0U);
    assert(params->c1BorderExitBottom == 0U);
    assert(params->core3Core0PoseOffsetX == CORE3_CORE0_POSE_OFFSET_X_DEFAULT);
    assert(params->core3Core0PoseOffsetY == CORE3_CORE0_POSE_OFFSET_Y_DEFAULT);
    assert(params->core4Core0PoseOffsetX == CORE4_CORE0_POSE_OFFSET_X_DEFAULT);
    assert(params->core4Core0PoseOffsetY == CORE4_CORE0_POSE_OFFSET_Y_DEFAULT);
    assert(params->observerEdgeBandLeft == VISION_TRACK_EDGE_BAND_C3_LEFT_DEFAULT);
    assert(params->observerEdgeBandRight == VISION_TRACK_EDGE_BAND_C3_RIGHT_DEFAULT);
    assert(params->observerEdgeBandTop == VISION_TRACK_EDGE_BAND_C3_TOP_DEFAULT);
    assert(params->observerEdgeBandBottom == VISION_TRACK_EDGE_BAND_C3_BOTTOM_DEFAULT);
    assert(params->observerBorderEnterLeft == VISION_TRACK_CORE3_BORDER_ENTER_LEFT_DEFAULT);
    assert(params->observerBorderEnterRight == VISION_TRACK_CORE3_BORDER_ENTER_RIGHT_DEFAULT);
    assert(params->observerBorderEnterTop == VISION_TRACK_CORE3_BORDER_ENTER_TOP_DEFAULT);
    assert(params->observerBorderEnterBottom == VISION_TRACK_CORE3_BORDER_ENTER_BOTTOM_DEFAULT);
    assert(params->observerBorderExitLeft == VISION_TRACK_CORE3_BORDER_EXIT_LEFT_DEFAULT);
    assert(params->observerBorderExitRight == VISION_TRACK_CORE3_BORDER_EXIT_RIGHT_DEFAULT);
    assert(params->observerBorderExitTop == VISION_TRACK_CORE3_BORDER_EXIT_TOP_DEFAULT);
    assert(params->observerBorderExitBottom == VISION_TRACK_CORE3_BORDER_EXIT_BOTTOM_DEFAULT);
    assert(params->c4EdgeBandLeft == VISION_TRACK_EDGE_BAND_C4_LEFT_DEFAULT);
    assert(params->c4EdgeBandRight == VISION_TRACK_EDGE_BAND_C4_RIGHT_DEFAULT);
    assert(params->c4EdgeBandTop == VISION_TRACK_EDGE_BAND_C4_TOP_DEFAULT);
    assert(params->c4EdgeBandBottom == VISION_TRACK_EDGE_BAND_C4_BOTTOM_DEFAULT);
    assert(params->c4BorderEnterLeft == VISION_TRACK_CORE4_BORDER_ENTER_LEFT_DEFAULT);
    assert(params->c4BorderEnterRight == VISION_TRACK_CORE4_BORDER_ENTER_RIGHT_DEFAULT);
    assert(params->c4BorderEnterTop == VISION_TRACK_CORE4_BORDER_ENTER_TOP_DEFAULT);
    assert(params->c4BorderEnterBottom == VISION_TRACK_CORE4_BORDER_ENTER_BOTTOM_DEFAULT);
    assert(params->c4BorderExitLeft == VISION_TRACK_CORE4_BORDER_EXIT_LEFT_DEFAULT);
    assert(params->c4BorderExitRight == VISION_TRACK_CORE4_BORDER_EXIT_RIGHT_DEFAULT);
    assert(params->c4BorderExitTop == VISION_TRACK_CORE4_BORDER_EXIT_TOP_DEFAULT);
    assert(params->c4BorderExitBottom == VISION_TRACK_CORE4_BORDER_EXIT_BOTTOM_DEFAULT);
    assert(params->planningEdgePredictionHoldMs == 500U);
    assert(params->poseHoldMs == 3000U);
    params->trackMaxAssocDist = NAN;
    params->trackSizeRatioMax = INFINITY;
    params->planningKpVx = -INFINITY;
    params->planningKpVy = NAN;
    params->core3PlanningKpWz = NAN;
    params->core4PlanningKpWz = INFINITY;
    params->planningDeadzoneEnterPx = INFINITY;
    params->planningDeadzoneExitPx = NAN;
    visionParamsClamp();
    assert(isfinite(params->trackMaxAssocDist));
    assert(isfinite(params->trackSizeRatioMax));
    assert(isfinite(params->planningKpVx));
    assert(isfinite(params->planningKpVy));
    assert(isfinite(params->core3PlanningKpWz));
    assert(isfinite(params->core4PlanningKpWz));
    assert(isfinite(params->planningDeadzoneEnterPx));
    assert(isfinite(params->planningDeadzoneExitPx));
    assert(params->trackMaxAssocDist == VISION_TRACK_MAX_ASSOC_DIST_DEFAULT);
    assert(params->trackSizeRatioMax == VISION_TRACK_SIZE_RATIO_MAX_DEFAULT);
    assert(params->planningKpVx == PLANNING_KP_VX_DEFAULT);
    assert(params->planningKpVy == PLANNING_KP_VY_DEFAULT);
    assert(params->core3PlanningKpWz == CORE3_PLANNING_KP_WZ_DEFAULT);
    assert(params->core4PlanningKpWz == CORE4_PLANNING_KP_WZ_DEFAULT);
    assert(params->planningDeadzoneEnterPx == PLANNING_DEADZONE_ENTER_DEFAULT);
    assert(params->planningDeadzoneExitPx == PLANNING_DEADZONE_EXIT_DEFAULT);
    revision = visionParamsGetRevision();
    committed = *params;
    committed.exposure++;
    assert(visionParamsCommit(&committed) != 0u);
    assert(visionParamsGetRevision() != revision);
    visionParamsGetActive(&committed);
    assert(committed.exposure == params->exposure);

    committed.exposure = 100u;
    committed.planningKpVx = 1.25f;
    assert(visionParamsCommit(&committed) != 0u);
    menuSyncFromParams();
    loaded = committed;
    loaded.exposure = 200u;
    loaded.planningKpVx = 2.5f;
    assert(visionParamsCommit(&loaded) != 0u); /* 模拟联合 LOAD 整包替换。 */
    menuSyncFromParams();                     /* 解锁后按 revision 刷新菜单工作副本。 */
    exposureF += 1.0f;
    applyVisionLocal();
    visionParamsGetActive(&loaded);
    assert(loaded.exposure == 201u);
    assert(loaded.planningKpVx == 2.5f);
    return 0;
}
