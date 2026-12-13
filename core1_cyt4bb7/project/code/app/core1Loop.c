#include "core1Loop.h"
#include "paramSyncOwnerService.h"
#include "paramSyncObserverRouter.h"

#include <string.h>
#include <math.h>

#include "zf_driver_pit.h"

#include "image.h"
#include "visionParams.h"
#include "menu.h"
#include "rgbStatusLed.h"
#include "beaconNavigator.h"
#include "takeoffMotionGate.h"
#include "core0PoseSupervisor.h"
#include "beaconTargetContinuity.h"
#include "coreDataTransfer.h"
#include "configBeaconFusion.h"
#include "configBeaconPlanning.h"
#include "core3LinkCore1.h"
#include "core4LinkCore1.h"
#include "uartLinkProto.h"
#include "core1KvmRouter.h"
#include "menuKeyRemote.h"
#include "core1ContinuityIdentity.h"
#include "core1NavigationDecision.h"
#include "observerOverlayPoseMapping.h"

#include "zf_driver_flash.h"

typedef char core1PlanSearchStateMustMatch[((uint8_t) BEACON_NAV_SEARCH == CORE1_PLAN_STATE_SEARCH) ? 1 : -1];

#define CORE1_CORE0_SAFETY_DISARMED (0u)

/*
 * core1 cm_7_1 主循环调度。视觉管线 + 远程菜单系统(IPS114) + RGB 状态灯。
 *   processInit  → imageInit + visionParamsLoad(flash) + menuInit + rgbStatusLedInit
 *   pitProcess0  → menuPitTick + rgbStatusLedUpdate(PIT_CH2 10ms: 按键扫描 + 灯动效, 轻量)
 *   whileProcess → KVM Ingress + menuServiceInput + imageProcess/规划 + menuTick + KVM Finalize
 * 显示由菜单统一接管(发车页即全屏信标图); 原 beaconDisplay 已移除。
 * RGB 灯反映两核(core0+core1)综合状态, 详见 rgbStatusLed.c。
 */

typedef struct
{
    volatile uint32_t tickMs; /* PIT 单写，前台只读 */
    volatile uint16_t beaconCount;
    volatile uint8_t initReady;
    uint32_t planLastStepMs;
    uint32_t planSeq;
    planToLinkStruct planTx;
    uint8_t planForceStep;
    uint8_t lastDetectMode;
    uint8_t localObservationPending;
    uint32_t localObservationTickMs;
    uint32_t localObservationRevision;
    uint32_t localObservationHash;
    uint8_t localObservationDetectMode;
    uint32_t core3OverlaySeq;
    uint32_t core4OverlaySeq;
    uint32_t core3OverlayLastQueueMs;
    uint32_t core4OverlayLastQueueMs;
    uint32_t core3TrackerFrameSeq;
    uint32_t core4TrackerFrameSeq;
    uint32_t readyStableStartMs;
    uint8_t systemPhase;
    uint8_t rejoinBarrierPending;
    uint8_t rejoinBarrierActive;
    uint8_t standalone;
    uint8_t cameraReady;
    beaconControlCandidate displayTarget;
    core1ContinuityIdentityState continuityIdentity;
    /* 大轨迹DTO由编排owner持有，避免每个10ms规划拍把101条本地轨迹和两份
     * 32条远端轨迹同时压入8KiB栈；对其它owner仍只通过snapshot/Step facade交互。 */
    imageObservationSnapshotStruct observation;
} core1RuntimeContextStruct;

static core1RuntimeContextStruct runtimeContext;
static beaconTargetContinuity runtimeTargetContinuity;
static beaconTargetContinuity runtimeDisplayContinuity;
static beaconConfirmedStruct runtimeCore3Tracks[OBSERVER_LINK_MAX_TRACKS];
static beaconConfirmedStruct runtimeCore4Tracks[OBSERVER_LINK_MAX_TRACKS];
static void core1ContinuityReset(void)
{
    beaconTargetContinuityInit(&runtimeTargetContinuity);
    beaconTargetContinuityInit(&runtimeDisplayContinuity);
}

static uint8_t continuityConfigIdentityValid(
    const observerLinkCore1EndpointStatus *status)
{
    if (status == NULL) return 0u;
    return (uint8_t) ((status->online != 0u) &&
                      (status->protocolCompatible != 0u) &&
                      (status->planningCompatible != 0u) &&
                      (status->configCompatible != 0u) &&
                      (status->configAckStatus == OBSERVER_LINK_CONFIG_APPLIED) &&
                      (status->configAckRevision == status->desiredRevision) &&
                      (status->configAckHash == status->desiredHash) &&
                      (status->appliedMode == status->desiredMode));
}

static void core1ContinuityObserveIdentity(
    const core3LinkCore1Status *core3,
    const core4LinkCore1Status *core4,
    uint8_t launched)
{
    core1ContinuityIdentityInput input;
    if ((core3 == NULL) || (core4 == NULL)) return;
    memset(&input, 0, sizeof(input));
    input.launched = launched;
    input.core3ConfigValid = continuityConfigIdentityValid(core3);
    input.core4ConfigValid = continuityConfigIdentityValid(core4);
    input.core3Session = core3->peerSession;
    input.core4Session = core4->peerSession;
    input.core3Revision = core3->desiredRevision;
    input.core4Revision = core4->desiredRevision;
    input.core3Hash = core3->desiredHash;
    input.core4Hash = core4->desiredHash;
    (void) core1ContinuityIdentityApply(&runtimeContext.continuityIdentity,
        &input, &runtimeTargetContinuity,
        &runtimeContext.rejoinBarrierPending,
        &runtimeContext.planForceStep);
}

static uint16_t adaptObserverTracks(const observerLinkPlanningTrackSnapshot *wire,
    uint8_t expectedSource,
    beaconConfirmedStruct *tracks)
{
    uint8_t i;
    if ((wire == NULL) || (tracks == NULL) || (wire->valid == 0u) ||
        (wire->sourceId != expectedSource) ||
        (wire->retainedCount > OBSERVER_LINK_MAX_TRACKS)) return 0u;
    memset(tracks, 0, sizeof(runtimeCore4Tracks));
    for (i = 0u; i < wire->retainedCount; i++)
    {
        tracks[i].centerX = wire->tracks[i].centerX;
        tracks[i].centerY = wire->tracks[i].centerY;
        tracks[i].predX = wire->tracks[i].predX;
        tracks[i].predY = wire->tracks[i].predY;
        tracks[i].size = wire->tracks[i].size;
        tracks[i].predSize = wire->tracks[i].predSize;
        tracks[i].trackId = wire->tracks[i].trackId;
        tracks[i].misses = wire->tracks[i].misses;
        tracks[i].fresh = (wire->tracks[i].flags &
                              OBSERVER_LINK_TRACK_FLAG_FRESH)
                              ? 1u
                              : 0u;
        tracks[i].flags = wire->tracks[i].flags;
        tracks[i].frameSeq = wire->trackerFrameSeq;
        tracks[i].velX = (float) wire->tracks[i].velXQ7 / 128.0f;
        tracks[i].velY = (float) wire->tracks[i].velYQ7 / 128.0f;
        tracks[i].areaVel = (float) wire->tracks[i].areaVelQ0;
    }
    return wire->retainedCount;
}

#define CORE1_INITIAL_LINK_WAIT_MS (2000u)
#define CORE1_REJOIN_STABLE_MS     (2000u)

#define runtimeInitReady                  runtimeContext.initReady
#define runtimeBeaconCount                runtimeContext.beaconCount
#define runtimeTickMs                     runtimeContext.tickMs
#define runtimePlanLastStepMs             runtimeContext.planLastStepMs
#define runtimePlanForceStep              runtimeContext.planForceStep
#define runtimePlanSeq                    runtimeContext.planSeq
#define runtimePlanTx                     runtimeContext.planTx
#define runtimeLastDetectMode             runtimeContext.lastDetectMode
#define runtimeLocalObservationPending    runtimeContext.localObservationPending
#define runtimeLocalObservationTickMs     runtimeContext.localObservationTickMs
#define runtimeLocalObservationRevision   runtimeContext.localObservationRevision
#define runtimeLocalObservationHash       runtimeContext.localObservationHash
#define runtimeLocalObservationDetectMode runtimeContext.localObservationDetectMode

typedef char core3_source_core1_wire_assert[(BEACON_SOURCE_CORE1 == OBSERVER_LINK_SOURCE_CORE1) ? 1 : -1];
typedef char core3_source_core3_wire_assert[(BEACON_SOURCE_CORE3 == OBSERVER_LINK_SOURCE_CORE3) ? 1 : -1];
typedef char core4_source_core4_wire_assert[(BEACON_SOURCE_CORE4 == OBSERVER_LINK_SOURCE_CORE4) ? 1 : -1];
typedef struct
{
    uint8_t active;
    uint8_t source;
    uint8_t faultClass;
    uint8_t inhibit;
} requiredVisionSnapshot;

typedef struct
{
    uint32_t revision;
    uint32_t changedTickMs;
} observerConfigGrace;

static observerConfigGrace g_core3ConfigGrace;
static observerConfigGrace g_core4ConfigGrace;

static uint8_t signValid(int8_t value)
{
    return (uint8_t) ((value == 1) || (value == -1));
}

static uint8_t sourceCalibrationValid(const visionParamsStruct *params,
    uint8_t source)
{
    if (params == NULL) return 0u;
    if (source == REQUIRED_VISION_SOURCE_CORE1)
    {
        return (uint8_t) (isfinite(params->c1Core0PoseOffsetX) &&
                          isfinite(params->c1Core0PoseOffsetY) &&
                          isfinite(params->planningKpVx) && isfinite(params->planningKpVy) &&
                          signValid(params->planningVxSign) &&
                          signValid(params->planningVySign) && signValid(params->planningWzSign));
    }
    if (source == REQUIRED_VISION_SOURCE_CORE3)
    {
        return (uint8_t) (isfinite(params->core3CenterX) &&
                          isfinite(params->core3CenterY) &&
                          (params->core3CenterX >= 0.0f) && (params->core3CenterX < 188.0f) &&
                          (params->core3CenterY >= 0.0f) && (params->core3CenterY < 120.0f) &&
                          isfinite(params->core3Scale) &&
                          (params->core3Scale >= CORE3_CALIBRATION_SCALE_MIN) &&
                          (params->core3Scale <= CORE3_CALIBRATION_SCALE_MAX) &&
                          isfinite(params->core3MountYawRad) &&
                          (params->core3MountYawRad >= CORE3_CALIBRATION_YAW_RAD_MIN) &&
                          (params->core3MountYawRad <= CORE3_CALIBRATION_YAW_RAD_MAX) &&
                          (params->core3MirrorX <= 1u) &&
                          signValid(params->core3ErrorFwdSign) &&
                          signValid(params->core3ErrorRightSign) &&
                          isfinite(params->core3Core0PoseOffsetX) &&
                          isfinite(params->core3Core0PoseOffsetY) &&
                           isfinite(params->core3PlanningKpVx) &&
                           isfinite(params->core3PlanningKpVy) &&
                           isfinite(params->core3PlanningKpWz) &&
                           signValid(params->core3PlanningVxSign) &&
                           signValid(params->core3PlanningVySign) &&
                           signValid(params->core3PlanningWzSign));
    }
    return (uint8_t) (isfinite(params->core4CenterX) &&
                      isfinite(params->core4CenterY) &&
                      (params->core4CenterX >= 0.0f) && (params->core4CenterX < 188.0f) &&
                      (params->core4CenterY >= 0.0f) && (params->core4CenterY < 120.0f) &&
                      isfinite(params->core4Scale) &&
                      (params->core4Scale >= CORE3_CALIBRATION_SCALE_MIN) &&
                      (params->core4Scale <= CORE3_CALIBRATION_SCALE_MAX) &&
                      isfinite(params->core4MountYawRad) &&
                      (params->core4MountYawRad >= CORE3_CALIBRATION_YAW_RAD_MIN) &&
                      (params->core4MountYawRad <= CORE3_CALIBRATION_YAW_RAD_MAX) &&
                      (params->core4MirrorX <= 1u) &&
                      signValid(params->core4ErrorFwdSign) &&
                      signValid(params->core4ErrorRightSign) &&
                      isfinite(params->core4Core0PoseOffsetX) &&
                      isfinite(params->core4Core0PoseOffsetY) &&
                       isfinite(params->core4PlanningKpVx) &&
                       isfinite(params->core4PlanningKpVy) &&
                       isfinite(params->core4PlanningKpWz) &&
                       signValid(params->core4PlanningVxSign) &&
                       signValid(params->core4PlanningVySign) &&
                       signValid(params->core4PlanningWzSign));
}

static requiredVisionSnapshot observerRequiredFault(
    const observerLinkCore1EndpointStatus *link,
    observerConfigGrace *grace,
    uint8_t source)
{
    requiredVisionSnapshot fault = {0u, 0u, 0u, 0u};
    uint8_t configApplied;
    if (link->desiredRevision != grace->revision)
    {
        grace->revision = link->desiredRevision;
        grace->changedTickMs = runtimeTickMs;
    }
    fault.active = 1u;
    fault.source = source;
    if (link->online == 0u) fault.faultClass = REQUIRED_VISION_FAULT_LINK;
    else if ((link->protocolCompatible == 0u) ||
             (link->planningCompatible == 0u) ||
             (link->algorithmsReady == 0u))
        fault.faultClass = REQUIRED_VISION_FAULT_PROTOCOL;
    else if (link->configProviderValid == 0u)
        fault.faultClass = REQUIRED_VISION_FAULT_CALIBRATION;
    else
    {
        configApplied = (uint8_t) ((link->configCompatible != 0u) &&
                                   (link->configAckStatus == OBSERVER_LINK_CONFIG_APPLIED) &&
                                   (link->configAckRevision == link->desiredRevision) &&
                                   (link->configAckHash == link->desiredHash) &&
                                   (link->appliedMode == link->desiredMode));
        if (configApplied == 0u)
        {
            if ((uint32_t) (runtimeTickMs - grace->changedTickMs) < 600u)
            {
                fault.faultClass = REQUIRED_VISION_FAULT_NONE;
                fault.inhibit = 1u;
            }
            else
                fault.faultClass = REQUIRED_VISION_FAULT_CONFIG;
        }
        else if ((link->healthValid == 0u) ||
                 (link->health.ownerSession != link->localSession) ||
                 ((uint32_t) (runtimeTickMs - link->healthTickMs) >= 600u) ||
                 ((link->health.flags & OBSERVER_LINK_HEALTH_FLAG_BRIDGE_FRESH) == 0u) ||
                 (link->health.bridgeAgeMs >= 600u))
            fault.faultClass = REQUIRED_VISION_FAULT_BRIDGE;
        else if ((link->health.cameraState != OBSERVER_LINK_CAMERA_RUNNING) ||
                 ((link->health.flags & OBSERVER_LINK_HEALTH_FLAG_FRAME_FRESH) == 0u) ||
                 (link->health.frameAgeMs >= 200u))
            fault.faultClass = REQUIRED_VISION_FAULT_CAMERA;
        else
            fault.faultClass = REQUIRED_VISION_FAULT_NONE;
    }
    if (fault.faultClass == REQUIRED_VISION_FAULT_NONE) fault.active = 0u;
    return fault;
}

static requiredVisionSnapshot core1RequiredVisionFault(void)
{
    requiredVisionSnapshot fault = {0u, 0u, 0u, 0u};
    requiredVisionSnapshot core3Fault;
    requiredVisionSnapshot core4Fault;
    core3LinkCore1Status core3;
    core4LinkCore1Status core4;
    visionParamsStruct params;
    visionParamsGetActive(&params);
    if (sourceCalibrationValid(&params, REQUIRED_VISION_SOURCE_CORE1) == 0u)
    {
        fault.active = 1u;
        fault.source = REQUIRED_VISION_SOURCE_CORE1;
        fault.faultClass = REQUIRED_VISION_FAULT_CALIBRATION;
        return fault;
    }
    if (sourceCalibrationValid(&params, REQUIRED_VISION_SOURCE_CORE3) == 0u)
    {
        fault.active = 1u;
        fault.source = REQUIRED_VISION_SOURCE_CORE3;
        fault.faultClass = REQUIRED_VISION_FAULT_CALIBRATION;
        return fault;
    }
    if (sourceCalibrationValid(&params, REQUIRED_VISION_SOURCE_CORE4) == 0u)
    {
        fault.active = 1u;
        fault.source = REQUIRED_VISION_SOURCE_CORE4;
        fault.faultClass = REQUIRED_VISION_FAULT_CALIBRATION;
        return fault;
    }
    if ((runtimeContext.cameraReady == 0u) ||
        ((uint32_t) (runtimeTickMs - runtimeLocalObservationTickMs) >= 200u))
    {
        fault.active = 1u;
        fault.source = REQUIRED_VISION_SOURCE_CORE1;
        fault.faultClass = REQUIRED_VISION_FAULT_CAMERA;
        return fault;
    }
    core3LinkCore1GetStatus(&core3);
    core3Fault = observerRequiredFault(&core3, &g_core3ConfigGrace,
        REQUIRED_VISION_SOURCE_CORE3);
    if (core3Fault.active != 0u) return core3Fault;
    core4LinkCore1GetStatus(&core4);
    core4Fault = observerRequiredFault(&core4, &g_core4ConfigGrace,
        REQUIRED_VISION_SOURCE_CORE4);
    if (core4Fault.active != 0u) return core4Fault;
    if (core3Fault.inhibit != 0u) return core3Fault;
    return core4Fault;
}

static uint8_t core1RuntimeRequiredLinksReady(core1SystemFactsSnapshot *factsOut)
{
    core1SystemFactsSnapshot facts;
    requiredVisionSnapshot visionFault;
    uint8_t ready;
    core1KvmRouterGetSystemFacts(&facts);
    ready = (uint8_t) ((facts.ready != 0u) &&
                       (facts.linkUp != 0u) && (facts.core0StatusValid != 0u) &&
                       (facts.core2LinkLost == 0u));
    visionFault = core1RequiredVisionFault();
    if ((visionFault.active != 0u) || (visionFault.inhibit != 0u)) ready = 0u;
    if (factsOut != NULL) *factsOut = facts;
    return ready;
}

static void core1RuntimeUpdateSystemPhase(void)
{
    uint8_t ready = core1RuntimeRequiredLinksReady(NULL);
    if (runtimeContext.systemPhase == OBSERVER_LINK_SYSTEM_PHASE_LINK_WAIT)
    {
        if (ready != 0u)
        {
            runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_HOME;
            runtimeContext.standalone = 0u;
        }
        else if (runtimeTickMs >= CORE1_INITIAL_LINK_WAIT_MS)
        {
            runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_STANDALONE;
            runtimeContext.standalone = 1u;
        }
        return;
    }
    if (runtimeContext.standalone == 0u)
    {
        if (ready == 0u)
        {
            runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_STANDALONE;
            runtimeContext.standalone = 1u;
            runtimeContext.readyStableStartMs = 0u;
        }
        return;
    }
    if (ready == 0u)
    {
        runtimeContext.readyStableStartMs = 0u;
        runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_STANDALONE;
        return;
    }
    if (runtimeContext.readyStableStartMs == 0u)
    {
        runtimeContext.readyStableStartMs = runtimeTickMs;
    }
    runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_REJOIN;
    if ((uint32_t) (runtimeTickMs - runtimeContext.readyStableStartMs) >=
        CORE1_REJOIN_STABLE_MS)
    {
        /* 只复位规划动态历史，不重初始化相机、UART、屏幕、参数或PIT。 */
        core3LinkCore1FencePlanningFacts();
        core4LinkCore1FencePlanningFacts();
        beaconNavigatorResetForRejoin();
        core1ContinuityReset();
        core1ContinuityIdentityReset(&runtimeContext.continuityIdentity);
        runtimeLocalObservationPending = 0u;
        runtimePlanForceStep = 1u;
        runtimeContext.rejoinBarrierPending = 1u;
        runtimeContext.standalone = 0u;
        runtimeContext.readyStableStartMs = 0u;
        /* REJOIN保持到零输出屏障拍已实际发布；不能提前向UI宣称HOME。 */
        runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_REJOIN;
    }
}

static uint8_t overlayPixel(float value, uint16_t limit, uint16_t *out)
{
    if ((out == NULL) || (!isfinite(value)) || (value < 0.0f) ||
        (value > (float) (limit - 1u))) return 0u;
    *out = (uint16_t) (value + 0.5f);
    return 1u;
}

typedef struct
{
    uint8_t sourceId;
    uint8_t mirrorX;
    uint8_t geometryMode;
    int8_t errorFwdSign;
    int8_t errorRightSign;
    float centerX;
    float centerY;
    float poseOffsetX;
    float poseOffsetY;
    float scale;
    float mountYawRad;
    float bodyHeadingRad;
} observerOverlayProfile;

static uint8_t observerOverlayProfileGet(const visionParamsStruct *params,
    uint8_t sourceId, observerOverlayProfile *profile)
{
    if ((params == NULL) || (profile == NULL) ||
        ((sourceId != OBSERVER_LINK_SOURCE_CORE3) &&
            (sourceId != OBSERVER_LINK_SOURCE_CORE4))) return 0u;
    memset(profile, 0, sizeof(*profile));
    profile->sourceId = sourceId;
    if (sourceId == OBSERVER_LINK_SOURCE_CORE4)
    {
        profile->geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING;
        profile->centerX = params->core4CenterX;
        profile->centerY = params->core4CenterY;
        profile->poseOffsetX = params->core4Core0PoseOffsetX;
        profile->poseOffsetY = params->core4Core0PoseOffsetY;
        profile->scale = params->core4Scale;
        profile->mountYawRad = params->core4MountYawRad;
        profile->mirrorX = params->core4MirrorX;
        profile->errorFwdSign = params->core4ErrorFwdSign;
        profile->errorRightSign = params->core4ErrorRightSign;
    }
    else
    {
        profile->geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED;
        profile->centerX = params->core3CenterX;
        profile->centerY = params->core3CenterY;
        profile->poseOffsetX = params->core3Core0PoseOffsetX;
        profile->poseOffsetY = params->core3Core0PoseOffsetY;
        profile->scale = params->core3Scale;
        profile->mountYawRad = params->core3MountYawRad;
        profile->mirrorX = params->core3MirrorX;
        profile->errorFwdSign = params->core3ErrorFwdSign;
        profile->errorRightSign = params->core3ErrorRightSign;
    }
    return (uint8_t) (isfinite(profile->centerX) && isfinite(profile->centerY) &&
                      isfinite(profile->poseOffsetX) && isfinite(profile->poseOffsetY) &&
                      isfinite(profile->scale) && isfinite(profile->mountYawRad) &&
                      (profile->centerX >= 0.0f) && (profile->centerX < 188.0f) &&
                      (profile->centerY >= 0.0f) && (profile->centerY < 120.0f) &&
                      (profile->scale >= CORE3_CALIBRATION_SCALE_MIN) &&
                      (profile->scale <= CORE3_CALIBRATION_SCALE_MAX) &&
                      (profile->mountYawRad >= CORE3_CALIBRATION_YAW_RAD_MIN) &&
                      (profile->mountYawRad <= CORE3_CALIBRATION_YAW_RAD_MAX) &&
                      (profile->mirrorX <= 1u) &&
                      ((profile->errorFwdSign == 1) || (profile->errorFwdSign == -1)) &&
                      ((profile->errorRightSign == 1) || (profile->errorRightSign == -1)));
}

static uint8_t bodyErrorToObserverVector(const observerOverlayProfile *profile,
    float errFwd, float errRight, float *u, float *v)
{
    beaconSourceProfile sourceProfile;
    if ((profile == NULL) || (u == NULL) || (v == NULL) ||
        (!isfinite(errFwd)) || (!isfinite(errRight))) return 0u;
    memset(&sourceProfile, 0, sizeof(sourceProfile));
    sourceProfile.centerX = profile->centerX;
    sourceProfile.centerY = profile->centerY;
    sourceProfile.scale = profile->scale;
    sourceProfile.mountYawRad = profile->mountYawRad;
    sourceProfile.bodyHeadingRad = profile->bodyHeadingRad;
    sourceProfile.mirrorX = profile->mirrorX;
    sourceProfile.errorFwdSign = profile->errorFwdSign;
    sourceProfile.errorRightSign = profile->errorRightSign;
    sourceProfile.geometryMode = profile->geometryMode;
    return beaconTargetContinuityBodyToObserver(&sourceProfile,
        errFwd, errRight, u, v);
}

static uint8_t bodyErrorToObserverPixel(const observerOverlayProfile *profile,
    float centerX, float centerY, float errFwd, float errRight,
    uint16_t *x, uint16_t *y)
{
    float u;
    float v;
    if (bodyErrorToObserverVector(profile, errFwd, errRight, &u, &v) == 0u)
        return 0u;
    return (uint8_t) (overlayPixel(centerX + u / profile->scale, 188u, x) &&
                      overlayPixel(centerY + v / profile->scale, 120u, y));
}

static void publishObserverViewOverlay(uint8_t observerSource,
    const beaconNavigatorSnapshotStruct *nav)
{
    observerLinkCore1EndpointStatus link;
    observerLinkViewOverlay overlay;
    observerOverlayProfile profile;
    visionParamsStruct params;
    float centerX;
    float centerY;
    observerOverlayPoseMapping poseMapping;
    uint32_t sourceFrameSeq;
    uint32_t *overlaySeq;
    uint32_t *lastQueueMs;

    if (nav == NULL) return;
    if (observerSource == OBSERVER_LINK_SOURCE_CORE4)
    {
        overlaySeq = &runtimeContext.core4OverlaySeq;
        lastQueueMs = &runtimeContext.core4OverlayLastQueueMs;
        sourceFrameSeq = runtimeContext.core4TrackerFrameSeq;
        core4LinkCore1GetStatus(&link);
    }
    else
    {
        overlaySeq = &runtimeContext.core3OverlaySeq;
        lastQueueMs = &runtimeContext.core3OverlayLastQueueMs;
        sourceFrameSeq = runtimeContext.core3TrackerFrameSeq;
        core3LinkCore1GetStatus(&link);
    }
    if ((uint32_t) (runtimeTickMs - *lastQueueMs) < 100u) return;
    if ((link.online == 0u) || (link.protocolCompatible == 0u) ||
        (link.configAckStatus != OBSERVER_LINK_CONFIG_APPLIED) ||
        (link.configAckRevision != link.desiredRevision) ||
        (link.configAckHash != link.desiredHash) ||
        (link.appliedMode != link.desiredMode)) return;
    visionParamsGetActive(&params);
    if (observerOverlayProfileGet(&params, observerSource, &profile) == 0u) return;
    if (profile.geometryMode == BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING)
        profile.bodyHeadingRad = nav->poseHeadingRad;
    centerX = (nav->poseValid != 0u) ? nav->poseRawX + profile.poseOffsetX : profile.centerX;
    centerY = (nav->poseValid != 0u) ? nav->poseRawY + profile.poseOffsetY : profile.centerY;
    if ((!isfinite(centerX)) || (!isfinite(centerY))) return;

    memset(&overlay, 0, sizeof(overlay));
    overlay.overlaySeq = ++(*overlaySeq);
    if (overlay.overlaySeq == 0u) overlay.overlaySeq = ++(*overlaySeq);
    overlay.sourceFrameSeq = sourceFrameSeq;
    overlay.ownerSession = link.localSession;
    overlay.configRevision = link.desiredRevision;
    overlay.configHash = link.desiredHash;
    overlay.detectMode = link.desiredMode;
    overlay.flags = OBSERVER_LINK_OVERLAY_FLAG_VALID;

    if (overlayPixel(centerX, 188u, &overlay.activeCenterX) &&
        overlayPixel(centerY, 120u, &overlay.activeCenterY))
    {
        overlay.flags |= OBSERVER_LINK_OVERLAY_FLAG_CENTER;
        if (isfinite(params.planningDeadzoneEnterPx) &&
            isfinite(params.planningDeadzoneExitPx) &&
            (profile.scale > 0.0f))
        {
            float enterRadius = params.planningDeadzoneEnterPx / profile.scale;
            float exitRadius = params.planningDeadzoneExitPx / profile.scale;
            if ((enterRadius >= 0.0f) && (enterRadius <= 188.0f) &&
                (exitRadius >= 0.0f) && (exitRadius <= enterRadius))
            {
                overlay.deadzoneEnterRadius = (uint16_t) (enterRadius + 0.5f);
                overlay.deadzoneExitRadius = (uint16_t) (exitRadius + 0.5f);
                overlay.flags |= OBSERVER_LINK_OVERLAY_FLAG_DEADZONE;
            }
        }
    }

    if ((sourceFrameSeq != 0u) &&
        (nav->targetValid != 0u) &&
        (nav->targetTrackId != 0u) && (nav->targetSize <= 22560u))
    {
        uint8_t selectedOk;
        if (nav->sourceId == observerSource)
        {
            selectedOk = (uint8_t) (overlayPixel((float) nav->controlX, 188u,
                                        &overlay.selectedX) &&
                                    overlayPixel((float) nav->controlY, 120u,
                                        &overlay.selectedY));
        }
        else
        {
            selectedOk = (uint8_t) (((profile.geometryMode !=
                                         BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING) ||
                                        ((nav->poseHeadingValid != 0u) && isfinite(profile.bodyHeadingRad))) &&
                                    bodyErrorToObserverPixel(&profile, centerX, centerY,
                                        nav->errFwd, nav->errRight, &overlay.selectedX, &overlay.selectedY));
        }
        if (selectedOk != 0u)
        {
            overlay.selectedTrackId = nav->targetTrackId;
            overlay.selectedSize = nav->targetSize;
            overlay.selectedFlags = (nav->targetHolding != 0u) ? OBSERVER_LINK_OVERLAY_SELECTED_COAST : OBSERVER_LINK_OVERLAY_SELECTED_FRESH;
            overlay.flags |= OBSERVER_LINK_OVERLAY_FLAG_SELECTED;
        }
    }

    observerOverlayPoseMap(nav->poseRawX, nav->poseRawY,
        profile.poseOffsetX, profile.poseOffsetY, nav->poseValid,
        nav->poseHeadingRad, nav->poseHeadingValid, &poseMapping);
    if (poseMapping.poseMapped != 0u)
    {
        overlay.poseX = poseMapping.x;
        overlay.poseY = poseMapping.y;
        overlay.poseFlags = nav->poseHolding ? OBSERVER_LINK_OVERLAY_POSE_HOLD : OBSERVER_LINK_OVERLAY_POSE_FRESH;
        overlay.flags |= OBSERVER_LINK_OVERLAY_FLAG_POSE;
        if (poseMapping.headingMapped != 0u)
        {
            overlay.poseHeadingQ8 = poseMapping.headingQ8;
            overlay.poseFlags |= OBSERVER_LINK_OVERLAY_POSE_HEADING_VALID;
            if (nav->poseHeadingHolding != 0u)
            {
                overlay.poseFlags &= (uint8_t) ~OBSERVER_LINK_OVERLAY_POSE_FRESH;
                overlay.poseFlags |= OBSERVER_LINK_OVERLAY_POSE_HOLD;
            }
        }
    }

    if (((observerSource == OBSERVER_LINK_SOURCE_CORE4) ? core4LinkCore1QueueViewOverlay(&overlay, runtimeTickMs) : core3LinkCore1QueueViewOverlay(&overlay, runtimeTickMs)) != 0u)
        *lastQueueMs = runtimeTickMs;
}

void processInit(void)
{
    visionParamsStruct params;
    paramSyncOwnerServiceInit();
    /* PIT_CH2 10ms: 菜单按键扫描 + 刷新计数(对齐 core0 menuPitTick; PIT_CH1 留给图像/通用)。
     * cm_7_1 用 PIT_CH2, 不与飞控核(cm_7_0)的 CH0/CH1 跨核争用。 */
    pit_ms_init(PIT_CH2, 10u);

    /* 信标视觉管线初始化(mt9v03x + DetectMode 检测器 + 跟踪)。失败不阻塞主循环。 */
    runtimeContext.cameraReady = imageInit();

    /* 视觉参数: flash 加载(校验失败回退默认)→热重载到 DetectMode/track。
     * 须在 imageInit(已建两套检测默认配置)之后, 覆盖其默认阈值。 */
    flash_init();
    visionParamsLoad();
    visionParamsGetActive(&params);
    runtimeLastDetectMode = params.detectMode;

    /* 后/前观察板专线：两实例独立收发，协议状态机均在前台。 */
    core3LinkCore1Init(0u);
    core4LinkCore1Init(0u);
    core1KvmRouterInit(0u);
    paramSyncObserverRouterInit();

    /* 远程菜单(IPS114 占屏 cm_7_1): 上电先等 core0 链路在线才进发车页。 */
    menuInit();
    menuSetInitHealth(runtimeContext.cameraReady ? 0u : 1u, 0u);

    /* RGB 状态灯(P05 三路 PWM, 共阳极, 限亮 30%): 反映两核综合状态, 默认灭。 */
    rgbStatusLedInit();
    rgbStatusLedSetHardwareInitFault(runtimeContext.cameraReady ? 0u : 1u);

    /* 路径规划(beaconNavigator): 复位状态机 + 输出滤波器。须在 imageInit 之后(消费确认信标)。 */
    beaconNavigatorInit();
    beaconTargetContinuityInit(&runtimeTargetContinuity);
    beaconTargetContinuityInit(&runtimeDisplayContinuity);
    core0PoseSupervisorInit();
    takeoffMotionGateInit();
    takeoffMotionGateApplyParams(params.planningPostTakeoffDelayMs);

    runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_LINK_WAIT;
    runtimeContext.readyStableStartMs = 0u;
    runtimeContext.rejoinBarrierPending = 0u;
    runtimeContext.rejoinBarrierActive = 0u;
    core1ContinuityIdentityReset(&runtimeContext.continuityIdentity);
    runtimeContext.standalone = 0u;

    runtimeInitReady = 1u;
}

void pitProcess0(void)
{
    if (!runtimeInitReady) return;

    /* 菜单 10ms tick: 读核间透传按键(menuKeyScan) + 刷新分频。轻量, 渲染在前台。 */
    menuPitTick();

    /* RGB 状态灯 10ms 刷新(稳定节拍软生成闪烁/呼吸): 读本地 + 共享内存 core0 状态, 设三路 PWM。
     * 仅寄存器写 + 共享内存读(DCache invalidate 32B), 轻量, 与 menuKeyScan 同级开销。 */
    rgbStatusLedUpdate(runtimeInitReady, (uint8_t) 0u, runtimeBeaconCount);

    runtimeTickMs += 10u;
}

static void publishCore3ControlStatus(
    const beaconNavigatorSnapshotStruct *navSnapshot)
{
    core3LinkCore1Status linkStatus;
    core4LinkCore1Status core4LinkStatus;
    observerLinkControlStatus status;
    observerLinkControlStatus core4Status;
    core1KvmRouterSnapshot kvm;
    core1SystemFactsSnapshot facts;
    uint8_t core0Up;
    uint8_t core0Parked;
    uint8_t baseReason;
    uint8_t requiredLinksReady;

    memset(&status, 0, sizeof(status));
    core3LinkCore1GetStatus(&linkStatus);
    status.detectMode = runtimeLastDetectMode;
    status.protocolCompatible = linkStatus.protocolCompatible;
    status.algorithmsReady = linkStatus.algorithmsReady;
    status.configCompatible = linkStatus.configCompatible;
    core1KvmRouterGetSnapshot(&kvm);
    status.desiredTarget = kvm.desiredTarget;
    status.ownerTarget = (kvm.inputOwner == UART_LINK_KVM_TARGET_NONE) ? OBSERVER_LINK_KVM_TARGET_NONE : kvm.inputOwner;
    core0Up = menuKeyRemoteLinkUp();
    status.systemPhase = runtimeContext.systemPhase;
    status.systemFlags = 0u;
    if (runtimeContext.systemPhase == OBSERVER_LINK_SYSTEM_PHASE_STANDALONE)
        status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_STANDALONE;
    else if (runtimeContext.systemPhase == OBSERVER_LINK_SYSTEM_PHASE_REJOIN)
        status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_REJOIN;
    requiredLinksReady = core1RuntimeRequiredLinksReady(&facts);
    core0Parked = (uint8_t) ((facts.core0StatusValid != 0u) &&
        (facts.core0SafetyState == CORE1_CORE0_SAFETY_DISARMED) &&
        ((facts.core0StatusFlags & UART_LINK_C0_FLAG_LAUNCHED) == 0u));
    if ((facts.core0StatusFlags & UART_LINK_C0_FLAG_LAUNCHED) != 0u)
        status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_LAUNCHED;
    if ((facts.core0StatusFlags & UART_LINK_C0_FLAG_VEL_VALID) != 0u)
        status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_VEL_VALID;
    if ((requiredLinksReady != 0u) &&
        ((facts.core0StatusFlags & (UART_LINK_C0_FLAG_CM70_READY |
                                       UART_LINK_C0_FLAG_TOF_HEALTHY)) ==
            (UART_LINK_C0_FLAG_CM70_READY | UART_LINK_C0_FLAG_TOF_HEALTHY)))
        status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_LAUNCH_ELIGIBLE;
    if (core0Up == 0u)
    {
        baseReason = OBSERVER_LINK_REASON_CORE0_LINK;
    }
    else if (facts.core2LinkLost != 0u)
    {
        baseReason = OBSERVER_LINK_REASON_CORE2_LINK;
    }
    else if (runtimePlanTx.requiredVisionFault != 0u)
    {
        if (runtimePlanTx.faultClass == REQUIRED_VISION_FAULT_LINK ||
            runtimePlanTx.faultClass == REQUIRED_VISION_FAULT_BRIDGE)
            baseReason = OBSERVER_LINK_REASON_OBSERVER_LINK;
        else if (runtimePlanTx.faultClass == REQUIRED_VISION_FAULT_PROTOCOL)
            baseReason = OBSERVER_LINK_REASON_PROTOCOL;
        else if (runtimePlanTx.faultClass == REQUIRED_VISION_FAULT_CONFIG)
            baseReason = OBSERVER_LINK_REASON_CONFIG;
        else
            baseReason = OBSERVER_LINK_REASON_SAFETY;
    }
    else
    {
        baseReason = OBSERVER_LINK_REASON_NONE;
    }
    status.primaryReason = baseReason;

    /* 观察板本地参数安全门只接受这一份由Core0当前DISARMED事实生成的
     * canonical SAFE DTO。ARMING/TOF_INIT/CLOSED_LOOP及状态无效均发布RUN。 */
    if (core0Parked != 0u)
    {
        status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_SAFE;
        core4Status = status;
        core4LinkCore1GetStatus(&core4LinkStatus);
        core4Status.protocolCompatible = core4LinkStatus.protocolCompatible;
        core4Status.algorithmsReady = core4LinkStatus.algorithmsReady;
        core4Status.configCompatible = core4LinkStatus.configCompatible;
        core3LinkCore1PublishControlStatus(&status, runtimeTickMs);
        core4LinkCore1PublishControlStatus(&core4Status, runtimeTickMs);
        return;
    }

    status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_RUN;
    status.flags = OBSERVER_LINK_CONTROL_FLAG_STATUS_VALID |
        OBSERVER_LINK_CONTROL_FLAG_REQUIRED_VISION;
    if (navSnapshot == NULL)
    {
        core4Status = status;
        core4LinkCore1GetStatus(&core4LinkStatus);
        core4Status.protocolCompatible = core4LinkStatus.protocolCompatible;
        core4Status.algorithmsReady = core4LinkStatus.algorithmsReady;
        core4Status.configCompatible = core4LinkStatus.configCompatible;
        core3LinkCore1PublishControlStatus(&status, runtimeTickMs);
        core4LinkCore1PublishControlStatus(&core4Status, runtimeTickMs);
        return;
    }
    if (runtimePlanTx.valid != 0u)
    {
        status.flags |= OBSERVER_LINK_CONTROL_FLAG_DECISION_VALID;
    }
    if (runtimeContext.rejoinBarrierActive != 0u)
    {
        status.flags |= OBSERVER_LINK_CONTROL_FLAG_BARRIER_REQUIRED;
    }
    if (runtimePlanTx.dispatchEnable != 0u)
    {
        status.flags |= OBSERVER_LINK_CONTROL_FLAG_DISPATCH_ENABLED;
    }
    if (runtimePlanTx.requiredVisionFault == 0u)
    {
        status.flags |= OBSERVER_LINK_CONTROL_FLAG_REMOTE_ELIGIBLE;
    }
    if (core0Up != 0u)
    {
        status.flags |= OBSERVER_LINK_CONTROL_FLAG_CORE0_LINK_UP;
        if (menuKeyRemoteCore2LinkLost() == 0u)
        {
            status.flags |= OBSERVER_LINK_CONTROL_FLAG_CORE2_LINK_UP;
        }
    }
    if (navSnapshot->targetValid != 0u)
    {
        status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_TARGET_VALID;
    }
    if ((core0Up != 0u) && (menuKeyRemoteCore2LinkLost() != 0u))
    {
        status.primaryReason = OBSERVER_LINK_REASON_CORE2_LINK;
    }
    else if (runtimeContext.rejoinBarrierActive != 0u)
    {
        status.primaryReason = OBSERVER_LINK_REASON_BARRIER;
    }
    else if ((runtimePlanTx.valid != 0u) &&
             (runtimePlanTx.dispatchEnable == 0u))
    {
        status.primaryReason = OBSERVER_LINK_REASON_DISPATCH;
    }
    else if (navSnapshot->targetValid == 0u)
    {
        status.primaryReason = OBSERVER_LINK_REASON_TARGET;
    }

    status.activeSource = navSnapshot->sourceId;
    if (runtimePlanTx.beaconSearching != 0u)
    {
        status.activeSource = OBSERVER_LINK_SOURCE_NONE;
        status.controlClass = OBSERVER_LINK_CONTROL_CLASS_SEARCH;
    }
    else if (navSnapshot->targetValid != 0u)
    {
        status.controlClass = (navSnapshot->sourceId == OBSERVER_LINK_SOURCE_CORE1) ? OBSERVER_LINK_CONTROL_CLASS_CORE1_TRACK : OBSERVER_LINK_CONTROL_CLASS_OBSERVER_TRACK;
    }
    else
    {
        status.activeSource = OBSERVER_LINK_SOURCE_NONE;
        status.controlClass = OBSERVER_LINK_CONTROL_CLASS_NONE;
    }

    status.navState = navSnapshot->state;
    status.beaconCount = navSnapshot->beaconCount;
    status.targetX = navSnapshot->controlX;
    status.targetY = navSnapshot->controlY;
    status.targetSize = navSnapshot->targetSize;
    if ((observerLinkQuantizeSigned(navSnapshot->errX, 16.0f,
             -2048.0f, 2047.9375f, &status.errXQ4) == 0u) ||
        (observerLinkQuantizeSigned(navSnapshot->errY, 16.0f,
             -2048.0f, 2047.9375f, &status.errYQ4) == 0u))
    {
        status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_RUN;
        status.activeSource = OBSERVER_LINK_SOURCE_NONE;
        status.controlClass = OBSERVER_LINK_CONTROL_CLASS_NONE;
        status.flags = OBSERVER_LINK_CONTROL_FLAG_STATUS_VALID |
            OBSERVER_LINK_CONTROL_FLAG_REQUIRED_VISION;
        status.navState = 0u;
        status.beaconCount = 0u;
        status.targetX = 0u;
        status.targetY = 0u;
        status.targetSize = 0u;
        status.errXQ4 = 0;
        status.errYQ4 = 0;
        status.systemPhase = runtimeContext.systemPhase;
        status.primaryReason = baseReason;
        status.desiredTarget = kvm.desiredTarget;
        status.ownerTarget = (kvm.inputOwner == UART_LINK_KVM_TARGET_NONE) ? OBSERVER_LINK_KVM_TARGET_NONE : kvm.inputOwner;
    }
    core4Status = status;
    core4LinkCore1GetStatus(&core4LinkStatus);
    core4Status.protocolCompatible = core4LinkStatus.protocolCompatible;
    core4Status.algorithmsReady = core4LinkStatus.algorithmsReady;
    core4Status.configCompatible = core4LinkStatus.configCompatible;
    core3LinkCore1PublishControlStatus(&status, runtimeTickMs);
    core4LinkCore1PublishControlStatus(&core4Status, runtimeTickMs);
}

void whileProcess(void)
{
    if (!runtimeInitReady) return;

    core3LinkCore1Poll(runtimeTickMs);
    core4LinkCore1Poll(runtimeTickMs);
    paramSyncObserverRouterPoll(runtimeTickMs);
    core1KvmRouterIngress(runtimeTickMs);
    core3LinkCore1FlushControl(runtimeTickMs);
    core4LinkCore1FlushControl(runtimeTickMs);
    {
        core1SystemFactsSnapshot facts;
        core1KvmRouterGetSystemFacts(&facts);
        rgbStatusLedPublishCore0Facts(facts.ready, facts.linkUp,
            facts.core0StatusValid, facts.core0SafetyState,
            facts.core0StatusFlags, facts.core0RgbIntent);
    }
    /* KVM事实进入后立即消费按键；屏幕与Flash副作用仍留在循环尾。 */
    menuServiceInput();
    /* 菜单动作一旦提交即生成终态ACK，不等待视觉、规划或IPS114同步绘制。 */
    core1KvmRouterFinalize(runtimeTickMs);
    core3LinkCore1FlushControl(runtimeTickMs);
    /* 同一surface的选项/数值变化立即脏区绘制，避免等待本拍重视觉；不清屏、不写Flash。 */
    menuRenderInputFeedback();
    core1RuntimeUpdateSystemPhase();

    if (runtimeLastDetectMode != imageGetDetectMode())
    {
        runtimeLastDetectMode = imageGetDetectMode();
        runtimeBeaconCount = 0u;
        runtimeLocalObservationPending = 0u;
        beaconNavigatorInit();
        core1ContinuityReset();
        runtimeContext.rejoinBarrierPending = 1u;
        runtimePlanForceStep = 1u;
    }

    /* 前台跑信标视觉管线：取帧→BinaryCC→时间一致性跟踪。
     * 连通域/Hu 计算必须在前台，绝不进 PIT ISR。 */
    if ((runtimeContext.cameraReady != 0u) && imageProcess())
    {
        visionParamsStruct frameParams;
        imageGetObservationSnapshot(&runtimeContext.observation);
        visionParamsGetActive(&frameParams);
        runtimeBeaconCount = 0u;
        for (uint16_t i = 0u; i < runtimeContext.observation.count; i++)
        {
            if ((runtimeContext.observation.tracks[i].flags &
                    BEACON_CONFIRMED_FLAG_BORDER_REJECTED) == 0u)
                runtimeBeaconCount++;
        }
        runtimeLocalObservationPending = 1u;
        runtimeLocalObservationTickMs = runtimeTickMs;
        runtimeLocalObservationRevision = frameParams.sharedConfigRevision;
        runtimeLocalObservationHash = frameParams.sharedConfigHash;
        runtimeLocalObservationDetectMode = frameParams.detectMode;
    }

    /* 路径规划 10ms 节拍: 取最新确认信标 → beaconNavigator(选目标→误差→控制律→整形)
     * → 写跨核反向区(planRegion)供 cm_7_0 按空地系统模式派发。重计算全在前台。 */
    if (runtimePlanForceStep || runtimeTickMs != runtimePlanLastStepMs)
    {
        beaconNavigatorCommandStruct navCommand;
        beaconNavigatorOutputStruct navOutput;
        takeoffMotionGateInputStruct gateInput;
        takeoffMotionGateDecisionStruct gateDecision;
        core1SystemFactsSnapshot facts;
        uint8_t requiredLinksReady;
        uint8_t freshTargetAccepted;
        uint8_t continuityAdvanceAllowed;
        uint8_t searchOutputAllowed;
        uint8_t standbyDisplayAllowed;
        visionParamsStruct params;
        core0PoseSupervisorSnapshot poseSnapshot;
        beaconSourceObservationView sourceViews[BEACON_CONTINUITY_MAX_SOURCES];
        beaconTargetContinuityOutput continuityOutput;
        beaconTargetContinuityOutput displayContinuityOutput;
        core1NavigationDecisionInput navigationDecisionInput;
        core1NavigationDecisionKind navigationDecision;
        observerLinkPlanningTrackSnapshot core4Wire;
        observerLinkPlanningTrackSnapshot core3Wire;
        core3LinkCore1Status core3Status;
        core4LinkCore1Status core4Status;
        uint32_t core4Age = 0xFFFFFFFFu;
        uint32_t core3Age = 0xFFFFFFFFu;
        uint16_t core4Count = 0u;
        uint16_t core3Count = 0u;
        imageGetObservationSnapshot(&runtimeContext.observation);
        memset(&navCommand, 0, sizeof(navCommand));
        memset(&navOutput, 0, sizeof(navOutput));
        memset(&gateInput, 0, sizeof(gateInput));
        memset(&gateDecision, 0, sizeof(gateDecision));
        memset(sourceViews, 0, sizeof(sourceViews));
        memset(&continuityOutput, 0, sizeof(continuityOutput));
        memset(&displayContinuityOutput, 0, sizeof(displayContinuityOutput));
        memset(&navigationDecisionInput, 0, sizeof(navigationDecisionInput));
        memset(&core4Wire, 0, sizeof(core4Wire));
        memset(&core3Wire, 0, sizeof(core3Wire));
        navCommand.dtS = PLANNING_DT_S;
        visionParamsGetActive(&params);
        core0PoseSupervisorStep(runtimeTickMs,
            params.poseHoldMs,
            params.planningCore0PoseMinConfidence,
            params.planningCore0PoseHeadingSign,
            params.planningCore0PoseHeadingOffsetRad,
            &poseSnapshot);
        navCommand.pose = &poseSnapshot;
        runtimePlanForceStep = 0u;
        runtimePlanLastStepMs = runtimeTickMs;
        runtimeContext.rejoinBarrierActive = 0u;
        core3LinkCore1GetStatus(&core3Status);
        core4LinkCore1GetStatus(&core4Status);
        core1KvmRouterGetSystemFacts(&facts);
        core1ContinuityObserveIdentity(&core3Status, &core4Status,
            (uint8_t) ((facts.core0StatusFlags & UART_LINK_C0_FLAG_LAUNCHED) != 0u));
        if (core3LinkCore1GetPlanningTrackSnapshot(&core3Wire,
                runtimeTickMs, params.core3ObservationTimeoutMs, &core3Age) != 0u)
        {
            runtimeContext.core3TrackerFrameSeq = core3Wire.trackerFrameSeq;
            core3Count = adaptObserverTracks(&core3Wire,
                OBSERVER_LINK_SOURCE_CORE3, runtimeCore3Tracks);
        }
        if (core4LinkCore1GetPlanningTrackSnapshot(&core4Wire,
                runtimeTickMs, params.c4ObservationTimeoutMs, &core4Age) != 0u)
        {
            runtimeContext.core4TrackerFrameSeq = core4Wire.trackerFrameSeq;
            core4Count = adaptObserverTracks(&core4Wire,
                OBSERVER_LINK_SOURCE_CORE4, runtimeCore4Tracks);
        }
        sourceViews[0].sourceId = OBSERVER_LINK_SOURCE_CORE1;
        sourceViews[0].fresh = (uint8_t) (poseSnapshot.headingValid &&
                                          sourceCalibrationValid(&params, REQUIRED_VISION_SOURCE_CORE1) &&
                                          (runtimeLocalObservationRevision == params.sharedConfigRevision) &&
                                          (runtimeLocalObservationHash == params.sharedConfigHash) &&
                                          (runtimeLocalObservationDetectMode == params.detectMode) &&
                                          ((uint32_t) (runtimeTickMs - runtimeLocalObservationTickMs) <=
                                              params.c1FreshGateMs));
        sourceViews[0].session = core3Status.localSession;
        sourceViews[0].observationSeq = runtimeContext.observation.frameSeq;
        sourceViews[0].tracks = runtimeContext.observation.tracks;
        sourceViews[0].count = runtimeContext.observation.count;
        sourceViews[0].profile.centerX = poseSnapshot.x + params.c1Core0PoseOffsetX;
        sourceViews[0].profile.centerY = poseSnapshot.y + params.c1Core0PoseOffsetY;
        sourceViews[0].profile.scale = 1.0f;
        sourceViews[0].profile.bodyHeadingRad = poseSnapshot.headingRad;
        sourceViews[0].profile.geometryMode =
            BEACON_SOURCE_GEOMETRY_DOWNWARD_HEADING;
        sourceViews[1].sourceId = OBSERVER_LINK_SOURCE_CORE3;
        sourceViews[1].fresh = (uint8_t) (sourceCalibrationValid(&params, REQUIRED_VISION_SOURCE_CORE3) &&
                                          (core3Age <= params.c3FreshGateMs));
        sourceViews[1].session = core3Status.peerSession;
        sourceViews[1].observationSeq = core3Wire.trackerFrameSeq;
        sourceViews[1].tracks = runtimeCore3Tracks;
        sourceViews[1].count = core3Count;
        sourceViews[1].profile.centerX = poseSnapshot.x + params.core3Core0PoseOffsetX;
        sourceViews[1].profile.centerY = poseSnapshot.y + params.core3Core0PoseOffsetY;
        sourceViews[1].profile.scale = params.core3Scale;
        sourceViews[1].profile.mountYawRad = params.core3MountYawRad;
        sourceViews[1].profile.mirrorX = params.core3MirrorX;
        sourceViews[1].profile.errorFwdSign = params.core3ErrorFwdSign;
        sourceViews[1].profile.errorRightSign = params.core3ErrorRightSign;
        sourceViews[1].profile.geometryMode =
            BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED;
        sourceViews[2].sourceId = OBSERVER_LINK_SOURCE_CORE4;
        sourceViews[2].fresh = (uint8_t) (sourceCalibrationValid(&params, REQUIRED_VISION_SOURCE_CORE4) &&
                                          (core4Age <= params.c4FreshGateMs));
        sourceViews[2].session = core4Status.peerSession;
        sourceViews[2].observationSeq = core4Wire.trackerFrameSeq;
        sourceViews[2].tracks = runtimeCore4Tracks;
        sourceViews[2].count = core4Count;
        sourceViews[2].profile.centerX = poseSnapshot.x + params.core4Core0PoseOffsetX;
        sourceViews[2].profile.centerY = poseSnapshot.y + params.core4Core0PoseOffsetY;
        sourceViews[2].profile.scale = params.core4Scale;
        sourceViews[2].profile.mountYawRad = params.core4MountYawRad;
        sourceViews[2].profile.bodyHeadingRad = poseSnapshot.headingRad;
        sourceViews[2].profile.mirrorX = params.core4MirrorX;
        sourceViews[2].profile.errorFwdSign = params.core4ErrorFwdSign;
        sourceViews[2].profile.errorRightSign = params.core4ErrorRightSign;
        sourceViews[2].profile.geometryMode =
            BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING;
        requiredLinksReady = core1RuntimeRequiredLinksReady(&facts);
        takeoffMotionGateApplyParams(params.planningPostTakeoffDelayMs);
        gateInput.nowMs = runtimeTickMs;
        gateInput.systemMode = facts.core0SystemMode;
        gateInput.core0StatusValid = facts.core0StatusValid;
        gateInput.launched = (uint8_t) ((facts.core0StatusFlags &
                                            UART_LINK_C0_FLAG_LAUNCHED) != 0u);
        gateInput.cruiseQualified = facts.core0AltReached;
        gateInput.runtimePermitted = (uint8_t) (requiredLinksReady != 0u && runtimeContext.cameraReady != 0u &&
                                                runtimeContext.standalone == 0u &&
                                                runtimeContext.rejoinBarrierPending == 0u &&
                                                runtimeContext.rejoinBarrierActive == 0u);
        takeoffMotionGatePrepare(&gateInput, &gateDecision);
        searchOutputAllowed = (uint8_t) (gateDecision.motionUnlocked != 0u &&
                                         poseSnapshot.motionPermitted != 0u);
        continuityAdvanceAllowed = (uint8_t) (searchOutputAllowed != 0u &&
                                              poseSnapshot.headingValid != 0u);
        if (poseSnapshot.stage == CORE0_POSE_STAGE_WAIT_FIRST)
        {
            core1ContinuityReset();
        }
        beaconTargetContinuityStep(&runtimeTargetContinuity, sourceViews,
            BEACON_CONTINUITY_MAX_SOURCES, runtimeTickMs,
            params.planningEdgePredictionHoldMs,
            params.planningSearchTimeoutMs, params.planningSearchEnable,
            continuityAdvanceAllowed, searchOutputAllowed, &continuityOutput);
        if (searchOutputAllowed == 0u) continuityOutput.searchActive = 0u;
        memset(&runtimeContext.displayTarget, 0,
            sizeof(runtimeContext.displayTarget));
        standbyDisplayAllowed = (uint8_t) ((gateInput.launched == 0u) &&
                                           (requiredLinksReady != 0u) &&
                                           (runtimeContext.cameraReady != 0u) &&
                                           (runtimeContext.standalone == 0u) &&
                                           (runtimeContext.rejoinBarrierPending == 0u) &&
                                           (runtimeContext.rejoinBarrierActive == 0u) &&
                                           (poseSnapshot.headingValid != 0u));
        if (standbyDisplayAllowed != 0u)
        {
            beaconTargetContinuityStep(&runtimeDisplayContinuity, sourceViews,
                BEACON_CONTINUITY_MAX_SOURCES, runtimeTickMs,
                params.planningEdgePredictionHoldMs,
                params.planningSearchTimeoutMs, params.planningSearchEnable,
                1u, 1u, &displayContinuityOutput);
            runtimeContext.displayTarget = displayContinuityOutput.candidate;
        }
        else
        {
            beaconTargetContinuityInit(&runtimeDisplayContinuity);
            if (continuityOutput.candidate.valid != 0u)
                runtimeContext.displayTarget = continuityOutput.candidate;
        }
        navCommand.qualifiedCount = continuityOutput.qualifiedCount;
        navCommand.searchActive = continuityOutput.searchActive;
        navCommand.searchDirection = continuityOutput.searchDirection;
        runtimeLocalObservationPending = 0u;

        if (runtimeContext.rejoinBarrierPending != 0u)
        {
            runtimeContext.rejoinBarrierActive = 1u;
        }
        navigationDecisionInput.barrierRequired = (uint8_t) ((runtimeContext.rejoinBarrierPending != 0u) ||
                                                             (gateDecision.suppressNavigator != 0u));
        navigationDecisionInput.headingValid = poseSnapshot.headingValid;
        navigationDecisionInput.lastTargetValid =
            runtimeTargetContinuity.last.valid;
        navigationDecisionInput.startupForwardActive =
            gateDecision.startupForwardActive;
        navigationDecisionInput.candidateValid =
            continuityOutput.candidate.valid;
        navigationDecisionInput.searchActive = continuityOutput.searchActive;
        navigationDecision = core1NavigationDecisionSelect(
            &navigationDecisionInput);
        if (navigationDecision == CORE1_NAV_DECISION_BARRIER)
        {
            navCommand.kind = BEACON_NAV_COMMAND_BARRIER;
        }
        else if (navigationDecision == CORE1_NAV_DECISION_STARTUP_FORWARD)
        {
            navCommand.kind = BEACON_NAV_COMMAND_STARTUP_FORWARD;
        }
        else if (navigationDecision == CORE1_NAV_DECISION_CANDIDATE)
        {
            navCommand.kind = BEACON_NAV_COMMAND_CANDIDATE;
            navCommand.candidate = &continuityOutput.candidate;
        }
        else
        {
            navCommand.kind = BEACON_NAV_COMMAND_INVALID;
        }
        beaconNavigatorStep(&navCommand, &navOutput);
        freshTargetAccepted = (uint8_t) (navOutput.snapshot.state == (uint8_t) BEACON_NAV_TRACK &&
                                         navOutput.snapshot.targetTrackId != 0u &&
                                         navOutput.snapshot.targetFresh != 0u &&
                                         navOutput.snapshot.targetValid != 0u);
        takeoffMotionGateFinalize(freshTargetAccepted, &gateDecision);
        runtimePlanTx = navOutput.plan;
        runtimePlanTx.planTimeoutMs = params.planningPlanTimeoutMs;
        runtimePlanTx.motionUnlocked = gateDecision.motionUnlocked;
        runtimePlanTx.startupPhase = gateDecision.phase;
        runtimePlanTx.takeoffMotionEpoch = gateDecision.epoch;
        runtimePlanTx.dispatchEnable = (uint8_t) ((runtimePlanTx.valid != 0u) ? params.planningDispatchEnable : 0u);
        if (runtimeContext.standalone != 0u)
        {
            runtimePlanTx.valid = 0u;
            runtimePlanTx.vx = 0.0f;
            runtimePlanTx.vy = 0.0f;
            runtimePlanTx.wz = 0.0f;
            runtimePlanTx.dispatchEnable = 0u;
            runtimePlanTx.motionUnlocked = 0u;
        }
        if (runtimeContext.cameraReady == 0u)
        {
            runtimePlanTx.valid = 0u;
            runtimePlanTx.vx = 0.0f;
            runtimePlanTx.vy = 0.0f;
            runtimePlanTx.wz = 0.0f;
            runtimePlanTx.dispatchEnable = 0u;
            runtimePlanTx.motionUnlocked = 0u;
        }
        if (runtimeContext.rejoinBarrierPending != 0u)
        {
            runtimePlanTx.valid = 0u;
            runtimePlanTx.vx = 0.0f;
            runtimePlanTx.vy = 0.0f;
            runtimePlanTx.wz = 0.0f;
            runtimePlanTx.dispatchEnable = 0u;
            runtimePlanTx.motionUnlocked = 0u;
            runtimeContext.rejoinBarrierPending = 0u;
        }
        {
            requiredVisionSnapshot visionFault = core1RequiredVisionFault();
            if ((visionFault.active == 0u) &&
                (poseSnapshot.stage == CORE0_POSE_STAGE_FAULT))
            {
                visionFault.active = 1u;
                visionFault.source = REQUIRED_VISION_SOURCE_CORE0;
                visionFault.faultClass = REQUIRED_VISION_FAULT_POSE;
            }
            runtimePlanTx.requiredVisionFault = visionFault.active;
            runtimePlanTx.faultSource = visionFault.source;
            runtimePlanTx.faultClass = visionFault.faultClass;
            runtimePlanTx.poseStage = poseSnapshot.stage;
            if (poseSnapshot.motionPermitted == 0u)
            {
                runtimePlanTx.valid = 0u;
                runtimePlanTx.dispatchEnable = 0u;
                runtimePlanTx.vx = 0.0f;
                runtimePlanTx.vy = 0.0f;
                runtimePlanTx.wz = 0.0f;
            }
            if (visionFault.active != 0u)
            {
                runtimePlanTx.valid = 0u;
                runtimePlanTx.dispatchEnable = 0u;
                runtimePlanTx.vx = 0.0f;
                runtimePlanTx.vy = 0.0f;
                runtimePlanTx.wz = 0.0f;
            }
        }
        runtimePlanTx.beaconSearching = continuityOutput.searchActive;
        runtimePlanTx.beaconSearchTimedOut = runtimeTargetContinuity.searchTimedOut;
        runtimePlanTx.seq = ++runtimePlanSeq;
        coreDataWritePlan(&runtimePlanTx);
        publishCore3ControlStatus(&navOutput.snapshot);
        publishObserverViewOverlay(OBSERVER_LINK_SOURCE_CORE3, &navOutput.snapshot);
        publishObserverViewOverlay(OBSERVER_LINK_SOURCE_CORE4, &navOutput.snapshot);
        if (runtimeContext.rejoinBarrierActive != 0u)
        {
            runtimeContext.rejoinBarrierActive = 0u;
            runtimeContext.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_HOME;
        }
    }

    /* 参数owner只读取已提交runtime，不参与停车或发车状态判定。 */
    paramSyncOwnerServicePoll();

    /* 重视觉链之后再排空一次RX，覆盖最多两个10ms epoch的规划突发。 */
    core3LinkCore1DrainRx(runtimeTickMs);
    core4LinkCore1DrainRx(runtimeTickMs);
    /* Core3回程ACK在渲染前闭合，缩短Core0单事件在途窗口。 */
    core1KvmRouterFinalize(runtimeTickMs);
    core3LinkCore1FlushControl(runtimeTickMs);
    core4LinkCore1FlushControl(runtimeTickMs);

    /* 菜单: 链路门控 + 按键状态机 + 渲染(发车页信标图 / 阈值双图 / 参数列表)。
     * HUD事实20ms，HOME整幅灰图+标注40ms，内部读 image.c 最新快照与确认信标。 */
    menuTick();
    core3LinkCore1FlushTx(runtimeTickMs);
    core4LinkCore1FlushTx(runtimeTickMs);
}

void core1RuntimeGetPlanSnapshot(core1RuntimePlanSnapshotStruct *out)
{
    if (out == NULL) return;
    out->seq = runtimePlanTx.seq;
    out->valid = runtimePlanTx.valid;
    out->dispatchEnable = runtimePlanTx.dispatchEnable;
    out->barrier = (uint8_t) ((runtimeContext.rejoinBarrierPending != 0u) ||
                              (runtimeContext.rejoinBarrierActive != 0u));
    out->standalone = runtimeContext.standalone;
    out->systemPhase = runtimeContext.systemPhase;
}

void core1RuntimeGetDisplayTargetSnapshot(
    core1RuntimeDisplayTargetSnapshotStruct *out)
{
    if (out == NULL) return;
    out->valid = runtimeContext.displayTarget.valid;
    out->fresh = runtimeContext.displayTarget.fresh;
    out->holding = runtimeContext.displayTarget.holding;
    out->sourceId = runtimeContext.displayTarget.sourceId;
    out->trackId = runtimeContext.displayTarget.trackId;
    out->size = runtimeContext.displayTarget.size;
    out->controlX = runtimeContext.displayTarget.fresh ? runtimeContext.displayTarget.centerX : runtimeContext.displayTarget.predictedX;
    out->controlY = runtimeContext.displayTarget.fresh ? runtimeContext.displayTarget.centerY : runtimeContext.displayTarget.predictedY;
}

uint32_t core1RuntimeGetTickMs(void)
{
    return runtimeTickMs;
}
