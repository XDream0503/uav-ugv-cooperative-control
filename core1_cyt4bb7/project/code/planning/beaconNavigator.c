#include "beaconNavigator.h"

#include <math.h>
#include <string.h>

#include "commonDef.h"
#include "configBeaconPlanning.h"
#include "schmitt.h"
#include "trackingDifferentiator.h"

typedef struct
{
    beaconNavigatorSnapshotStruct snapshot;
    beaconNavigatorParamViewStruct params;
    SchmittTrigger deadzone;
    trackingDifferentiatorStruct tdVx;
    trackingDifferentiatorStruct tdVy;
    trackingDifferentiatorStruct tdWz;
    float slewVx;
    float slewVy;
    float slewWz;
    uint8_t tdVxEnabled;
    uint8_t tdVyEnabled;
    uint8_t tdWzEnabled;
} beaconNavigatorContextStruct;

static beaconNavigatorContextStruct navigatorContext;
#define nav navigatorContext.snapshot
#define params navigatorContext.params

typedef char core1PlanSourceNoneMustMatch[
    ((uint8_t) BEACON_SOURCE_NONE == (uint8_t) CORE1_PLAN_SOURCE_NONE) ? 1 : -1];
typedef char core1PlanSourceC1MustMatch[
    ((uint8_t) BEACON_SOURCE_CORE1 == (uint8_t) CORE1_PLAN_SOURCE_CORE1) ? 1 : -1];
typedef char core1PlanSourceC3MustMatch[
    ((uint8_t) BEACON_SOURCE_CORE3 == (uint8_t) CORE1_PLAN_SOURCE_CORE3) ? 1 : -1];
typedef char core1PlanSourceC4MustMatch[
    ((uint8_t) BEACON_SOURCE_CORE4 == (uint8_t) CORE1_PLAN_SOURCE_CORE4) ? 1 : -1];

static uint8_t finiteFloat(float value)
{
    return (uint8_t) ((value == value) && (value > -1.0e30f) &&
        (value < 1.0e30f));
}

static float positiveLimit(float value)
{
    return (finiteFloat(value) && value > 0.0f) ? value : 0.0f;
}

static float slewToward(float current, float target, float step)
{
    float delta = target - current;
    if (delta > step) delta = step;
    if (delta < -step) delta = -step;
    return current + delta;
}

static float applyMinimum(float value, float minimum, float maximum)
{
    if (!finiteFloat(value) || !finiteFloat(minimum) || minimum < 0.0f ||
        maximum <= 0.0f) return 0.0f;
    value = clampf(value, -maximum, maximum);
    if (value == 0.0f || minimum == 0.0f) return value;
    minimum = (minimum > maximum) ? maximum : minimum;
    return (value < 0.0f) ? ((value > -minimum) ? -minimum : value) :
        ((value < minimum) ? minimum : value);
}

static void applyPlanarMinimum(float *vx, float *vy, float vxMinimum,
    float vyMinimum, float vxMaximum, float vyMaximum)
{
    float normalizedX;
    float normalizedY;
    float normalizedMagnitude;
    if ((vx == 0) || (vy == 0) || !finiteFloat(*vx) || !finiteFloat(*vy) ||
        !finiteFloat(vxMinimum) || !finiteFloat(vyMinimum) ||
        vxMinimum < 0.0f || vyMinimum < 0.0f)
    {
        if (vx != 0) *vx = 0.0f;
        if (vy != 0) *vy = 0.0f;
        return;
    }
    *vx = clampf(*vx, -vxMaximum, vxMaximum);
    *vy = clampf(*vy, -vyMaximum, vyMaximum);
    vxMinimum = (vxMinimum > vxMaximum) ? vxMaximum : vxMinimum;
    vyMinimum = (vyMinimum > vyMaximum) ? vyMaximum : vyMinimum;
    if ((*vx == 0.0f) && (*vy == 0.0f)) return;
    if ((vxMinimum == 0.0f) || (vyMinimum == 0.0f))
    {
        *vx = applyMinimum(*vx, vxMinimum, vxMaximum);
        *vy = applyMinimum(*vy, vyMinimum, vyMaximum);
        return;
    }
    if ((fabsf(*vx) >= vxMinimum) || (fabsf(*vy) >= vyMinimum)) return;
    normalizedX = *vx / vxMinimum;
    normalizedY = *vy / vyMinimum;
    normalizedMagnitude = hypotf(normalizedX, normalizedY);
    if (normalizedMagnitude >= 1.0f) return;
    if (!finiteFloat(normalizedMagnitude) || normalizedMagnitude <= 0.0f)
    {
        *vx = *vy = 0.0f;
        return;
    }
    *vx = clampf(*vx / normalizedMagnitude, -vxMaximum, vxMaximum);
    *vy = clampf(*vy / normalizedMagnitude, -vyMaximum, vyMaximum);
}

static void hardZero(void)
{
    nav.cmdVx = nav.cmdVy = nav.cmdWz = 0.0f;
    nav.vx = nav.vy = nav.wz = 0.0f;
    navigatorContext.slewVx = navigatorContext.slewVy = navigatorContext.slewWz = 0.0f;
    trackingDifferentiatorReset(&navigatorContext.tdVx, 0.0f);
    trackingDifferentiatorReset(&navigatorContext.tdVy, 0.0f);
    trackingDifferentiatorReset(&navigatorContext.tdWz, 0.0f);
    schmittReset(&navigatorContext.deadzone, 0u);
}

static void clearCandidate(void)
{
    nav.targetValid = 0u;
    nav.targetFresh = 0u;
    nav.targetHolding = 0u;
    nav.sourceId = BEACON_SOURCE_NONE;
    nav.controlX = nav.controlY = nav.targetSize = nav.targetTrackId = 0u;
    nav.targetSession = 0u;
    nav.errX = nav.errY = nav.errFwd = nav.errRight = 0.0f;
}

static void copyPose(const core0PoseSupervisorSnapshot *pose)
{
    nav.poseValid = 0u;
    nav.poseHolding = 0u;
    nav.poseHeadingValid = 0u;
    nav.poseHeadingHolding = 0u;
    nav.poseLinkAlive = 0u;
    nav.poseFlags = 0u;
    nav.poseEpoch = 0u;
    nav.poseConfidenceQ8 = 0u;
    nav.poseHoldMs = 0u;
    nav.poseHeadingHoldMs = 0u;
    nav.poseRawX = 0.0f;
    nav.poseRawY = 0.0f;
    nav.poseHeadingRad = 0.0f;
    if (pose == 0) return;
    nav.poseValid = pose->positionValid;
    nav.poseHolding = pose->positionHolding;
    nav.poseHeadingValid = pose->headingValid;
    nav.poseHeadingHolding = pose->headingHolding;
    nav.poseLinkAlive = pose->linkAlive;
    nav.poseFlags = pose->flags;
    nav.poseEpoch = pose->poseEpoch;
    nav.poseConfidenceQ8 = pose->confidenceQ8;
    nav.poseHoldMs = pose->positionAgeMs;
    nav.poseHeadingHoldMs = pose->headingAgeMs;
    nav.poseRawX = pose->x;
    nav.poseRawY = pose->y;
    nav.poseHeadingRad = pose->headingRad;
}

static void syncTd(uint8_t desired, uint8_t *active, float *slew,
    float output, trackingDifferentiatorStruct *td)
{
    desired = (desired != 0u) ? 1u : 0u;
    if (*active == desired) return;
    *slew = output;
    trackingDifferentiatorReset(td, output);
    *active = desired;
}

static void applyOutput(float vx, float vy, float wz, float dtS,
    float intentScale, uint8_t applyMinimumOutput)
{
    float vxMax = positiveLimit(params.planningVxMax);
    float vyMax = positiveLimit(params.planningVyMax);
    float wzMax = positiveLimit(params.planningWzMax);
    if (!finiteFloat(intentScale))
    {
        hardZero();
        return;
    }
    intentScale = clampf(intentScale, 0.0f, 1.0f);
    syncTd(params.planningTdVxEnable, &navigatorContext.tdVxEnabled,
        &navigatorContext.slewVx, nav.vx, &navigatorContext.tdVx);
    syncTd(params.planningTdVyEnable, &navigatorContext.tdVyEnabled,
        &navigatorContext.slewVy, nav.vy, &navigatorContext.tdVy);
    syncTd(params.planningTdWzEnable, &navigatorContext.tdWzEnabled,
        &navigatorContext.slewWz, nav.wz, &navigatorContext.tdWz);
    navigatorContext.slewVx = slewToward(navigatorContext.slewVx,
        clampf(vx * intentScale, -vxMax, vxMax), params.planningVxSlewPerS * dtS);
    navigatorContext.slewVy = slewToward(navigatorContext.slewVy,
        clampf(vy * intentScale, -vyMax, vyMax), params.planningVySlewPerS * dtS);
    navigatorContext.slewWz = slewToward(navigatorContext.slewWz,
        clampf(wz * intentScale, -wzMax, wzMax), params.planningWzSlewPerS * dtS);
    nav.cmdVx = clampf(navigatorContext.slewVx, -vxMax, vxMax);
    nav.cmdVy = clampf(navigatorContext.slewVy, -vyMax, vyMax);
    nav.cmdWz = clampf(navigatorContext.slewWz, -wzMax, wzMax);
    trackingDifferentiatorSetParams(&navigatorContext.tdVx, params.planningTdRvx, dtS, params.planningTdN);
    trackingDifferentiatorSetParams(&navigatorContext.tdVy, params.planningTdRvy, dtS, params.planningTdN);
    trackingDifferentiatorSetParams(&navigatorContext.tdWz, params.planningTdRwz, dtS, params.planningTdN);
    nav.vx = navigatorContext.tdVxEnabled ? trackingDifferentiatorUpdate(&navigatorContext.tdVx, nav.cmdVx) : nav.cmdVx;
    nav.vy = navigatorContext.tdVyEnabled ? trackingDifferentiatorUpdate(&navigatorContext.tdVy, nav.cmdVy) : nav.cmdVy;
    nav.wz = navigatorContext.tdWzEnabled ? trackingDifferentiatorUpdate(&navigatorContext.tdWz, nav.cmdWz) : nav.cmdWz;
    if (!finiteFloat(nav.vx) || !finiteFloat(nav.vy) || !finiteFloat(nav.wz))
    {
        hardZero();
        return;
    }
    nav.vx = clampf(nav.vx, -vxMax, vxMax);
    nav.vy = clampf(nav.vy, -vyMax, vyMax);
    nav.wz = clampf(nav.wz, -wzMax, wzMax);
    if (applyMinimumOutput != 0u)
    {
        applyPlanarMinimum(&nav.vx, &nav.vy, params.planningVxMin,
            params.planningVyMin, vxMax, vyMax);
        nav.wz = applyMinimum(nav.wz, params.planningWzMin, wzMax);
    }
}

static void hardZeroYaw(void)
{
    nav.cmdWz = nav.wz = 0.0f;
    navigatorContext.slewWz = 0.0f;
    trackingDifferentiatorReset(&navigatorContext.tdWz, 0.0f);
}

static uint8_t sourceUsesTrackYaw(uint8_t sourceId)
{
    return (uint8_t) ((sourceId == BEACON_SOURCE_CORE3) ||
        (sourceId == BEACON_SOURCE_CORE4));
}

static uint8_t yawDynamicsCanContinue(uint8_t previousState,
    uint8_t previousSource, uint32_t previousSession,
    const beaconControlCandidate *candidate)
{
    if ((candidate == 0) ||
        (sourceUsesTrackYaw(candidate->sourceId) == 0u)) return 0u;
    if (previousState == (uint8_t) BEACON_NAV_SEARCH) return 1u;
    if ((previousState != (uint8_t) BEACON_NAV_TRACK) ||
        (sourceUsesTrackYaw(previousSource) == 0u)) return 0u;
    if ((previousSource == candidate->sourceId) &&
        (previousSession != candidate->session)) return 0u;
    return 1u;
}

static uint8_t sameSourceSessionChanged(uint8_t previousState,
    uint8_t previousSource, uint32_t previousSession,
    const beaconControlCandidate *candidate)
{
    return (uint8_t) ((candidate != 0) &&
        (previousState == (uint8_t) BEACON_NAV_TRACK) &&
        (previousSource == candidate->sourceId) &&
        (previousSession != candidate->session));
}

static void applyCandidate(const beaconControlCandidate *candidate, float dtS)
{
    float r2;
    float ex;
    float ey;
    int8_t vxSign;
    int8_t vySign;
    float kpVx;
    float kpVy;
    float kpWz = 0.0f;
    float wz = 0.0f;
    int8_t wzSign = 1;
    uint8_t previousState = nav.state;
    uint8_t previousSource = nav.sourceId;
    uint16_t previousTrackId = nav.targetTrackId;
    uint32_t previousSession = nav.targetSession;
    if ((candidate == 0) || (candidate->valid == 0u) ||
        (candidate->trackId == 0u) ||
        (core1PlanStateSourceValid(CORE1_PLAN_STATE_TRACK,
            candidate->sourceId) == 0u) ||
        !finiteFloat(candidate->errFwd) || !finiteFloat(candidate->errRight) ||
        !finiteFloat(candidate->centerX) || !finiteFloat(candidate->centerY) ||
        !finiteFloat(candidate->intentScale) || !finiteFloat(dtS) || dtS <= 0.0f)
    {
        nav.state = (uint8_t) BEACON_NAV_IDLE;
        nav.valid = 0u;
        clearCandidate();
        hardZero();
        return;
    }
    if ((previousState != (uint8_t) BEACON_NAV_TRACK) ||
        (previousSource != candidate->sourceId) ||
        (previousTrackId != candidate->trackId) ||
        (previousSession != candidate->session))
    {
        if (sameSourceSessionChanged(previousState, previousSource,
                previousSession, candidate) != 0u) hardZero();
        else if (yawDynamicsCanContinue(previousState, previousSource,
                previousSession, candidate) == 0u) hardZeroYaw();
        schmittReset(&navigatorContext.deadzone, 0u);
    }
    nav.state = (uint8_t) BEACON_NAV_TRACK;
    nav.valid = 1u;
    nav.sourceId = candidate->sourceId;
    nav.targetValid = 1u;
    nav.targetFresh = candidate->fresh;
    nav.targetHolding = candidate->holding;
    nav.targetTrackId = candidate->trackId;
    nav.targetSession = candidate->session;
    nav.targetSize = candidate->size;
    nav.controlX = candidate->fresh ? candidate->centerX : candidate->predictedX;
    nav.controlY = candidate->fresh ? candidate->centerY : candidate->predictedY;
    nav.activeCenterX = candidate->sourceCenterX;
    nav.activeCenterY = candidate->sourceCenterY;
    nav.errFwd = nav.errX = candidate->errFwd;
    nav.errRight = nav.errY = candidate->errRight;
    r2 = nav.errFwd * nav.errFwd + nav.errRight * nav.errRight;
    schmittSetThresholds(&navigatorContext.deadzone,
        params.planningDeadzoneEnterPx * params.planningDeadzoneEnterPx,
        params.planningDeadzoneExitPx * params.planningDeadzoneExitPx);
    schmittUpdate(&navigatorContext.deadzone, r2);
    ex = navigatorContext.deadzone.outputState ? nav.errFwd : 0.0f;
    ey = navigatorContext.deadzone.outputState ? nav.errRight : 0.0f;
    vxSign = params.planningVxSign;
    vySign = params.planningVySign;
    kpVx = params.planningKpVx;
    kpVy = params.planningKpVy;
    if (candidate->sourceId == BEACON_SOURCE_CORE3)
    {
        vxSign = params.core3PlanningVxSign;
        vySign = params.core3PlanningVySign;
        kpVx = params.core3PlanningKpVx;
        kpVy = params.core3PlanningKpVy;
        kpWz = params.core3PlanningKpWz;
        wzSign = params.core3PlanningWzSign;
    }
    else if (candidate->sourceId == BEACON_SOURCE_CORE4)
    {
        vxSign = params.core4PlanningVxSign;
        vySign = params.core4PlanningVySign;
        kpVx = params.core4PlanningKpVx;
        kpVy = params.core4PlanningKpVy;
        kpWz = params.core4PlanningKpWz;
        wzSign = params.core4PlanningWzSign;
    }
    if ((candidate->sourceId == BEACON_SOURCE_CORE3) ||
        (candidate->sourceId == BEACON_SOURCE_CORE4))
    {
        wz = navigatorContext.deadzone.outputState ?
            (float) wzSign * kpWz * ey : 0.0f;
        if (!finiteFloat(wz))
        {
            hardZero();
            nav.valid = 0u;
            return;
        }
    }
    else
    {
        /* C1 TRACK禁止继承观察源的slew/TD旋转尾巴。 */
        hardZeroYaw();
    }
    applyOutput((float) vxSign * kpVx * ex, (float) vySign * kpVy * ey,
        wz, dtS, candidate->intentScale, 1u);
    if (candidate->sourceId == BEACON_SOURCE_CORE1) hardZeroYaw();
}

static void applySearch(float dtS, int8_t direction)
{
    float wz;
    uint8_t previousState = nav.state;
    uint8_t previousSource = nav.sourceId;
    if ((params.planningSearchEnable == 0u) ||
        (positiveLimit(params.planningSearchWz) <= 0.0f) ||
        (direction != -1 && direction != 1))
    {
        nav.state = (uint8_t) BEACON_NAV_IDLE;
        nav.valid = 0u;
        clearCandidate();
        hardZero();
        return;
    }
    if (previousState != (uint8_t) BEACON_NAV_SEARCH)
    {
        if ((previousState != (uint8_t) BEACON_NAV_TRACK) ||
            (sourceUsesTrackYaw(previousSource) == 0u)) hardZeroYaw();
        schmittReset(&navigatorContext.deadzone, 0u);
    }
    clearCandidate();
    nav.state = (uint8_t) BEACON_NAV_SEARCH;
    nav.valid = 1u;
    wz = (float) params.planningWzSign * (float) direction * params.planningSearchWz;
    applyOutput(0.0f, 0.0f, wz, dtS, 1.0f, 1u);
    /* SEARCH 只允许 yaw 使用最终Min；零线速度必须保持精确零。 */
    nav.vx = nav.vy = 0.0f;
}

static void applyStartup(float dtS)
{
    if (nav.state != (uint8_t) BEACON_NAV_STARTUP_FORWARD)
    {
        hardZeroYaw();
        schmittReset(&navigatorContext.deadzone, 0u);
    }
    clearCandidate();
    nav.state = (uint8_t) BEACON_NAV_STARTUP_FORWARD;
    if (params.planningFirstBeaconForwardEnable == 0u)
    {
        nav.valid = 0u;
        hardZero();
        return;
    }
    nav.valid = 1u;
    applyOutput(params.planningFirstBeaconForwardSpeed, 0.0f, 0.0f, dtS, 1.0f,
        1u);
}

void beaconNavigatorApplyParams(const beaconNavigatorParamViewStruct *view)
{
    if (view != 0) params = *view;
}

void beaconNavigatorInit(void)
{
    beaconNavigatorParamViewStruct retainedParams = params;
    memset(&navigatorContext, 0, sizeof(navigatorContext));
    params = retainedParams;
    nav.state = (uint8_t) BEACON_NAV_IDLE;
    trackingDifferentiatorInit(&navigatorContext.tdVx, params.planningTdRvx,
        PLANNING_DT_S, params.planningTdN, 0.0f);
    trackingDifferentiatorInit(&navigatorContext.tdVy, params.planningTdRvy,
        PLANNING_DT_S, params.planningTdN, 0.0f);
    trackingDifferentiatorInit(&navigatorContext.tdWz, params.planningTdRwz,
        PLANNING_DT_S, params.planningTdN, 0.0f);
    schmittInit(&navigatorContext.deadzone, 0.0f, 0.0f, 0u);
}

void beaconNavigatorResetForRejoin(void)
{
    memset(&nav, 0, sizeof(nav));
    nav.state = (uint8_t) BEACON_NAV_IDLE;
    hardZero();
}

void beaconNavigatorGetSnapshot(beaconNavigatorSnapshotStruct *out)
{
    if (out != 0) *out = nav;
}

static void fillPlan(planToLinkStruct *out)
{
    memset(out, 0, sizeof(*out));
    out->magic = CORE1_PLAN_READY_MAGIC;
    out->state = nav.state;
    out->valid = nav.valid;
    out->beaconCount = nav.beaconCount;
    out->sourceId = (nav.state == (uint8_t) BEACON_NAV_TRACK) ?
        nav.sourceId : BEACON_SOURCE_NONE;
    out->targetX = nav.controlX;
    out->targetY = nav.controlY;
    out->targetSize = nav.targetSize;
    out->errX = nav.errX;
    out->errY = nav.errY;
    out->vx = nav.vx;
    out->vy = nav.vy;
    out->wz = core1PlanYawAllowed(nav.state, nav.sourceId) ? nav.wz : 0.0f;
    if ((out->valid != 0u) &&
        (core1PlanMotionSemanticsValid(out) == 0u))
    {
        out->state = CORE1_PLAN_STATE_IDLE;
        out->valid = 0u;
        out->sourceId = CORE1_PLAN_SOURCE_NONE;
        out->vx = out->vy = out->wz = 0.0f;
    }
}

void beaconNavigatorStep(const beaconNavigatorCommandStruct *command,
    beaconNavigatorOutputStruct *output)
{
    if ((command == 0) || (output == 0)) return;
    copyPose(command->pose);
    nav.beaconCount = command->qualifiedCount;
    if ((command->kind != BEACON_NAV_COMMAND_BARRIER) &&
        ((command->pose == 0) || (command->pose->motionPermitted == 0u)))
    {
        nav.state = (uint8_t) BEACON_NAV_IDLE;
        nav.valid = 0u;
        clearCandidate();
        hardZero();
        output->snapshot = nav;
        fillPlan(&output->plan);
        return;
    }
    switch (command->kind)
    {
    case BEACON_NAV_COMMAND_BARRIER:
        nav.state = (uint8_t) BEACON_NAV_IDLE;
        nav.valid = 0u;
        clearCandidate();
        hardZero();
        break;
    case BEACON_NAV_COMMAND_STARTUP_FORWARD:
        if (!finiteFloat(command->dtS) || command->dtS <= 0.0f)
        {
            nav.state = (uint8_t) BEACON_NAV_IDLE;
            nav.valid = 0u;
            clearCandidate();
            hardZero();
        }
        else
        {
            applyStartup(command->dtS);
        }
        break;
    case BEACON_NAV_COMMAND_CANDIDATE:
        if ((command->candidate != 0) && (command->candidate->valid != 0u))
        {
            applyCandidate(command->candidate, command->dtS);
        }
        else if (command->searchActive != 0u)
        {
            if (!finiteFloat(command->dtS) || command->dtS <= 0.0f)
            {
                nav.state = (uint8_t) BEACON_NAV_IDLE;
                nav.valid = 0u;
                clearCandidate();
                hardZero();
            }
            else
            {
                applySearch(command->dtS, command->searchDirection);
            }
        }
        else
        {
            nav.state = (uint8_t) BEACON_NAV_IDLE;
            nav.valid = 0u;
            clearCandidate();
            hardZero();
        }
        break;
    case BEACON_NAV_COMMAND_INVALID:
    default:
        nav.state = (uint8_t) BEACON_NAV_IDLE;
        nav.valid = 0u;
        clearCandidate();
        hardZero();
        break;
    }
    output->snapshot = nav;
    fillPlan(&output->plan);
}
