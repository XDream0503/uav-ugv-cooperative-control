#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "beaconNavigator.h"
#include "configBeaconFusion.h"
#include "configBeaconPlanning.h"
#include "core1NavigationDecision.h"

static core0PoseSupervisorSnapshot poseSnapshot;

static beaconNavigatorParamViewStruct baseParams(void)
{
    beaconNavigatorParamViewStruct params;
    memset(&params, 0, sizeof(params));
    params.planningVxMax = 1.0f;
    params.planningVyMax = 1.0f;
    params.planningWzMax = 1.0f;
    params.planningVxSlewPerS = 30.0f;
    params.planningVySlewPerS = 30.0f;
    params.planningWzSlewPerS = 10.0f;
    params.planningDeadzoneEnterPx = 1.0f;
    params.planningDeadzoneExitPx = 0.0f;
    params.planningSearchWz = 0.2f;
    params.planningVxSign = 1;
    params.planningVySign = 1;
    params.planningWzSign = 1;
    params.planningKpVx = 0.01f;
    params.planningKpVy = 0.02f;
    params.core3PlanningVxSign = 1;
    params.core3PlanningVySign = 1;
    params.core4PlanningVxSign = 1;
    params.core4PlanningVySign = 1;
    params.core3PlanningKpVx = 0.01f;
    params.core3PlanningKpVy = 0.01f;
    params.core3PlanningKpWz = 0.0f;
    params.core3PlanningWzSign = 1;
    params.core4PlanningKpVx = 0.01f;
    params.core4PlanningKpVy = 0.01f;
    params.core4PlanningKpWz = 0.0f;
    params.core4PlanningWzSign = -1;
    return params;
}

static void beginEpisode(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    memset(&poseSnapshot, 0, sizeof(poseSnapshot));
    poseSnapshot.stage = CORE0_POSE_STAGE_FRESH;
    poseSnapshot.positionValid = 1u;
    poseSnapshot.headingValid = 1u;
    poseSnapshot.linkAlive = 1u;
    poseSnapshot.motionPermitted = 1u;
    poseSnapshot.confidenceQ8 = 255u;
    poseSnapshot.x = 50.0f;
    poseSnapshot.y = 40.0f;
    poseSnapshot.headingRad = 0.25f;
    beaconNavigatorInit();
    beaconNavigatorApplyParams(&params);
}

static beaconNavigatorOutputStruct step(uint8_t kind)
{
    beaconNavigatorCommandStruct command;
    beaconNavigatorOutputStruct output;
    memset(&command, 0, sizeof(command));
    memset(&output, 0, sizeof(output));
    command.kind = kind;
    command.searchDirection = 1;
    command.dtS = 0.01f;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    return output;
}

static beaconNavigatorOutputStruct stepWithCandidateIdentity(uint8_t sourceId,
    uint16_t trackId, uint32_t session, float errFwd, float errRight,
    float intentScale, uint8_t fresh, uint8_t holding)
{
    beaconControlCandidate candidate;
    beaconNavigatorCommandStruct command;
    beaconNavigatorOutputStruct output;
    memset(&candidate, 0, sizeof(candidate));
    memset(&command, 0, sizeof(command));
    memset(&output, 0, sizeof(output));
    candidate.valid = 1u;
    candidate.fresh = fresh;
    candidate.holding = holding;
    candidate.sourceId = sourceId;
    candidate.trackId = trackId;
    candidate.session = session;
    candidate.errFwd = errFwd;
    candidate.errRight = errRight;
    candidate.intentScale = intentScale;
    command.kind = BEACON_NAV_COMMAND_CANDIDATE;
    command.candidate = &candidate;
    command.dtS = 0.01f;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    return output;
}

static beaconNavigatorOutputStruct stepWithCandidateState(uint8_t sourceId,
    float errFwd, float errRight, float intentScale, uint8_t fresh,
    uint8_t holding)
{
    return stepWithCandidateIdentity(sourceId, 1u, 0u, errFwd, errRight,
        intentScale, fresh, holding);
}

static beaconNavigatorOutputStruct stepSearch(void)
{
    beaconNavigatorCommandStruct command;
    beaconNavigatorOutputStruct output;
    memset(&command, 0, sizeof(command));
    memset(&output, 0, sizeof(output));
    command.kind = BEACON_NAV_COMMAND_CANDIDATE;
    command.searchActive = 1u;
    command.searchDirection = 1;
    command.dtS = 0.01f;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    return output;
}

static beaconNavigatorOutputStruct stepWithCandidate(uint8_t sourceId,
    float errFwd, float errRight, float intentScale)
{
    return stepWithCandidateState(sourceId, errFwd, errRight, intentScale,
        1u, 0u);
}

static float ellipseQ2(float vx, float vy, float vxMinimum, float vyMinimum)
{
    float x = vx / vxMinimum;
    float y = vy / vyMinimum;
    return x * x + y * y;
}

static void testPlanarMinimumProjectsRadially(void)
{
    static const float signs[4][2] = {
        {1.0f, 1.0f}, {-1.0f, 1.0f}, {-1.0f, -1.0f}, {1.0f, -1.0f}
    };
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    uint8_t i;
    params.planningVxMin = 0.5f;
    params.planningVyMin = 0.25f;
    params.planningVxSlewPerS = 1000.0f;
    params.planningVySlewPerS = 1000.0f;
    for (i = 0u; i < 4u; ++i)
    {
        beginEpisode();
        beaconNavigatorApplyParams(&params);
        output = stepWithCandidate(BEACON_SOURCE_CORE1,
            signs[i][0] * 10.0f, signs[i][1] * 5.0f, 1.0f);
        assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
            params.planningVxMin, params.planningVyMin) - 1.0f) < 0.0001f);
        assert(output.plan.vx * signs[i][0] > 0.0f);
        assert(output.plan.vy * signs[i][1] > 0.0f);
        assert(fabsf(fabsf(output.plan.vx / output.plan.vy) - 1.0f) < 0.0001f);
    }

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 50.0f, 0.0f, 1.0f);
    assert(fabsf(output.plan.vx - 0.5f) < 0.0001f);
    assert(output.plan.vy == 0.0f);

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 30.0f, 10.0f, 1.0f);
    assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
        params.planningVxMin, params.planningVyMin) - 1.0f) < 0.0001f);

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 80.0f, 20.0f, 1.0f);
    assert(fabsf(output.plan.vx - 0.8f) < 0.0001f);
    assert(fabsf(output.plan.vy - 0.4f) < 0.0001f);

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 0.0f, 0.0f, 1.0f);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f);
}

static void testPlanarMinimumCompatibilityAndDefenses(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    params.planningVxSlewPerS = 1000.0f;
    params.planningVySlewPerS = 1000.0f;
    params.planningVxMin = 0.5f;
    params.planningVyMin = 0.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 10.0f, 5.0f, 1.0f);
    assert(fabsf(output.plan.vx - 0.5f) < 0.0001f);
    assert(fabsf(output.plan.vy - 0.1f) < 0.0001f);

    params.planningVxMin = 0.0f;
    params.planningVyMin = 0.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 10.0f, 5.0f, 1.0f);
    assert(fabsf(output.plan.vx - 0.1f) < 0.0001f);
    assert(fabsf(output.plan.vy - 0.1f) < 0.0001f);

    params.planningVxMax = 0.2f;
    params.planningVxMin = 1.0f;
    params.planningVyMin = 0.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 10.0f, 5.0f, 1.0f);
    assert(fabsf(output.plan.vx - 0.2f) < 0.0001f);
    assert(fabsf(output.plan.vy - 0.1f) < 0.0001f);

    params = baseParams();
    params.planningVxSlewPerS = 1000.0f;
    params.planningVySlewPerS = 1000.0f;
    params.planningVxMin = 1.0e-6f;
    params.planningVyMin = 0.5f;
    params.planningKpVx = 2.5e-7f;
    params.planningKpVy = 0.05f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 2.0f, 2.0f, 1.0f);
    assert(isfinite(output.plan.vx) && isfinite(output.plan.vy));
    assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
        params.planningVxMin, params.planningVyMin) - 1.0f) < 0.001f);

    params.planningVxMin = NAN;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 20.0f, 20.0f, 1.0f);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f);

    params = baseParams();
    params.planningVxMin = 0.5f;
    params.planningVyMin = 0.25f;
    params.planningVxSlewPerS = 1000.0f;
    params.planningVySlewPerS = 1000.0f;
    params.planningKpVx = 2.5e-31f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 2.0f, 0.0f, 1.0f);
    assert(fabsf(output.plan.vx - 0.5f) < 0.0001f);
    assert(output.plan.vy == 0.0f);

    params.planningKpVx = 0.01f;
    params.planningTdVxEnable = 1u;
    params.planningTdRvx = NAN;
    params.planningTdN = 2.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    (void) stepWithCandidate(BEACON_SOURCE_CORE1, 20.0f, 5.0f, 1.0f);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 20.0f, 5.0f, 1.0f);
    assert(output.snapshot.cmdVx == 0.0f && output.snapshot.cmdVy == 0.0f);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f && output.plan.wz == 0.0f);
}

static void testPlanarMinimumIsFinalTranslationStage(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    uint8_t i;
    params.planningVxMin = 0.5f;
    params.planningVyMin = 0.25f;
    params.planningVxSlewPerS = 1.0f;
    params.planningVySlewPerS = 1.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 80.0f, 20.0f, 0.2f);
    assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
        params.planningVxMin, params.planningVyMin) - 1.0f) < 0.0001f);
    assert(fabsf(output.snapshot.cmdVx - 0.01f) < 0.0001f);
    assert(fabsf(output.snapshot.cmdVy - 0.01f) < 0.0001f);

    output = stepWithCandidate(BEACON_SOURCE_CORE1, -80.0f, -20.0f, 1.0f);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, -80.0f, -20.0f, 1.0f);
    assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
        params.planningVxMin, params.planningVyMin) - 1.0f) < 0.0001f);
    assert(output.plan.vx < 0.0f && output.plan.vy < 0.0f);

    params.planningTdVxEnable = 1u;
    params.planningTdVyEnable = 1u;
    params.planningTdRvx = 100.0f;
    params.planningTdRvy = 100.0f;
    params.planningTdN = 2.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    for (i = 0u; i < 20u; ++i)
    {
        output = stepWithCandidate(BEACON_SOURCE_CORE1, 50.0f, 5.0f, 1.0f);
        if (output.plan.vx != 0.0f || output.plan.vy != 0.0f) break;
    }
    assert(output.plan.vx != 0.0f || output.plan.vy != 0.0f);
    assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
        params.planningVxMin, params.planningVyMin) - 1.0f) < 0.001f);
    assert(fabsf(output.plan.vx) <= params.planningVxMax);
    assert(fabsf(output.plan.vy) <= params.planningVyMax);
}

static void testStartupForwardRespectsFirstGoAndPlanarMinimum(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    params.planningVxMin = 0.5f;
    params.planningVyMin = 0.25f;
    params.planningVxSlewPerS = 1000.0f;
    params.planningFirstBeaconForwardSpeed = 0.1f;
    params.planningFirstBeaconForwardEnable = 0u;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = step(BEACON_NAV_COMMAND_STARTUP_FORWARD);
    assert(output.plan.valid == 0u);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f && output.plan.wz == 0.0f);

    params.planningFirstBeaconForwardEnable = 1u;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = step(BEACON_NAV_COMMAND_STARTUP_FORWARD);
    assert(output.plan.valid == 1u);
    assert(fabsf(output.plan.vx - 0.5f) < 0.0001f);
    assert(output.plan.vy == 0.0f);
}

static void testPlanarMinimumTailAndSearchZero(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    uint8_t i;
    params.planningVxMin = 0.5f;
    params.planningVyMin = 0.25f;
    params.planningVxSlewPerS = 1.0f;
    params.planningVySlewPerS = 1.0f;
    params.planningSearchEnable = 1u;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    for (i = 0u; i < 5u; ++i)
        output = stepWithCandidate(BEACON_SOURCE_CORE1, 50.0f, 5.0f, 1.0f);
    assert(output.snapshot.cmdVx > 0.0f && output.snapshot.cmdVy > 0.0f);

    output = stepWithCandidateState(BEACON_SOURCE_CORE1,
        50.0f, 5.0f, 0.0f, 0u, 1u);
    assert(output.snapshot.targetHolding == 1u);
    assert(output.snapshot.cmdVx > 0.0f && output.snapshot.cmdVy > 0.0f);
    assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
        params.planningVxMin, params.planningVyMin) - 1.0f) < 0.0001f);
    for (i = 0u; i < 8u &&
        (output.snapshot.cmdVx != 0.0f || output.snapshot.cmdVy != 0.0f); ++i)
    {
        output = stepWithCandidateState(BEACON_SOURCE_CORE1,
            50.0f, 5.0f, 0.0f, 0u, 1u);
        if (output.snapshot.cmdVx != 0.0f || output.snapshot.cmdVy != 0.0f)
            assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
                params.planningVxMin, params.planningVyMin) - 1.0f) < 0.0001f);
    }
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f);

    for (i = 0u; i < 3u; ++i)
        output = stepWithCandidate(BEACON_SOURCE_CORE1, 50.0f, 5.0f, 1.0f);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 0.0f, 0.0f, 1.0f);
    assert(output.snapshot.cmdVx > 0.0f && output.snapshot.cmdVy > 0.0f);
    assert(fabsf(ellipseQ2(output.plan.vx, output.plan.vy,
        params.planningVxMin, params.planningVyMin) - 1.0f) < 0.0001f);

    output = stepSearch();
    assert(output.snapshot.state == BEACON_NAV_SEARCH);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f);
}

static void testSnapshotIsTheOnlyPoseInput(void)
{
    beaconNavigatorOutputStruct output;
    beginEpisode();
    output = step(BEACON_NAV_COMMAND_BARRIER);
    assert(output.snapshot.poseValid == 1u);
    assert(output.snapshot.poseHeadingValid == 1u);
    assert(fabsf(output.snapshot.poseRawX - 50.0f) < 0.001f);
    assert(fabsf(output.snapshot.poseRawY - 40.0f) < 0.001f);
    assert(output.plan.valid == 0u);

    poseSnapshot.x = 51.0f;
    poseSnapshot.y = 41.0f;
    poseSnapshot.positionHolding = 1u;
    output = step(BEACON_NAV_COMMAND_STARTUP_FORWARD);
    assert(fabsf(output.snapshot.poseRawX - 51.0f) < 0.001f);
    assert(fabsf(output.snapshot.poseRawY - 41.0f) < 0.001f);
    assert(output.snapshot.poseHolding == 1u);
}

static void testHeadingValidityIsIndependent(void)
{
    beaconNavigatorOutputStruct output;
    beginEpisode();
    poseSnapshot.headingValid = 0u;
    output = step(BEACON_NAV_COMMAND_STARTUP_FORWARD);
    assert(output.snapshot.poseValid == 1u);
    assert(output.snapshot.poseHeadingValid == 0u);
}

static void testSupervisorGateFailsClosed(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    beginEpisode();
    params.core3PlanningKpWz = 0.5f;
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE3, 1.0f, 1.0f, 1.0f);
    assert(output.snapshot.state == BEACON_NAV_TRACK);
    assert(output.plan.valid == 1u);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);

    poseSnapshot.motionPermitted = 0u;
    poseSnapshot.stage = CORE0_POSE_STAGE_ZERO_WAIT;
    output = stepWithCandidate(BEACON_SOURCE_CORE3, 1.0f, 1.0f, 1.0f);
    assert(output.plan.valid == 0u);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f && output.plan.wz == 0.0f);
    assert(output.snapshot.cmdVx == 0.0f && output.snapshot.cmdVy == 0.0f &&
        output.snapshot.cmdWz == 0.0f);
    poseSnapshot.motionPermitted = 1u;
    poseSnapshot.stage = CORE0_POSE_STAGE_FRESH;
    output = stepWithCandidate(BEACON_SOURCE_CORE3, 1.0f, 1.0f, 1.0f);
    assert(output.plan.valid == 1u);
    assert(fabsf(output.snapshot.cmdVx) < 0.2f);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
}

static void testDefaultTrackYawIsZeroForEverySource(void)
{
    beaconNavigatorOutputStruct output;
    beginEpisode();
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 1.0f, 10.0f, 1.0f);
    assert(output.plan.valid == 1u);
    assert(output.snapshot.cmdWz == 0.0f);
    assert(output.plan.wz == 0.0f);

    beginEpisode();
    output = stepWithCandidate(BEACON_SOURCE_CORE3, -1.0f, 0.01f, 1.0f);
    assert(output.snapshot.cmdWz == 0.0f && output.plan.wz == 0.0f);
    beginEpisode();
    output = stepWithCandidate(BEACON_SOURCE_CORE4, 1.0f, -1.0f, 0.5f);
    assert(output.snapshot.cmdWz == 0.0f && output.plan.wz == 0.0f);
}

static void testSearchUsesYawMinimumOutput(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorCommandStruct command;
    beaconNavigatorOutputStruct output;
    beginEpisode();
    params.planningSearchEnable = 1u;
    params.planningWzMin = 0.5f;
    params.planningWzSlewPerS = 10.0f;
    beaconNavigatorApplyParams(&params);
    memset(&command, 0, sizeof(command));
    command.kind = BEACON_NAV_COMMAND_CANDIDATE;
    command.searchActive = 1u;
    command.searchDirection = 1;
    command.dtS = 0.01f;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    assert(output.plan.valid == 1u);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
    assert(fabsf(output.plan.wz - 0.5f) < 0.0001f);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f);
}

static void testHeadingTimeoutSearchBeatsStartupForward(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    core1NavigationDecisionInput decisionInput;
    beaconNavigatorCommandStruct command;
    beaconNavigatorOutputStruct output;
    core1NavigationDecisionKind decision;
    beginEpisode();
    params.planningSearchEnable = 1u;
    params.planningFirstBeaconForwardEnable = 1u;
    params.planningFirstBeaconForwardSpeed = 0.8f;
    beaconNavigatorApplyParams(&params);
    poseSnapshot.headingValid = 0u;
    memset(&decisionInput, 0, sizeof(decisionInput));
    decisionInput.startupForwardActive = 1u;
    decisionInput.searchActive = 1u;
    decision = core1NavigationDecisionSelect(&decisionInput);
    assert(decision == CORE1_NAV_DECISION_CANDIDATE);
    memset(&command, 0, sizeof(command));
    command.kind = BEACON_NAV_COMMAND_CANDIDATE;
    command.searchActive = 1u;
    command.searchDirection = 1;
    command.dtS = 0.01f;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    assert(output.snapshot.state == BEACON_NAV_SEARCH);
    assert(output.plan.valid == 1u);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f);
    assert(output.plan.wz > 0.0f);
}

static void testZeroAxisLimitDoesNotStopOtherAxes(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    beginEpisode();
    params.planningVxMax = 0.0f;
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 20.0f, 20.0f, 1.0f);
    assert(output.plan.valid == 1u);
    assert(output.snapshot.cmdVx == 0.0f && output.plan.vx == 0.0f);
    assert(output.snapshot.cmdVy > 0.0f && output.plan.vy > 0.0f);
    assert(output.snapshot.cmdWz == 0.0f && output.plan.wz == 0.0f);
}

static void testInitPreservesAppliedParams(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    beginEpisode();
    params.planningKpVx = 0.25f;
    params.planningVxSlewPerS = 1000.0f;
    beaconNavigatorApplyParams(&params);
    beaconNavigatorInit();
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 2.0f, 0.0f, 1.0f);
    assert(fabsf(output.snapshot.cmdVx - 0.5f) < 0.0001f);
}

static void testObserverGeometryFeedsTrackTranslationOnly(void)
{
    beaconTargetContinuity continuity;
    beaconSourceObservationView view;
    beaconConfirmedStruct track;
    beaconTargetContinuityOutput continuityOutput;
    beaconControlCandidate candidate;
    beaconNavigatorOutputStruct output;
    memset(&view, 0, sizeof(view));
    memset(&track, 0, sizeof(track));
    track.trackId = 7u;
    track.centerX = track.predX = 104u;
    track.centerY = track.predY = 70u;
    track.fresh = 1u;
    view.sourceId = BEACON_SOURCE_CORE3;
    view.fresh = 1u;
    view.session = 8u;
    view.observationSeq = 1u;
    view.tracks = &track;
    view.count = 1u;
    view.profile.centerX = 94.0f;
    view.profile.centerY = 60.0f;
    view.profile.scale = 1.0f;
    view.profile.mountYawRad = 1.57079633f;
    view.profile.bodyHeadingRad = 0.0f;
    view.profile.mirrorX = 1u;
    view.profile.errorFwdSign = 1;
    view.profile.errorRightSign = -1;
    view.profile.geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING;
    beaconTargetContinuityInit(&continuity);
    beaconTargetContinuityStep(&continuity, &view, 1u,
        0u, 300u, 1000u, 1u, 1u, 1u, &continuityOutput);
    candidate = continuityOutput.candidate;
    assert(candidate.valid);
    assert(fabsf(candidate.errFwd + 10.0f) < 0.001f);
    assert(fabsf(candidate.errRight - 10.0f) < 0.001f);
    beginEpisode();
    output = stepWithCandidate(BEACON_SOURCE_CORE3,
        candidate.errFwd, candidate.errRight, candidate.intentScale);
    assert(output.snapshot.cmdWz == 0.0f && output.plan.wz == 0.0f);
}

static beaconControlCandidate candidateFromPoint(uint8_t sourceId,
    uint16_t x, uint16_t y, const beaconSourceProfile *profile)
{
    beaconTargetContinuity continuity;
    beaconSourceObservationView view;
    beaconConfirmedStruct track;
    beaconTargetContinuityOutput output;

    memset(&view, 0, sizeof(view));
    memset(&track, 0, sizeof(track));
    track.trackId = 1u;
    track.centerX = track.predX = x;
    track.centerY = track.predY = y;
    track.fresh = 1u;
    view.sourceId = sourceId;
    view.fresh = 1u;
    view.session = 1u;
    view.observationSeq = 1u;
    view.tracks = &track;
    view.count = 1u;
    view.profile = *profile;
    beaconTargetContinuityInit(&continuity);
    beaconTargetContinuityStep(&continuity, &view, 1u,
        0u, 300u, 1000u, 1u, 1u, 1u, &output);
    assert(output.candidate.valid != 0u);
    return output.candidate;
}

static beaconSourceProfile defaultProfile(uint8_t sourceId)
{
    beaconSourceProfile profile;
    memset(&profile, 0, sizeof(profile));
    profile.centerX = 94.0f;
    profile.centerY = 60.0f;
    profile.scale = 1.0f;
    if (sourceId == BEACON_SOURCE_CORE1)
    {
        profile.bodyHeadingRad = 0.0f;
        profile.geometryMode = BEACON_SOURCE_GEOMETRY_DOWNWARD_HEADING;
    }
    else
    {
        profile.bodyHeadingRad = 0.0f;
        if (sourceId == BEACON_SOURCE_CORE3)
        {
            profile.geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED;
            profile.mountYawRad = CORE3_CALIBRATION_YAW_RAD_DEFAULT;
            profile.mirrorX = CORE3_CALIBRATION_MIRROR_X_DEFAULT;
            profile.errorFwdSign = CORE3_CALIBRATION_FWD_SIGN_DEFAULT;
            profile.errorRightSign = CORE3_CALIBRATION_RIGHT_SIGN_DEFAULT;
        }
        else
        {
            profile.mountYawRad = CORE4_CALIBRATION_YAW_RAD_DEFAULT;
            profile.mirrorX = CORE4_CALIBRATION_MIRROR_X_DEFAULT;
            profile.errorFwdSign = CORE4_CALIBRATION_FWD_SIGN_DEFAULT;
            profile.errorRightSign = CORE4_CALIBRATION_RIGHT_SIGN_DEFAULT;
            profile.geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING;
        }
    }
    return profile;
}

static void testObserverGeometryMatchesBaselines(void)
{
    static const float headings[] = {0.0f, 1.57079633f, -1.57079633f, 3.14159265f};
    static const int16_t du[] = {10, -10, 0, 0};
    static const int16_t dv[] = {0, 0, 10, -10};
    beaconSourceProfile c1Profile = defaultProfile(BEACON_SOURCE_CORE1);
    beaconSourceProfile c3Profile = defaultProfile(BEACON_SOURCE_CORE3);
    beaconSourceProfile c4Profile = defaultProfile(BEACON_SOURCE_CORE4);
    uint8_t h;
    uint8_t p;

    for (h = 0u; h < (uint8_t) (sizeof(headings) / sizeof(headings[0])); ++h)
    {
        c1Profile.bodyHeadingRad = headings[h];
        c3Profile.bodyHeadingRad = headings[h];
        c4Profile.bodyHeadingRad = headings[h];
        for (p = 0u; p < (uint8_t) (sizeof(du) / sizeof(du[0])); ++p)
        {
            beaconNavigatorParamViewStruct params = baseParams();
            beaconNavigatorOutputStruct core3NavOutput;
            beaconNavigatorOutputStruct navOutput;
            float expectedFwd = cosf(headings[h]) * (float) du[p] +
                sinf(headings[h]) * (float) dv[p];
            float expectedRight = -sinf(headings[h]) * (float) du[p] +
                cosf(headings[h]) * (float) dv[p];
            float expectedCore3Fwd = (float) dv[p];
            float expectedCore3Right = (float) du[p];
            float roundTripU;
            float roundTripV;
            beaconControlCandidate c1 = candidateFromPoint(BEACON_SOURCE_CORE1,
                (uint16_t) (94 + du[p]), (uint16_t) (60 + dv[p]), &c1Profile);
            beaconControlCandidate c3 = candidateFromPoint(BEACON_SOURCE_CORE3,
                (uint16_t) (94 + du[p]), (uint16_t) (60 + dv[p]), &c3Profile);
            beaconControlCandidate c4 = candidateFromPoint(BEACON_SOURCE_CORE4,
                (uint16_t) (94 + du[p]), (uint16_t) (60 + dv[p]), &c4Profile);

            assert(fabsf(c1.errFwd - expectedFwd) < 0.001f);
            assert(fabsf(c1.errRight - expectedRight) < 0.001f);
            assert(fabsf(c4.errFwd - expectedFwd) < 0.001f);
            assert(fabsf(c4.errRight - expectedRight) < 0.001f);
            assert(fabsf(c3.errFwd - expectedCore3Fwd) < 0.001f);
            assert(fabsf(c3.errRight - expectedCore3Right) < 0.001f);
            assert(beaconTargetContinuityBodyToObserver(&c3Profile,
                c3.errFwd, c3.errRight, &roundTripU, &roundTripV) != 0u);
            assert(fabsf(roundTripU - (float) du[p]) < 0.001f);
            assert(fabsf(roundTripV - (float) dv[p]) < 0.001f);
            assert(beaconTargetContinuityBodyToObserver(&c4Profile,
                c4.errFwd, c4.errRight, &roundTripU, &roundTripV) != 0u);
            assert(fabsf(roundTripU - (float) du[p]) < 0.001f);
            assert(fabsf(roundTripV - (float) dv[p]) < 0.001f);

            params.core3PlanningVxSign = CORE3_PLANNING_VX_SIGN_DEFAULT;
            params.core3PlanningVySign = CORE3_PLANNING_VY_SIGN_DEFAULT;
            params.core3PlanningKpVx = CORE3_PLANNING_KP_VX_DEFAULT;
            params.core3PlanningKpVy = CORE3_PLANNING_KP_VY_DEFAULT;
            beginEpisode();
            beaconNavigatorApplyParams(&params);
            core3NavOutput = stepWithCandidate(BEACON_SOURCE_CORE3,
                c3.errFwd, c3.errRight, c3.intentScale);
            assert(fabsf(core3NavOutput.snapshot.cmdVx -
                (float) CORE3_PLANNING_VX_SIGN_DEFAULT *
                CORE3_PLANNING_KP_VX_DEFAULT * expectedCore3Fwd) < 0.001f);
            assert(fabsf(core3NavOutput.snapshot.cmdVy -
                (float) CORE3_PLANNING_VY_SIGN_DEFAULT *
                CORE3_PLANNING_KP_VY_DEFAULT * expectedCore3Right) < 0.001f);

            params.core4PlanningVxSign = CORE4_PLANNING_VX_SIGN_DEFAULT;
            params.core4PlanningVySign = CORE4_PLANNING_VY_SIGN_DEFAULT;
            params.core4PlanningKpVx = CORE4_PLANNING_KP_VX_DEFAULT;
            params.core4PlanningKpVy = CORE4_PLANNING_KP_VY_DEFAULT;
            beginEpisode();
            beaconNavigatorApplyParams(&params);
            navOutput = stepWithCandidate(BEACON_SOURCE_CORE4,
                c4.errFwd, c4.errRight, c4.intentScale);
            assert(fabsf(navOutput.snapshot.cmdVx -
                (float) CORE4_PLANNING_VX_SIGN_DEFAULT *
                CORE4_PLANNING_KP_VX_DEFAULT * expectedFwd) < 0.001f);
            assert(fabsf(navOutput.snapshot.cmdVy -
                (float) CORE4_PLANNING_VY_SIGN_DEFAULT *
                CORE4_PLANNING_KP_VY_DEFAULT * expectedRight) < 0.001f);
        }
    }
}

static void testObserverTrackYawDefaultsToZero(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE3, 1.0f, 1.0f, 1.0f);
    assert(output.snapshot.cmdWz == 0.0f && output.plan.wz == 0.0f);
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE4, 1.0f, 1.0f, 1.0f);
    assert(output.snapshot.cmdWz == 0.0f && output.plan.wz == 0.0f);
}

static void testCore3FixedGeometryKeepsHoldAndSearchDirection(void)
{
    beaconTargetContinuity continuity;
    beaconTargetContinuityOutput output;
    beaconSourceObservationView view;
    beaconConfirmedStruct track;
    memset(&view, 0, sizeof(view));
    memset(&track, 0, sizeof(track));
    view.sourceId = BEACON_SOURCE_CORE3;
    view.fresh = 1u;
    view.session = 3u;
    view.observationSeq = 1u;
    view.tracks = &track;
    view.count = 1u;
    view.profile = defaultProfile(BEACON_SOURCE_CORE3);
    track.trackId = 1u;
    track.centerX = track.predX = 104u;
    track.centerY = track.predY = 60u;
    track.fresh = 1u;
    beaconTargetContinuityInit(&continuity);
    beaconTargetContinuityStep(&continuity, &view, 1u,
        0u, 300u, 1000u, 1u, 1u, 1u, &output);
    assert(output.candidate.valid != 0u);
    assert(fabsf(output.candidate.errFwd) < 0.001f);
    assert(fabsf(output.candidate.errRight - 10.0f) < 0.001f);

    view.fresh = 0u;
    view.profile.bodyHeadingRad = 1.57079633f;
    beaconTargetContinuityStep(&continuity, &view, 1u,
        100u, 300u, 1000u, 1u, 1u, 1u, &output);
    assert(output.candidate.valid != 0u && output.candidate.holding != 0u);
    assert(fabsf(output.candidate.errFwd) < 0.001f);
    assert(fabsf(output.candidate.errRight - 10.0f) < 0.001f);

    beaconTargetContinuityInit(&continuity);
    view.fresh = 1u;
    view.observationSeq = 2u;
    track.centerX = track.predX = 94u;
    track.centerY = track.predY = 70u;
    beaconTargetContinuityStep(&continuity, &view, 1u,
        1000u, 300u, 1000u, 1u, 1u, 1u, &output);
    assert(output.candidate.valid != 0u);
    assert(output.searchDirection == 1);
    view.fresh = 0u;
    beaconTargetContinuityStep(&continuity, &view, 1u,
        1301u, 300u, 1000u, 1u, 1u, 1u, &output);
    assert(output.candidate.valid == 0u && output.searchActive != 0u);
    assert(output.searchDirection == 1);
}

static void testObserverHeadingCalibrationRoundTrip(void)
{
    beaconSourceProfile profile;
    beaconControlCandidate candidate;
    float rawU;
    float rawV;
    float u;
    float v;
    float c;
    float s;
    float fixedFwd;
    float fixedRight;
    float expectedFwd;
    float expectedRight;

    memset(&profile, 0, sizeof(profile));
    profile.centerX = 94.0f;
    profile.centerY = 60.0f;
    profile.scale = 1.7f;
    profile.mountYawRad = 0.37f;
    profile.bodyHeadingRad = -0.83f;
    profile.mirrorX = 1u;
    profile.errorFwdSign = -1;
    profile.errorRightSign = 1;
    profile.geometryMode = BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING;
    rawU = 10.0f * profile.scale;
    rawV = -7.0f * profile.scale;
    u = -rawU;
    v = rawV;
    c = cosf(profile.mountYawRad);
    s = sinf(profile.mountYawRad);
    fixedRight = c * u - s * v;
    fixedFwd = -(s * u + c * v);
    c = cosf(profile.bodyHeadingRad);
    s = sinf(profile.bodyHeadingRad);
    expectedFwd = c * fixedFwd + s * fixedRight;
    expectedRight = -s * fixedFwd + c * fixedRight;
    candidate = candidateFromPoint(BEACON_SOURCE_CORE4, 104u, 53u, &profile);
    assert(fabsf(candidate.errFwd - expectedFwd) < 0.001f);
    assert(fabsf(candidate.errRight - expectedRight) < 0.001f);
    assert(beaconTargetContinuityBodyToObserver(&profile,
        candidate.errFwd, candidate.errRight, &u, &v) != 0u);
    assert(fabsf(u - rawU) < 0.001f);
    assert(fabsf(v - rawV) < 0.001f);

    candidate = candidateFromPoint(BEACON_SOURCE_CORE3, 104u, 53u, &profile);
    assert(beaconTargetContinuityBodyToObserver(&profile,
        candidate.errFwd, candidate.errRight, &u, &v) != 0u);
    assert(fabsf(u - rawU) < 0.001f);
    assert(fabsf(v - rawV) < 0.001f);
}

static void applyDefaultMotionSigns(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    params.planningVxSign = PLANNING_VX_SIGN_DEFAULT;
    params.planningVySign = PLANNING_VY_SIGN_DEFAULT;
    params.planningWzSign = PLANNING_WZ_SIGN_DEFAULT;
    params.core3PlanningVxSign = CORE3_PLANNING_VX_SIGN_DEFAULT;
    params.core3PlanningVySign = CORE3_PLANNING_VY_SIGN_DEFAULT;
    params.core4PlanningVxSign = CORE4_PLANNING_VX_SIGN_DEFAULT;
    params.core4PlanningVySign = CORE4_PLANNING_VY_SIGN_DEFAULT;
    beaconNavigatorApplyParams(&params);
}

static void testDefaultSourcePolarity(void)
{
    beaconSourceProfile profile;
    beaconControlCandidate uCandidate;
    beaconControlCandidate vCandidate;
    beaconNavigatorOutputStruct output;

    profile = defaultProfile(BEACON_SOURCE_CORE1);
    uCandidate = candidateFromPoint(BEACON_SOURCE_CORE1, 104u, 60u, &profile);
    vCandidate = candidateFromPoint(BEACON_SOURCE_CORE1, 94u, 70u, &profile);
    assert(fabsf(uCandidate.errFwd - 10.0f) < 0.001f && fabsf(uCandidate.errRight) < 0.001f);
    assert(fabsf(vCandidate.errFwd) < 0.001f && fabsf(vCandidate.errRight - 10.0f) < 0.001f);
    beginEpisode();
    poseSnapshot.headingRad = 0.0f;
    applyDefaultMotionSigns();
    output = stepWithCandidate(BEACON_SOURCE_CORE1, uCandidate.errFwd, uCandidate.errRight, 1.0f);
    assert(output.plan.vx > 0.0f);
    beginEpisode();
    poseSnapshot.headingRad = 0.0f;
    applyDefaultMotionSigns();
    output = stepWithCandidate(BEACON_SOURCE_CORE1, vCandidate.errFwd, vCandidate.errRight, 1.0f);
    assert(output.plan.vy < 0.0f);

    profile = defaultProfile(BEACON_SOURCE_CORE4);
    uCandidate = candidateFromPoint(BEACON_SOURCE_CORE4, 104u, 60u, &profile);
    vCandidate = candidateFromPoint(BEACON_SOURCE_CORE4, 94u, 70u, &profile);
    assert(fabsf(uCandidate.errFwd - 10.0f) < 0.001f && fabsf(uCandidate.errRight) < 0.001f);
    assert(fabsf(vCandidate.errFwd) < 0.001f && fabsf(vCandidate.errRight - 10.0f) < 0.001f);
    beginEpisode();
    poseSnapshot.headingRad = 0.0f;
    applyDefaultMotionSigns();
    output = stepWithCandidate(BEACON_SOURCE_CORE4, uCandidate.errFwd, uCandidate.errRight, 1.0f);
    assert(output.plan.vx > 0.0f);
    beginEpisode();
    poseSnapshot.headingRad = 0.0f;
    applyDefaultMotionSigns();
    output = stepWithCandidate(BEACON_SOURCE_CORE4, vCandidate.errFwd, vCandidate.errRight, 1.0f);
    assert(output.plan.vy < 0.0f);

    profile = defaultProfile(BEACON_SOURCE_CORE3);
    uCandidate = candidateFromPoint(BEACON_SOURCE_CORE3, 104u, 60u, &profile);
    vCandidate = candidateFromPoint(BEACON_SOURCE_CORE3, 94u, 70u, &profile);
    assert(fabsf(uCandidate.errFwd) < 0.001f && fabsf(uCandidate.errRight - 10.0f) < 0.001f);
    assert(fabsf(vCandidate.errFwd - 10.0f) < 0.001f && fabsf(vCandidate.errRight) < 0.001f);
}

static void testObserverYawUsesLateralPixelErrorAndSourceContinuity(void)
{
    static const float fwd[] = {50.0f, -50.0f, 50.0f, -50.0f};
    static const float right[] = {10.0f, 10.0f, -10.0f, 0.0f};
    static const float expected[] = {0.25f, 0.25f, -0.25f, 0.0f};
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    uint8_t i;

    params.core3PlanningKpWz = 0.025f;
    params.core4PlanningKpWz = 0.025f;
    params.core3PlanningWzSign = 1;
    params.core4PlanningWzSign = -1;
    params.planningWzMax = 5.0f;
    params.planningWzSlewPerS = 1000.0f;

    for (i = 0u; i < 4u; ++i)
    {
        beginEpisode();
        beaconNavigatorApplyParams(&params);
        output = stepWithCandidate(BEACON_SOURCE_CORE3, fwd[i], right[i], 1.0f);
        assert(fabsf(output.snapshot.cmdWz - expected[i]) < 0.0001f);
        assert(output.plan.sourceId == CORE1_PLAN_SOURCE_CORE3);
        assert(fabsf(output.plan.wz - output.snapshot.cmdWz) < 0.0001f);

        beginEpisode();
        beaconNavigatorApplyParams(&params);
        output = stepWithCandidate(BEACON_SOURCE_CORE4, fwd[i], right[i], 1.0f);
        assert(fabsf(output.snapshot.cmdWz + expected[i]) < 0.0001f);
        assert(output.plan.sourceId == CORE1_PLAN_SOURCE_CORE4);
        assert(fabsf(output.plan.wz - output.snapshot.cmdWz) < 0.0001f);
    }

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE3, 50.0f, 10.0f, 0.5f);
    assert(fabsf(output.snapshot.cmdWz - 0.125f) < 0.0001f);

    params.planningWzMax = 0.1f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE3, 50.0f, 10.0f, 1.0f);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);

    /* C4 -> C1必须同拍清除cmd/output/slew/TD旋转尾巴。 */
    params.planningWzMax = 5.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidate(BEACON_SOURCE_CORE4, 1.0f, -1.0f, 1.0f);
    assert(output.plan.wz > 0.0f);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 1.0f, -1.0f, 1.0f);
    assert(output.snapshot.cmdWz == 0.0f && output.snapshot.wz == 0.0f);
    assert(output.plan.sourceId == CORE1_PLAN_SOURCE_CORE1);
    assert(output.plan.wz == 0.0f);

    /* C3 -> C4保留yaw整形状态；不同来源的session不互相比较。 */
    params.core3PlanningKpWz = 0.5f;
    params.core4PlanningKpWz = 0.5f;
    params.planningWzSlewPerS = 10.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.3f) < 0.0001f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE4, 8u, 77u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.2f) < 0.0001f);

    /* 观察源TRACK <-> SEARCH连续；STARTUP仍同拍清零。 */
    params.planningSearchEnable = 1u;
    params.planningSearchWz = 0.5f;
    params.planningWzSign = -1;
    beaconNavigatorApplyParams(&params);
    output = stepSearch();
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.2f) < 0.0001f);
    output = stepSearch();
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
    output = stepWithCandidate(BEACON_SOURCE_CORE1, 1.0f, 1.0f, 1.0f);
    assert(output.snapshot.cmdWz == 0.0f && output.snapshot.wz == 0.0f &&
        output.plan.wz == 0.0f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
    output = step(BEACON_NAV_COMMAND_STARTUP_FORWARD);
    assert(output.snapshot.cmdWz == 0.0f && output.plan.wz == 0.0f);
}

static void testTrackIdentityBoundariesAndPlanSemanticGate(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    planToLinkStruct plan;
    uint8_t state;
    uint8_t source;

    params.core3PlanningKpWz = 0.5f;
    params.core3PlanningWzSign = 1;
    params.core3PlanningKpVx = 1.0f;
    params.planningVxMax = 5.0f;
    params.planningVxSlewPerS = 10.0f;
    params.planningWzMax = 5.0f;
    params.planningWzSlewPerS = 10.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 10u,
        1.0f, -1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz) < 0.0001f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 10u,
        1.0f, -1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz + 0.1f) < 0.0001f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 11u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
    assert(fabsf(output.snapshot.cmdVx - 0.1f) < 0.0001f);
    assert(output.snapshot.targetTrackId == 2u);
    assert(output.snapshot.targetSession == 11u);

    output = step(BEACON_NAV_COMMAND_BARRIER);
    assert(output.snapshot.cmdWz == 0.0f && output.snapshot.wz == 0.0f &&
        output.plan.wz == 0.0f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 11u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);
    beaconNavigatorResetForRejoin();
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 11u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(output.snapshot.cmdWz - 0.1f) < 0.0001f);

    /* 新身份不得继承旧目标已经打开的死区Schmitt状态。 */
    params.planningDeadzoneEnterPx = 4.0f;
    params.planningDeadzoneExitPx = 2.0f;
    params.planningVxSlewPerS = 1000.0f;
    params.planningVySlewPerS = 1000.0f;
    params.planningWzSlewPerS = 1000.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 1u,
        5.0f, 0.0f, 1.0f, 1u, 0u);
    assert(output.plan.vx != 0.0f);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 1u,
        3.0f, 0.0f, 1.0f, 1u, 0u);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f &&
        output.plan.wz == 0.0f);

    /* 非有限连续性比例必须让计划失效，不能伪装成valid零运动。 */
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 1u,
        10.0f, 10.0f, NAN, 1u, 0u);
    assert(output.plan.valid == 0u && output.plan.state ==
        CORE1_PLAN_STATE_IDLE);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 1u,
        10.0f, 10.0f, INFINITY, 1u, 0u);
    assert(output.plan.valid == 0u && output.plan.vx == 0.0f &&
        output.plan.vy == 0.0f && output.plan.wz == 0.0f);

    /* 未定义来源不得退化为C1平移控制。 */
    output = stepWithCandidateIdentity(2u, 1u, 1u, 10.0f, 10.0f,
        1.0f, 1u, 0u);
    assert(output.plan.valid == 0u && output.plan.sourceId ==
        CORE1_PLAN_SOURCE_NONE);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f &&
        output.plan.wz == 0.0f);

    for (state = CORE1_PLAN_STATE_IDLE; state <= CORE1_PLAN_STATE_SEARCH;
         state++)
    {
        for (source = 0u; source <= 4u; source++)
        {
            uint8_t expected = (uint8_t) (((state == CORE1_PLAN_STATE_TRACK) &&
                ((source == CORE1_PLAN_SOURCE_CORE1) ||
                 (source == CORE1_PLAN_SOURCE_CORE3) ||
                 (source == CORE1_PLAN_SOURCE_CORE4))) ||
                (((state == CORE1_PLAN_STATE_IDLE) ||
                  (state == CORE1_PLAN_STATE_STARTUP_FORWARD) ||
                  (state == CORE1_PLAN_STATE_SEARCH)) &&
                 (source == CORE1_PLAN_SOURCE_NONE)));
            assert(core1PlanStateSourceValid(state, source) == expected);
        }
    }
    assert(core1PlanStateSourceValid(0xFFu, CORE1_PLAN_SOURCE_NONE) == 0u);
    assert(core1PlanYawAllowed(CORE1_PLAN_STATE_SEARCH,
        CORE1_PLAN_SOURCE_NONE) != 0u);
    assert(core1PlanYawAllowed(CORE1_PLAN_STATE_TRACK,
        CORE1_PLAN_SOURCE_CORE1) == 0u);
    assert(core1PlanYawAllowed(CORE1_PLAN_STATE_TRACK,
        CORE1_PLAN_SOURCE_CORE3) != 0u);
    assert(core1PlanYawAllowed(CORE1_PLAN_STATE_TRACK, 2u) == 0u);

    memset(&plan, 0, sizeof(plan));
    plan.valid = 1u;
    plan.state = CORE1_PLAN_STATE_IDLE;
    assert(core1PlanMotionSemanticsValid(&plan) == 0u);
    plan.state = CORE1_PLAN_STATE_SEARCH;
    plan.wz = 0.2f;
    assert(core1PlanMotionSemanticsValid(&plan) != 0u);
    plan.vx = 0.1f;
    assert(core1PlanMotionSemanticsValid(&plan) == 0u);
    plan.vx = 0.0f;
    plan.state = CORE1_PLAN_STATE_STARTUP_FORWARD;
    plan.wz = 0.0f;
    plan.vx = 0.5f;
    assert(core1PlanMotionSemanticsValid(&plan) != 0u);
    plan.vy = 0.1f;
    assert(core1PlanMotionSemanticsValid(&plan) == 0u);
    plan.vy = 0.0f;
    plan.state = CORE1_PLAN_STATE_TRACK;
    plan.sourceId = CORE1_PLAN_SOURCE_CORE1;
    assert(core1PlanMotionSemanticsValid(&plan) != 0u);
    plan.wz = 0.1f;
    assert(core1PlanMotionSemanticsValid(&plan) == 0u);
    plan.sourceId = CORE1_PLAN_SOURCE_CORE3;
    assert(core1PlanMotionSemanticsValid(&plan) != 0u);
    plan.valid = 2u;
    assert(core1PlanMotionSemanticsValid(&plan) == 0u);

    /* cm7_0实际使用的提取器必须把损坏计划三轴归零。 */
    plan.valid = 1u;
    plan.state = CORE1_PLAN_STATE_SEARCH;
    plan.sourceId = CORE1_PLAN_SOURCE_NONE;
    plan.vx = 0.1f;
    plan.vy = 0.0f;
    plan.wz = 0.3f;
    {
        float vx = 9.0f;
        float vy = 9.0f;
        float wz = 9.0f;
        assert(core1PlanExtractMotion(&plan, &vx, &vy, &wz) == 0u);
        assert(vx == 0.0f && vy == 0.0f && wz == 0.0f);
        plan.vx = 0.0f;
        assert(core1PlanExtractMotion(&plan, &vx, &vy, &wz) != 0u);
        assert(vx == 0.0f && vy == 0.0f && wz == 0.3f);
        plan.state = CORE1_PLAN_STATE_TRACK;
        plan.sourceId = CORE1_PLAN_SOURCE_CORE1;
        plan.vx = 0.2f;
        plan.wz = 0.4f;
        assert(core1PlanExtractMotion(&plan, &vx, &vy, &wz) == 0u);
        assert(vx == 0.0f && vy == 0.0f && wz == 0.0f);
        plan.wz = 0.0f;
        assert(core1PlanExtractMotion(&plan, &vx, &vy, &wz) != 0u);
        assert(vx == 0.2f && vy == 0.0f && wz == 0.0f);
    }
}

static void testYawTdSurvivesLegalIdentityChanges(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct referenceSecond;
    beaconNavigatorOutputStruct reference;
    beaconNavigatorOutputStruct changed;

    params.core3PlanningKpWz = 0.5f;
    params.core4PlanningKpWz = 0.5f;
    params.core3PlanningWzSign = 1;
    params.core4PlanningWzSign = -1;
    params.planningWzMax = 5.0f;
    params.planningWzSlewPerS = 1000.0f;
    params.planningTdWzEnable = 1u;
    params.planningTdRwz = 100.0f;
    params.planningTdN = 2.0f;
    params.planningSearchEnable = 1u;
    params.planningSearchWz = 0.5f;
    params.planningWzSign = 1;

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    (void) stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    referenceSecond = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    reference = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    (void) stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    (void) stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    changed = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(changed.snapshot.cmdWz - reference.snapshot.cmdWz) < 0.0001f);
    assert(fabsf(changed.snapshot.wz - reference.snapshot.wz) < 0.0001f);

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    (void) stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    (void) stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    changed = stepWithCandidateIdentity(BEACON_SOURCE_CORE4, 9u, 77u,
        1.0f, -1.0f, 1.0f, 1u, 0u);
    assert(fabsf(changed.snapshot.cmdWz - reference.snapshot.cmdWz) < 0.0001f);
    assert(fabsf(changed.snapshot.wz - reference.snapshot.wz) < 0.0001f);

    beginEpisode();
    beaconNavigatorApplyParams(&params);
    (void) stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 1u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    changed = stepSearch();
    assert(fabsf(changed.snapshot.cmdWz - referenceSecond.snapshot.cmdWz) < 0.0001f);
    assert(fabsf(changed.snapshot.wz - referenceSecond.snapshot.wz) < 0.0001f);
    changed = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 2u, 10u,
        1.0f, 1.0f, 1.0f, 1u, 0u);
    assert(fabsf(changed.snapshot.cmdWz - reference.snapshot.cmdWz) < 0.0001f);
    assert(fabsf(changed.snapshot.wz - reference.snapshot.wz) < 0.0001f);
}

static void testInvalidSearchClearsCandidateDiagnostics(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    beginEpisode();
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 7u, 19u,
        5.0f, 2.0f, 1.0f, 1u, 0u);
    assert(output.snapshot.targetTrackId == 7u);
    params.planningSearchEnable = 0u;
    beaconNavigatorApplyParams(&params);
    output = stepSearch();
    assert(output.snapshot.state == BEACON_NAV_IDLE);
    assert(output.snapshot.valid == 0u);
    assert(output.snapshot.sourceId == BEACON_SOURCE_NONE);
    assert(output.snapshot.targetTrackId == 0u);
    assert(output.snapshot.targetSession == 0u);
    assert(output.snapshot.controlX == 0u && output.snapshot.controlY == 0u);
    assert(output.plan.valid == 0u && output.plan.sourceId ==
        CORE1_PLAN_SOURCE_NONE);
}

static void testInvalidControlPeriodFailsClosed(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorCommandStruct command;
    beaconNavigatorOutputStruct output;
    beaconControlCandidate candidate;

    beginEpisode();
    params.core3PlanningKpWz = 0.5f;
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidateIdentity(BEACON_SOURCE_CORE3, 9u, 21u,
        5.0f, 2.0f, 1.0f, 1u, 0u);
    assert(output.snapshot.cmdWz != 0.0f);
    memset(&candidate, 0, sizeof(candidate));
    candidate.valid = 1u;
    candidate.fresh = 1u;
    candidate.sourceId = BEACON_SOURCE_CORE3;
    candidate.trackId = 9u;
    candidate.session = 21u;
    candidate.errFwd = 5.0f;
    candidate.errRight = 2.0f;
    candidate.intentScale = 1.0f;
    memset(&command, 0, sizeof(command));
    command.kind = BEACON_NAV_COMMAND_CANDIDATE;
    command.candidate = &candidate;
    command.dtS = NAN;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    assert(output.snapshot.state == BEACON_NAV_IDLE &&
        output.plan.valid == 0u && output.snapshot.targetTrackId == 0u);
    assert(output.plan.vx == 0.0f && output.plan.vy == 0.0f &&
        output.plan.wz == 0.0f);

    memset(&command, 0, sizeof(command));
    command.kind = BEACON_NAV_COMMAND_STARTUP_FORWARD;
    command.dtS = INFINITY;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    assert(output.snapshot.state == BEACON_NAV_IDLE &&
        output.plan.valid == 0u);

    params.planningSearchEnable = 1u;
    beaconNavigatorApplyParams(&params);
    memset(&command, 0, sizeof(command));
    command.kind = BEACON_NAV_COMMAND_CANDIDATE;
    command.searchActive = 1u;
    command.searchDirection = 1;
    command.dtS = 0.0f;
    command.pose = &poseSnapshot;
    beaconNavigatorStep(&command, &output);
    assert(output.snapshot.state == BEACON_NAV_IDLE &&
        output.plan.valid == 0u && output.plan.wz == 0.0f);
    command.dtS = -0.01f;
    beaconNavigatorStep(&command, &output);
    assert(output.snapshot.state == BEACON_NAV_IDLE &&
        output.plan.valid == 0u && output.plan.vx == 0.0f &&
        output.plan.vy == 0.0f && output.plan.wz == 0.0f);
}

static void testEdgeHoldYawShapingOrder(void)
{
    beaconNavigatorParamViewStruct params = baseParams();
    beaconNavigatorOutputStruct output;
    params.core3PlanningKpWz = 1.0f;
    params.core3PlanningWzSign = 1;
    params.planningWzMax = 5.0f;
    params.planningWzSlewPerS = 1000.0f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidateState(BEACON_SOURCE_CORE3, 1.0f, 1.0f,
        0.5f, 0u, 1u);
    assert(fabsf(output.snapshot.cmdWz - 0.5f) < 0.0001f);
    assert(fabsf(output.plan.wz - 0.5f) < 0.0001f);

    params.planningWzMin = 0.5f;
    beginEpisode();
    beaconNavigatorApplyParams(&params);
    output = stepWithCandidateState(BEACON_SOURCE_CORE3, 1.0f, 0.1f,
        0.1f, 0u, 1u);
    assert(fabsf(output.plan.wz - 0.5f) < 0.0001f);
}

int main(void)
{
    testSnapshotIsTheOnlyPoseInput();
    testHeadingValidityIsIndependent();
    testSupervisorGateFailsClosed();
    testDefaultTrackYawIsZeroForEverySource();
    testSearchUsesYawMinimumOutput();
    testPlanarMinimumProjectsRadially();
    testPlanarMinimumCompatibilityAndDefenses();
    testPlanarMinimumIsFinalTranslationStage();
    testStartupForwardRespectsFirstGoAndPlanarMinimum();
    testPlanarMinimumTailAndSearchZero();
    testHeadingTimeoutSearchBeatsStartupForward();
    testZeroAxisLimitDoesNotStopOtherAxes();
    testInitPreservesAppliedParams();
    testObserverGeometryFeedsTrackTranslationOnly();
    testDefaultSourcePolarity();
    testObserverGeometryMatchesBaselines();
    testObserverTrackYawDefaultsToZero();
    testCore3FixedGeometryKeepsHoldAndSearchDirection();
    testObserverHeadingCalibrationRoundTrip();
    testObserverYawUsesLateralPixelErrorAndSourceContinuity();
    testTrackIdentityBoundariesAndPlanSemanticGate();
    testYawTdSurvivesLegalIdentityChanges();
    testInvalidSearchClearsCandidateDiagnostics();
    testInvalidControlPeriodFailsClosed();
    testEdgeHoldYawShapingOrder();
    puts("core1 pose observation tests passed");
    return 0;
}
