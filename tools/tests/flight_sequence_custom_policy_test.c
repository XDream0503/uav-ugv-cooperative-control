#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "flightSequencePolicyInternal.h"
#include "flightParams.h"
#include "coreDataTransfer.h"
#include "uartLinkProto.h"

static flightParamsStruct params;
static altitudeHoldSnapshotStruct altitudeState;
static uint8_t invalidPolicyOutput;
static uint8_t policyScenario;

void flightParamsGetActive(flightParamsStruct *out) { *out = params; }
void motionFeedforwardDiffInit(void) {}
void motionFeedforwardDiffApplyParams(void) {}
void motionFeedforwardDiffReset(void) {}
void motionFeedforwardDiffUpdate(float x, float y, uint32_t seq, uint32_t now)
{ (void)x; (void)y; (void)seq; (void)now; }
float motionFeedforwardDiffGetDvX(void) { return 0.0f; }
float motionFeedforwardDiffGetDvY(void) { return 0.0f; }
void pidFlightControllerSetIdleThrottleMode(uint8_t active) { (void)active; }
void altitudeHoldSetControlEnabled(uint8_t enabled) { (void)enabled; }
void altitudeHoldSetTargetMm(float value) { (void)value; }
void altitudeHoldUpdate(uint32_t nowMs) { (void)nowMs; }
void altitudeHoldGetSnapshot(altitudeHoldSnapshotStruct *out) { *out = altitudeState; }

void flightSequencePolicyReset(flightSequenceResetReasonEnum reason) { (void)reason; }

/* 测试Policy：以寻灯超时作为额外arm/takeoff触发源。 */
void flightSequencePolicySelectTriggers(const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision)
{
    (void)context;
    if (facts->beaconStateValid && facts->beaconSearchTimedOut)
    {
        decision->actionMask = (policyScenario == 3u) ?
            FLIGHT_SEQUENCE_POLICY_ACTION_LAND :
            (FLIGHT_SEQUENCE_POLICY_ACTION_ARM | FLIGHT_SEQUENCE_POLICY_ACTION_TAKEOFF);
        decision->triggerSources = FLIGHT_SEQUENCE_TRIGGER_POLICY_CUSTOM0;
        decision->triggerEventSeq = facts->beaconStateSeq;
        decision->triggerEventValid = 1u;
        decision->primaryReason = FLIGHT_SEQUENCE_REASON_POLICY_CUSTOM0;
    }
}

/* 测试Policy：缓升期注入机体系位置命令；第二场景故意注入NaN。 */
void flightSequencePolicyApplyStage(const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision)
{
    (void)facts;
    if (policyScenario == 1u && context->stage == FLIGHT_SEQUENCE_STAGE_DESCENDING)
    {
        decision->touchdown = 1u;
        decision->overrideMask = FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION;
        decision->stageTransitionReady = 0u;
        return;
    }
    if (policyScenario == 2u)
    {
        decision->overrideMask = FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL |
            FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION;
        decision->altitudeControlEnable = 1u;
        decision->idleThrottleMode = 1u;
        decision->stageTransitionReady = 1u;
        return;
    }
    if (policyScenario == 4u && context->stage == FLIGHT_SEQUENCE_STAGE_DESCENDING)
    {
        decision->overrideMask = FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION;
        decision->bodyVelocityFwdMps = 0.3f;
        decision->bodyVelocityRightMps = 0.2f;
        decision->yawRateRadS = 0.1f;
        decision->localPositionValid = 1u;
        return;
    }
    if (context->stage != FLIGHT_SEQUENCE_STAGE_RAMP) return;
    decision->overrideMask = FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION;
    decision->altitudeTargetMm = (invalidPolicyOutput == 1u) ?
        (0.0f / 0.0f) : ((invalidPolicyOutput == 2u) ? 5000.0f : 600.0f);
    decision->bodyVelocityFwdMps = (invalidPolicyOutput == 1u) ?
        (0.0f / 0.0f) : ((invalidPolicyOutput == 2u) ? 2.0f : 0.4f);
    decision->bodyVelocityRightMps = -0.2f;
    decision->yawRateRadS = 0.3f;
    decision->localPositionValid = 1u;
}

static flightSequenceFactsStruct factsAt(uint32_t nowMs)
{
    flightSequenceFactsStruct facts;
    memset(&facts, 0, sizeof(facts));
    facts.nowMs = nowMs;
    facts.initialized = 1u;
    facts.controlReady = 1u;
    facts.systemMode = UART_LINK_SYS_MODE_CAR_STILL;
    facts.systemPhase = CORE_UX_PHASE_HOME;
    facts.paramsValid = 1u;
    facts.core1Online = 1u;
    facts.safety.valid = 1u;
    facts.safety.state = SAFETY_STATE_DISARMED;
    facts.altitude.healthy = 1u;
    facts.altitude.distanceMm = 50u;
    return facts;
}

int main(void)
{
    flightSequenceFactsStruct facts;
    flightSequenceOutputStruct output;
    memset(&params, 0, sizeof(params));
    memset(&altitudeState, 0, sizeof(altitudeState));
    params.altTargetMm = 1000.0f;
    params.posVelCmdLimit = 1.0f;
    params.yawRateCmdLimit = 1.0f;
    altitudeState.healthy = 1u;
    altitudeState.distanceMm = 50u;
    flightSequenceInit(0u);

    facts = factsAt(1u);
    facts.beaconStateValid = 1u;
    facts.beaconSearchTimedOut = 1u;
    facts.beaconStateSeq = 7u;
    flightSequenceStep(&facts, &output);
    assert(output.requestLaunch == 1u);
    assert((output.triggerSources & FLIGHT_SEQUENCE_TRIGGER_POLICY_CUSTOM0) != 0u);
    assert((output.triggerSources & FLIGHT_SEQUENCE_TRIGGER_K5_LAUNCH) == 0u);
    assert(output.primaryReason == FLIGHT_SEQUENCE_REASON_POLICY_CUSTOM0);

    /* 持续高电平及reset后的同一陈旧seq均不得重放。 */
    facts.nowMs = 2u;
    facts.safety.disarmAcceptedSeq = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.requestLaunch == 0u);
    facts.nowMs = 3u;
    facts.beaconSearchTimedOut = 0u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 4u;
    facts.beaconSearchTimedOut = 1u;
    facts.beaconStateSeq = 8u;
    flightSequenceStep(&facts, &output);
    assert(output.requestLaunch == 1u);

    facts.nowMs = 5u;
    policyScenario = 3u;
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_WAIT);
    assert(output.landingActive == 0u); /* 同token不得因动作解释变为LAND而重放。 */
    policyScenario = 0u;
    facts.beaconSearchTimedOut = 0u;
    facts.nowMs = 5005u;
    flightSequenceStep(&facts, &output); /* WAIT输出拍，内部转RAMP */
    facts.nowMs = 5006u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_RAMP);
    assert(output.policyPositionActive == 1u);
    assert(output.bodyVelocityFwdMps == 0.4f);
    assert(output.bodyVelocityRightMps == -0.2f);
    assert(output.yawRateRadS == 0.3f);

    invalidPolicyOutput = 1u;
    facts.nowMs = 5007u;
    flightSequenceStep(&facts, &output);
    assert((output.rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE) != 0u);
    assert((output.rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION) != 0u);
    assert((output.safetyClampMask & FLIGHT_SEQUENCE_CLAMP_POLICY_INVALID) != 0u);
    invalidPolicyOutput = 2u;
    facts.nowMs = 5008u;
    flightSequenceStep(&facts, &output);
    assert((output.rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE) != 0u);
    assert((output.rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION) != 0u);

    /* Policy不得用transition ready=0压掉已经确认的触地。 */
    policyScenario = 1u;
    invalidPolicyOutput = 0u;
    flightSequenceInit(0u);
    facts = factsAt(1u);
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.core1Online = 0u;
    flightSequenceStep(&facts, &output); /* 提交缓降 */
    facts.nowMs = 2u;
    flightSequenceStep(&facts, &output); /* touchdown必须推进内部LANDED */
    facts.nowMs = 3u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_LANDED);
    assert(output.requestDisarm == 1u);

    /* 缓降可注入水平/偏航；ToF RAMP同拍夺回并归零。 */
    policyScenario = 4u;
    flightSequenceInit(0u);
    facts = factsAt(1u);
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.core1Online = 0u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 2u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING);
    assert(output.bodyVelocityFwdMps == 0.3f);
    assert(output.bodyVelocityRightMps == 0.2f);
    assert(output.yawRateRadS == 0.1f);
    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_RAMP;
    facts.nowMs = 3u;
    flightSequenceStep(&facts, &output);
    assert(output.bodyVelocityFwdMps == 0.0f);
    assert(output.bodyVelocityRightMps == 0.0f);
    assert(output.yawRateRadS == 0.0f);
    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;

    /* CONTROL互斥组合和无合法下一阶段的TRANSITION必须拒绝并记录。 */
    policyScenario = 2u;
    flightSequenceInit(0u);
    facts = factsAt(1u);
    flightSequenceStep(&facts, &output);
    assert((output.rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL) != 0u);
    assert((output.rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) != 0u);
    assert((output.safetyClampMask & FLIGHT_SEQUENCE_CLAMP_POLICY_INVALID) != 0u);
    puts("flight_sequence_custom_policy_test: PASS");
    return 0;
}
