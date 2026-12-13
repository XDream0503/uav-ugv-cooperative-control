#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "flightSequenceCoordinator.h"
#include "flightParams.h"
#include "uartLinkProto.h"
#include "coreDataTransfer.h"

static flightParamsStruct params;
static altitudeHoldSnapshotStruct altitudeState;
static float targetMm;
static uint8_t controlEnabled;
static float diffX;
static float diffY;

void flightParamsGetActive(flightParamsStruct *out) { *out = params; }
void motionFeedforwardDiffInit(void) {}
void motionFeedforwardDiffApplyParams(void) {}
void motionFeedforwardDiffReset(void) { diffX = 0.0f; diffY = 0.0f; }
void motionFeedforwardDiffUpdate(float x, float y, uint32_t seq, uint32_t now)
{ diffX = x; diffY = y; (void)seq; (void)now; }
float motionFeedforwardDiffGetDvX(void) { return diffX; }
float motionFeedforwardDiffGetDvY(void) { return diffY; }
void pidFlightControllerSetIdleThrottleMode(uint8_t active) { (void)active; }
void altitudeHoldSetControlEnabled(uint8_t enabled) { controlEnabled = enabled; }
void altitudeHoldSetTargetMm(float value) { targetMm = value; }
void altitudeHoldUpdate(uint32_t nowMs) { (void)nowMs; altitudeState.controlEnabled = controlEnabled; }
void altitudeHoldGetSnapshot(altitudeHoldSnapshotStruct *out) { *out = altitudeState; }

static flightSequenceFactsStruct baseFacts(uint32_t nowMs)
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
    facts.core1FactValid = 1u;
    facts.core2FactValid = 1u;
    facts.requiredVisionFactValid = 1u;
    facts.safety.valid = 1u;
    facts.safety.state = SAFETY_STATE_DISARMED;
    facts.altitude.healthy = 1u;
    facts.altitude.distanceMm = 80u;
    return facts;
}

static void testMode1TakeoffTrace(void)
{
    flightSequenceFactsStruct facts;
    flightSequenceOutputStruct output;
    flightSequenceInit(0u);
    facts = baseFacts(1u);
    facts.k5LaunchEdge = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.requestLaunch == 1u);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_IDLE);

    facts.nowMs = 2u;
    facts.k5LaunchEdge = 0u;
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_WAIT);
    assert(output.idleThrottleMode == 1u);
    assert(output.altReached == 0u);

    facts.nowMs = 5001u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_WAIT);
    facts.nowMs = 5002u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_RAMP);
    assert(output.altitudeTargetMm >= 80.0f);

    facts.nowMs = 7001u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_RAMP);
    facts.nowMs = 7002u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_CRUISE);
    assert(output.altReached == 1u);

    facts.nowMs = 7003u;
    facts.k5LaunchEdge = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.requestLaunch == 0u); /* 飞行中重复K5不得留下潜伏takeoff */
    facts.nowMs = 7004u;
    facts.k5LaunchEdge = 0u;
    facts.k5StandbyEdge = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.requestDisarm == 1u);
    assert(output.altReached == 0u);
    assert(output.bodyVelocityFwdMps == 0.0f);
    assert(output.yawRateRadS == 0.0f);
}

static void testLandingAndTofPriority(void)
{
    flightSequenceFactsStruct facts = baseFacts(0u);
    flightSequenceOutputStruct output;
    flightSequenceInit(0u);
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.systemMode = UART_LINK_SYS_MODE_LORA_FWD;
    flightSequenceStep(&facts, &output);

    facts.nowMs = 1u;
    facts.core1Online = 0u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 1u);
    assert(output.altReached == 0u);
    assert(output.rgbIntent == UART_LINK_RGB_NORMAL);

    facts.nowMs = 2u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING);
    assert(output.rgbIntent == UART_LINK_RGB_DISCONNECT_WARN);

    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_RAMP;
    altitudeState.requestDisarm = 1u;
    facts.nowMs = 3u;
    flightSequenceStep(&facts, &output);
    assert(output.requestDisarm == 1u);
    assert(output.altReached == 0u);
    assert(output.bodyVelocityFwdMps == 0.0f);
    assert(output.yawRateRadS == 0.0f);
}

static void testLandingRequiresMeasuredTouchdown(void)
{
    flightSequenceFactsStruct facts = baseFacts(0u);
    flightSequenceOutputStruct output;
    flightSequenceInit(0u);
    facts.altitude.distanceMm = 300u;
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.systemMode = UART_LINK_SYS_MODE_LORA_FWD;
    flightSequenceStep(&facts, &output);

    facts.nowMs = 1u;
    facts.core1Online = 0u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 2u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING);

    /* 高度不健康时，即使读数低于触地阈也不得按高度停桨。 */
    facts.nowMs = 3u;
    facts.altitude.healthy = 0u;
    facts.altitude.distanceMm = 80u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING);
    assert(output.requestDisarm == 0u);

    /* 恢复后先按实测高度重锚，再让目标降到地板；实测仍高时必须继续缓降。 */
    facts.nowMs = 4u;
    facts.altitude.healthy = 1u;
    facts.altitude.distanceMm = 300u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 2004u;
    flightSequenceStep(&facts, &output);
    assert(targetMm == 0.0f);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING);
    assert(output.requestDisarm == 0u);

    facts.nowMs = 2005u;
    facts.altitude.distanceMm = 101u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING);
    assert(output.requestDisarm == 0u);

    facts.nowMs = 2006u;
    facts.altitude.distanceMm = 100u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING);
    assert(output.requestDisarm == 0u);

    facts.nowMs = 2007u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_LANDED);
    assert(output.requestDisarm == 1u);
}

static void testMode3RearmAndMode2Landing(void)
{
    flightSequenceFactsStruct facts = baseFacts(1u);
    flightSequenceOutputStruct output;
    flightSequenceInit(0u);
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.systemMode = UART_LINK_SYS_MODE_LORA_FWD;
    facts.mode3RequestValid = 1u;
    facts.mode3RequestSeq = 10u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 401u;
    flightSequenceStep(&facts, &output); /* 新鲜低电平满400ms，完成rearm。 */
    facts.nowMs = 402u;
    facts.mode3RequestLevel = 1u;
    facts.mode3RequestSeq = 11u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_WAIT);
    facts.nowMs = 403u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 0u); /* 持续高电平不重放。 */
    facts.nowMs = 404u;
    facts.mode3RequestLevel = 0u;
    facts.mode3RequestSeq = 12u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 804u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 805u;
    facts.mode3RequestLevel = 1u;
    facts.mode3RequestSeq = 13u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 1u);
    assert((output.triggerSources & FLIGHT_SEQUENCE_TRIGGER_LORA_MODE3) != 0u);

    flightSequenceInit(0u);
    facts = baseFacts(1u);
    facts.systemMode = UART_LINK_SYS_MODE_RS485_AUTO;
    facts.k5LaunchEdge = 1u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 2u;
    facts.k5LaunchEdge = 0u;
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.mode2RequestLevel = 1u;
    facts.mode2RequestValid = 0u;
    facts.mode2RequestSeq = 20u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 502u;
    facts.mode2RequestSeq = 21u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 0u); /* 无真实低基线时，高电平不能被伪低rearm。 */
    facts.nowMs = 503u;
    facts.mode2RequestValid = 1u;
    facts.mode2RequestLevel = 0u;
    facts.mode2RequestSeq = 22u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 504u;
    facts.mode2RequestLevel = 1u;
    facts.mode2RequestSeq = 23u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 0u); /* 真实低仅一拍，未满足400ms。 */
    facts.nowMs = 505u;
    facts.mode2RequestLevel = 0u;
    facts.mode2RequestSeq = 24u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 905u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 906u;
    facts.mode2RequestLevel = 1u;
    facts.mode2RequestSeq = 25u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 1u);
    assert((output.triggerSources & FLIGHT_SEQUENCE_TRIGGER_LORA_MODE2) != 0u);
}

static void testRequiredVisionImmediateLandingAndHardClamp(void)
{
    flightSequenceFactsStruct facts = baseFacts(1u);
    flightSequenceOutputStruct output;
    flightSequenceInit(0u);
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.requiredVisionFault = 1u;
    facts.visionFaultSource = 4u;
    facts.visionFaultClass = 2u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 1u);
    assert((output.triggerSources & FLIGHT_SEQUENCE_TRIGGER_REQUIRED_VISION_FAULT) != 0u);

    flightSequenceInit(0xFFFFFFFAu);
    facts = baseFacts(2u);
    flightSequenceStep(&facts, &output);
    assert(output.stageElapsedMs == 8u); /* uint32 wrap-safe dt。 */

    facts.nowMs = 3u;
    facts.safety.state = SAFETY_STATE_PROTECTED;
    facts.motionValid = 1u;
    facts.motionFenceOpen = 1u;
    facts.motionVx = 0.5f;
    flightSequenceStep(&facts, &output);
    assert(output.altitudeControlEnable == 0u);
    assert(output.bodyVelocityFwdMps == 0.0f);
    assert(output.yawRateRadS == 0.0f);
}

static void testCore2AttitudeFaultBlocksLaunchAndLands(void)
{
    flightSequenceFactsStruct facts = baseFacts(1u);
    flightSequenceOutputStruct output;

    flightSequenceInit(0u);
    facts.k5LaunchEdge = 1u;
    facts.core2AttitudeFault = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.requestLaunch == 0u);
    assert((output.safetyClampMask & FLIGHT_SEQUENCE_CLAMP_REQUIRED_LINK) != 0u);

    flightSequenceInit(0u);
    facts = baseFacts(1u);
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    facts.motionValid = 1u;
    facts.motionFenceOpen = 1u;
    facts.motionVx = 0.5f;
    facts.motionVy = -0.25f;
    flightSequenceStep(&facts, &output);
    assert(output.pitchFeedforwardRad != 0.0f);

    facts.nowMs = 2u;
    facts.core2AttitudeFault = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 1u);
    assert(output.primaryReason == CORE0_FAULT_REASON_LAND_C2_ATTITUDE);
    assert((output.triggerSources &
        FLIGHT_SEQUENCE_TRIGGER_CORE2_ATTITUDE_FAULT) != 0u);
    assert(output.pitchFeedforwardRad == 0.0f);
    assert(output.rollFeedforwardRad == 0.0f);

    facts.nowMs = 3u;
    facts.core2AttitudeFault = 0u;
    facts.requiredVisionFault = 1u;
    flightSequenceStep(&facts, &output);
    assert(output.landingActive == 1u);
    assert(output.primaryReason == CORE0_FAULT_REASON_LAND_C2_ATTITUDE);
}

static void testTofHoldPreservesCruise(void)
{
    flightSequenceFactsStruct facts;
    flightSequenceOutputStruct output;
    flightSequenceInit(0u);
    facts = baseFacts(1u);
    facts.k5LaunchEdge = 1u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 2u;
    facts.k5LaunchEdge = 0u;
    facts.safety.state = SAFETY_STATE_CLOSED_LOOP;
    facts.safety.launchAcceptedSeq = 1u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 5002u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 7002u;
    flightSequenceStep(&facts, &output);
    facts.nowMs = 7003u;
    flightSequenceStep(&facts, &output);
    assert(output.stage == FLIGHT_SEQUENCE_STAGE_CRUISE);

    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_HOLD;
    facts.nowMs = 7004u;
    flightSequenceStep(&facts, &output);
    assert(output.altReached == 1u);
    assert(output.altitudeControlEnable == 1u);
    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_RAMP;
    facts.nowMs = 7005u;
    flightSequenceStep(&facts, &output);
    assert(output.altReached == 0u);
    assert(output.bodyVelocityFwdMps == 0.0f);
}

int main(void)
{
    memset(&params, 0, sizeof(params));
    memset(&altitudeState, 0, sizeof(altitudeState));
    params.altTargetMm = 1000.0f;
    params.posVelCmdLimit = 1.0f;
    params.yawRateCmdLimit = 2.0f;
    params.visionPosErrEnable = 1u;
    params.motionFfVxToPitch = 1.0f;
    params.motionFfVyToRoll = 1.0f;
    altitudeState.healthy = 1u;
    altitudeState.distanceMm = 80u;
    testMode1TakeoffTrace();
    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;
    altitudeState.requestDisarm = 0u;
    testLandingAndTofPriority();
    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;
    altitudeState.requestDisarm = 0u;
    testLandingRequiresMeasuredTouchdown();
    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;
    altitudeState.requestDisarm = 0u;
    testMode3RearmAndMode2Landing();
    testRequiredVisionImmediateLandingAndHardClamp();
    testCore2AttitudeFaultBlocksLaunchAndLands();
    altitudeState.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;
    altitudeState.requestDisarm = 0u;
    testTofHoldPreservesCruise();
    puts("flight_sequence_coordinator_test: PASS");
    return 0;
}
