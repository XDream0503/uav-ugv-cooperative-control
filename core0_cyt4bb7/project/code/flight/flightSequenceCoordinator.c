#include "flightSequenceCoordinator.h"

#include <string.h>

#include "flightSequencePolicyInternal.h"
#include "flightParams.h"
#include "motionFeedforwardDiff.h"
#include "pidFlightController.h"
#include "configFlightSequence.h"
#include "configFlightControlDefaults.h"
#include "coreDataTransfer.h"
#include "uartLinkProto.h"

#define FLIGHT_SEQUENCE_ELAPSED_CAP_MS (60000u)
#define FLIGHT_SEQUENCE_LORA_REARM_MS (400u)
#define FLIGHT_SEQUENCE_MAX_ALTITUDE_MM (4000.0f)
#define FLIGHT_SEQUENCE_MAX_VISION_ERROR_PX (1000.0f)
#define FLIGHT_SEQUENCE_MAX_VISION_YAW_RAD (3.1415927f)
#define FLIGHT_SEQUENCE_POLICY_ACTION_ALL (FLIGHT_SEQUENCE_POLICY_ACTION_ARM | \
    FLIGHT_SEQUENCE_POLICY_ACTION_TAKEOFF | FLIGHT_SEQUENCE_POLICY_ACTION_LAND)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALL (FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE | \
    FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION | FLIGHT_SEQUENCE_POLICY_OVERRIDE_RGB | \
    FLIGHT_SEQUENCE_POLICY_OVERRIDE_BUZZER | FLIGHT_SEQUENCE_POLICY_OVERRIDE_REACHED | \
    FLIGHT_SEQUENCE_POLICY_OVERRIDE_DISARM | FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL | \
    FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION)
#define FLIGHT_SEQUENCE_TRIGGER_BUILTIN_ALL (FLIGHT_SEQUENCE_TRIGGER_K5_LAUNCH | \
    FLIGHT_SEQUENCE_TRIGGER_K5_STANDBY | FLIGHT_SEQUENCE_TRIGGER_LORA_MODE3 | \
    FLIGHT_SEQUENCE_TRIGGER_LORA_MODE2 | FLIGHT_SEQUENCE_TRIGGER_CORE1_LOST | \
    FLIGHT_SEQUENCE_TRIGGER_CORE2_LOST | FLIGHT_SEQUENCE_TRIGGER_REQUIRED_VISION_FAULT | \
    FLIGHT_SEQUENCE_TRIGGER_TOF_FAILSAFE | FLIGHT_SEQUENCE_TRIGGER_CORE2_ATTITUDE_FAULT)
#define FLIGHT_SEQUENCE_TRIGGER_POLICY_ALL (FLIGHT_SEQUENCE_TRIGGER_BUILTIN_ALL | \
    FLIGHT_SEQUENCE_TRIGGER_POLICY_MASK)

typedef struct
{
    uint32_t lastNowMs;
    uint32_t cycleSeq;
    uint32_t episodeSeq;
    uint32_t transitionSeq;
    uint32_t lastLaunchAcceptedSeq;
    uint32_t lastDisarmAcceptedSeq;
    uint32_t lastProtectAcceptedSeq;
    uint32_t stageElapsedMs;
    uint32_t mode3LowStartMs;
    uint32_t mode2LowStartMs;
    uint32_t latchedTriggerSources;
    uint32_t policyActionLevelMask;
    uint32_t lastPolicyTriggerEventSeq;
    uint32_t lastPolicyTriggerSources;
    float stageEntryAltitudeMm;
    float cruiseAltitudeMm;
    flightSequenceStageEnum stage;
    uint8_t primaryReason;
    uint8_t pendingAutoTakeoff;
    uint8_t mode3Armed;
    uint8_t mode2Armed;
    uint8_t mode3LowTiming;
    uint8_t mode2LowTiming;
    uint8_t lastVisionHadTarget;
    uint8_t lastSystemMode;
    uint8_t policyTriggerPrimed;
} flightSequenceContextStruct;

static flightSequenceContextStruct sequenceContext;
static flightParamsStruct sequenceParams;

static uint8_t finiteFloat(float value)
{
    return (uint8_t) ((value == value) &&
        (value <= 3.4028234e38f) && (value >= -3.4028234e38f));
}

static void enterStage(flightSequenceStageEnum stage, float entryAltitudeMm)
{
    sequenceContext.stage = stage;
    sequenceContext.stageElapsedMs = 0u;
    sequenceContext.stageEntryAltitudeMm = entryAltitudeMm;
    sequenceContext.transitionSeq++;
}

static uint8_t consumeLevelRequest(uint8_t valid, uint8_t level,
    uint8_t rearmAllowed, uint8_t *armed, uint8_t *lowTiming,
    uint32_t *lowStartMs, uint32_t nowMs)
{
    if (valid == 0u)
    {
        *lowTiming = 0u;
        return 0u;
    }
    if (level == 0u)
    {
        if (rearmAllowed == 0u)
        {
            *lowTiming = 0u;
            return 0u;
        }
        if (*lowTiming == 0u)
        {
            *lowTiming = 1u;
            *lowStartMs = nowMs;
        }
        else if ((uint32_t) (nowMs - *lowStartMs) >= FLIGHT_SEQUENCE_LORA_REARM_MS)
        {
            *armed = 1u;
        }
        return 0u;
    }
    *lowTiming = 0u;
    if (*armed == 0u) return 0u;
    *armed = 0u;
    return 1u;
}

static uint8_t requiredLinkLost(const flightSequenceFactsStruct *facts)
{
    return (uint8_t) ((facts->core1Online == 0u) ||
        (facts->core2LinkLost != 0u) ||
        (facts->core2AttitudeFault != 0u) ||
        (facts->requiredVisionFault != 0u));
}

static uint8_t confirmedLandingLinkLost(const flightSequenceFactsStruct *facts,
    uint8_t closedLoop, uint8_t *reason, uint32_t *trigger)
{
    if (facts->core1Online == 0u)
    {
        *reason = CORE0_FAULT_REASON_LAND_C1_LINK;
        *trigger = FLIGHT_SEQUENCE_TRIGGER_CORE1_LOST;
        return 1u;
    }
    if (facts->core2LinkLost != 0u)
    {
        *reason = CORE0_FAULT_REASON_LAND_C2_LINK;
        *trigger = FLIGHT_SEQUENCE_TRIGGER_CORE2_LOST;
        return 1u;
    }
    if (facts->core2AttitudeFault != 0u)
    {
        *reason = CORE0_FAULT_REASON_LAND_C2_ATTITUDE;
        *trigger = FLIGHT_SEQUENCE_TRIGGER_CORE2_ATTITUDE_FAULT;
        return 1u;
    }
    if ((closedLoop == 0u) || (facts->requiredVisionFault == 0u))
    {
        return 0u;
    }
    *reason = CORE0_FAULT_REASON_REQUIRED_VISION;
    *trigger = FLIGHT_SEQUENCE_TRIGGER_REQUIRED_VISION_FAULT;
    return 1u;
}

void flightSequenceReset(flightSequenceResetReasonEnum reason)
{
    sequenceContext.pendingAutoTakeoff = 0u;
    sequenceContext.mode3Armed = 0u;
    sequenceContext.mode2Armed = 0u;
    sequenceContext.mode3LowTiming = 0u;
    sequenceContext.mode2LowTiming = 0u;
    sequenceContext.lastVisionHadTarget = 0u;
    sequenceContext.primaryReason = CORE0_FAULT_REASON_NONE;
    sequenceContext.latchedTriggerSources = 0u;
    sequenceContext.policyActionLevelMask = 0u;
    enterStage(FLIGHT_SEQUENCE_STAGE_IDLE, 0.0f);
    motionFeedforwardDiffReset();
    flightSequencePolicyReset(reason);
}

void flightSequenceInit(uint32_t nowMs)
{
    memset(&sequenceContext, 0, sizeof(sequenceContext));
    sequenceContext.lastNowMs = nowMs;
    sequenceContext.stage = FLIGHT_SEQUENCE_STAGE_IDLE;
    sequenceContext.lastSystemMode = 0xFFu;
    motionFeedforwardDiffInit();
    flightSequenceApplyParams();
    flightSequencePolicyReset(FLIGHT_SEQUENCE_RESET_INIT);
}

void flightSequenceApplyParams(void)
{
    flightParamsGetActive(&sequenceParams);
    sequenceContext.cruiseAltitudeMm = sequenceParams.altTargetMm;
    motionFeedforwardDiffApplyParams();
}

static void renderBaseStage(const flightSequenceFactsStruct *facts,
    flightSequenceOutputStruct *output, flightSequenceStageEnum renderStage)
{
    output->stage = renderStage;
    output->stageElapsedMs = sequenceContext.stageElapsedMs;
    output->altitudeTargetMm = (float) facts->altitude.distanceMm;
    output->rgbIntent = UART_LINK_RGB_NORMAL;
    output->buzzerPattern = UART_LINK_BUZZER_SILENT;
    output->altReached = 0u;
    output->altitudeControlEnable = 0u;
    output->allowExternalMotion = 1u; /* 保留现有非巡航角度前馈兼容语义。 */

    switch (renderStage)
    {
        case FLIGHT_SEQUENCE_STAGE_WAIT:
            output->altitudeTargetMm = sequenceContext.stageEntryAltitudeMm;
            output->idleThrottleMode = 1u;
            output->rgbIntent = UART_LINK_RGB_TKO_WAIT;
            output->buzzerPattern = UART_LINK_BUZZER_1HZ;
            break;
        case FLIGHT_SEQUENCE_STAGE_RAMP:
            output->altitudeControlEnable = 1u;
            break;
        case FLIGHT_SEQUENCE_STAGE_CRUISE:
            output->altitudeControlEnable = 1u;
            output->allowVisionPosition = 1u;
            output->altitudeTargetMm = sequenceContext.cruiseAltitudeMm;
            output->altReached = 1u;
            if (sequenceContext.stageElapsedMs < TAKEOFF_APEX_BEEP_MS)
                output->buzzerPattern = UART_LINK_BUZZER_LONG;
            else if (sequenceContext.stageElapsedMs <
                (uint32_t) (TAKEOFF_APEX_BEEP_MS + TAKEOFF_CRUISE_BEEP_MS))
                output->buzzerPattern = UART_LINK_BUZZER_3S;
            break;
        case FLIGHT_SEQUENCE_STAGE_DESCENDING:
            output->altitudeControlEnable = 1u;
            output->landingActive = 1u;
            break;
        case FLIGHT_SEQUENCE_STAGE_LANDED:
            output->altitudeControlEnable = 1u;
            output->landingActive = 1u;
            output->altitudeTargetMm = LAND_FLOOR_MM;
            output->rgbIntent = UART_LINK_RGB_DISCONNECT_WARN;
            output->buzzerPattern = UART_LINK_BUZZER_WARN;
            break;
        case FLIGHT_SEQUENCE_STAGE_IDLE:
        default:
            if ((facts->systemMode == (uint8_t) UART_LINK_SYS_MODE_LORA_FWD) &&
                (facts->safety.state == SAFETY_STATE_CLOSED_LOOP))
            {
                output->idleThrottleMode = 1u;
                output->buzzerPattern = UART_LINK_BUZZER_ARMED_IDLE;
            }
            break;
    }
}

static void mergePolicy(const flightSequencePolicyDecisionStruct *decision,
    flightSequenceStageEnum renderStage,
    flightSequenceOutputStruct *output)
{
    output->rejectedOverrideMask |= decision->overrideMask &
        ~FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALL;
    if ((decision->overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE) != 0u)
    {
        if (finiteFloat(decision->altitudeTargetMm) &&
            decision->altitudeTargetMm >= 0.0f &&
            decision->altitudeTargetMm <= FLIGHT_SEQUENCE_MAX_ALTITUDE_MM)
            output->altitudeTargetMm = decision->altitudeTargetMm;
        else output->rejectedOverrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE;
    }
    if ((decision->overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_RGB) != 0u)
    {
        if (decision->rgbIntent <= UART_LINK_RGB_DISCONNECT_WARN)
            output->rgbIntent = decision->rgbIntent;
        else output->rejectedOverrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_RGB;
    }
    if ((decision->overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_BUZZER) != 0u)
    {
        if (decision->buzzerPattern <= UART_LINK_BUZZER_THREE_BEEPS)
            output->buzzerPattern = decision->buzzerPattern;
        else output->rejectedOverrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_BUZZER;
    }
    if ((decision->overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_REACHED) != 0u)
    {
        if (decision->altReached <= 1u)
            output->altReached = decision->altReached;
        else output->rejectedOverrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_REACHED;
    }

    if ((decision->overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION) != 0u)
    {
        if (finiteFloat(decision->bodyVelocityFwdMps) &&
            finiteFloat(decision->bodyVelocityRightMps) &&
            finiteFloat(decision->yawRateRadS) &&
            decision->bodyVelocityFwdMps >= -sequenceParams.posVelCmdLimit &&
            decision->bodyVelocityFwdMps <= sequenceParams.posVelCmdLimit &&
            decision->bodyVelocityRightMps >= -sequenceParams.posVelCmdLimit &&
            decision->bodyVelocityRightMps <= sequenceParams.posVelCmdLimit &&
            decision->yawRateRadS >= -sequenceParams.yawRateCmdLimit &&
            decision->yawRateRadS <= sequenceParams.yawRateCmdLimit &&
            decision->allowVisionPosition <= 1u &&
            decision->allowExternalMotion <= 1u &&
            decision->localPositionValid <= 1u)
        {
            output->policyPositionActive = decision->localPositionValid ? 1u : 0u;
            if (output->policyPositionActive != 0u)
            {
                output->bodyVelocityFwdMps = decision->bodyVelocityFwdMps;
                output->bodyVelocityRightMps = decision->bodyVelocityRightMps;
                output->yawRateRadS = decision->yawRateRadS;
            }
            else
            {
                output->bodyVelocityFwdMps = 0.0f;
                output->bodyVelocityRightMps = 0.0f;
                output->yawRateRadS = 0.0f;
            }
            output->allowVisionPosition = decision->allowVisionPosition ? 1u : 0u;
            output->allowExternalMotion = decision->allowExternalMotion ? 1u : 0u;
        }
        else output->rejectedOverrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION;
    }
    if (decision->requestDisarm != 0u) output->requestDisarm = 1u;
    if ((decision->overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL) != 0u)
    {
        if (decision->altitudeControlEnable <= 1u &&
            decision->idleThrottleMode <= 1u &&
            !(decision->altitudeControlEnable && decision->idleThrottleMode))
        {
            output->altitudeControlEnable = decision->altitudeControlEnable;
            output->idleThrottleMode = decision->idleThrottleMode;
        }
        else output->rejectedOverrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL;
    }
    if ((decision->overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) != 0u)
    {
        if (decision->stageTransitionReady > 1u ||
            (renderStage != FLIGHT_SEQUENCE_STAGE_WAIT &&
             renderStage != FLIGHT_SEQUENCE_STAGE_RAMP &&
             renderStage != FLIGHT_SEQUENCE_STAGE_DESCENDING))
        {
            output->rejectedOverrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION;
        }
    }
}

void flightSequenceStep(const flightSequenceFactsStruct *facts,
    flightSequenceOutputStruct *output)
{
    flightSequencePolicyContextStruct policyContext;
    flightSequencePolicyDecisionStruct decision;
    flightSequenceFactsStruct policyFacts;
    flightSequenceStageEnum renderStage;
    uint32_t dtMs;
    uint32_t landingTrigger = 0u;
    uint32_t policyActionMask;
    uint32_t policyTriggerSources = 0u;
    uint8_t policyPrimaryReason = CORE0_FAULT_REASON_NONE;
    uint8_t landingReason = CORE0_FAULT_REASON_NONE;
    uint8_t closedLoop;
    uint8_t mode3Event;
    uint8_t mode2Event;
    uint8_t landingTriggeredThisStep = 0u;
    uint8_t directDisarmActive = 0u;

    if (output == 0) return;
    memset(output, 0, sizeof(*output));
    if (facts == 0) return;

    dtMs = facts->nowMs - sequenceContext.lastNowMs;
    sequenceContext.lastNowMs = facts->nowMs;
    sequenceContext.cycleSeq++;
    policyFacts = *facts;
    policyFacts.dtMs = dtMs;
    policyFacts.coordinatorCycleSeq = sequenceContext.cycleSeq;
    policyFacts.coordinatorTransitionSeq = sequenceContext.transitionSeq;
    policyFacts.coordinatorEpisodeSeq = sequenceContext.episodeSeq;
    closedLoop = (facts->safety.state == SAFETY_STATE_CLOSED_LOOP) ? 1u : 0u;

    if (facts->systemMode != sequenceContext.lastSystemMode)
    {
        sequenceContext.lastSystemMode = facts->systemMode;
        sequenceContext.mode3Armed = 0u;
        sequenceContext.mode2Armed = 0u;
        sequenceContext.mode3LowTiming = 0u;
        sequenceContext.mode2LowTiming = 0u;
        if (sequenceContext.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING)
            sequenceContext.stageEntryAltitudeMm = (float) facts->altitude.distanceMm;
        flightSequencePolicyReset(FLIGHT_SEQUENCE_RESET_MODE);
    }
    if (facts->rejoinEdge != 0u)
    {
        sequenceContext.mode3Armed = 0u;
        sequenceContext.mode2Armed = 0u;
        if (sequenceContext.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING)
            sequenceContext.stageEntryAltitudeMm = (float) facts->altitude.distanceMm;
        flightSequencePolicyReset(FLIGHT_SEQUENCE_RESET_REJOIN);
    }

    if (facts->safety.disarmAcceptedSeq != sequenceContext.lastDisarmAcceptedSeq)
    {
        sequenceContext.lastDisarmAcceptedSeq = facts->safety.disarmAcceptedSeq;
        flightSequenceReset(FLIGHT_SEQUENCE_RESET_DISARM);
    }
    if (facts->safety.protectAcceptedSeq != sequenceContext.lastProtectAcceptedSeq)
    {
        sequenceContext.lastProtectAcceptedSeq = facts->safety.protectAcceptedSeq;
        flightSequenceReset(FLIGHT_SEQUENCE_RESET_PROTECT);
    }
    if (facts->safety.launchAcceptedSeq != sequenceContext.lastLaunchAcceptedSeq)
    {
        sequenceContext.lastLaunchAcceptedSeq = facts->safety.launchAcceptedSeq;
        sequenceContext.episodeSeq++;
        flightSequencePolicyReset(FLIGHT_SEQUENCE_RESET_INIT);
        if (sequenceContext.pendingAutoTakeoff != 0u)
        {
            sequenceContext.pendingAutoTakeoff = 0u;
            enterStage(FLIGHT_SEQUENCE_STAGE_WAIT,
                (float) facts->altitude.distanceMm);
        }
    }

    mode3Event = consumeLevelRequest(facts->mode3RequestValid,
        facts->mode3RequestLevel, (uint8_t) (facts->core2LinkLost == 0u),
        &sequenceContext.mode3Armed, &sequenceContext.mode3LowTiming,
        &sequenceContext.mode3LowStartMs, facts->nowMs);
    mode2Event = consumeLevelRequest(facts->mode2RequestValid,
        facts->mode2RequestLevel, (uint8_t) (facts->core2LinkLost == 0u),
        &sequenceContext.mode2Armed, &sequenceContext.mode2LowTiming,
        &sequenceContext.mode2LowStartMs, facts->nowMs);
    policyFacts.mode3RequestArmed = sequenceContext.mode3Armed;
    policyFacts.mode2RequestArmed = sequenceContext.mode2Armed;
    policyFacts.coordinatorTransitionSeq = sequenceContext.transitionSeq;
    policyFacts.coordinatorEpisodeSeq = sequenceContext.episodeSeq;

    memset(&policyContext, 0, sizeof(policyContext));
    policyContext.stage = sequenceContext.stage;
    policyContext.stageElapsedMs = sequenceContext.stageElapsedMs;
    policyContext.dtMs = dtMs;
    policyContext.stageEntryAltitudeMm = sequenceContext.stageEntryAltitudeMm;
    policyContext.cruiseAltitudeMm = sequenceContext.cruiseAltitudeMm;
    policyContext.mode3RequestEvent = (uint8_t) (mode3Event &&
        facts->systemMode == (uint8_t) UART_LINK_SYS_MODE_LORA_FWD);
    policyContext.mode2RequestEvent = (uint8_t) (mode2Event &&
        facts->systemMode == (uint8_t) UART_LINK_SYS_MODE_RS485_AUTO);
    memset(&decision, 0, sizeof(decision));
    flightSequencePolicySelectTriggers(&policyFacts, &policyContext, &decision);
    policyActionMask = decision.actionMask & FLIGHT_SEQUENCE_POLICY_ACTION_ALL;
    if (policyActionMask != decision.actionMask)
    {
        output->safetyClampMask |= FLIGHT_SEQUENCE_CLAMP_POLICY_INVALID;
        policyActionMask = 0u;
    }
    if (policyActionMask != 0u)
    {
        uint8_t triggerMetadataValid = (uint8_t)
            (decision.triggerEventValid == 1u && decision.triggerSources != 0u &&
             (decision.triggerSources & ~FLIGHT_SEQUENCE_TRIGGER_POLICY_ALL) == 0u);
        uint8_t risingAction = (uint8_t)
            ((policyActionMask & ~sequenceContext.policyActionLevelMask) != 0u);
        uint8_t repeatedToken = (uint8_t)
            (sequenceContext.policyTriggerPrimed != 0u &&
             sequenceContext.lastPolicyTriggerEventSeq == decision.triggerEventSeq &&
             sequenceContext.lastPolicyTriggerSources == decision.triggerSources);
        if (triggerMetadataValid && risingAction && !repeatedToken)
        {
            policyTriggerSources = decision.triggerSources;
            policyPrimaryReason = decision.primaryReason;
            sequenceContext.policyTriggerPrimed = 1u;
            sequenceContext.lastPolicyTriggerEventSeq = decision.triggerEventSeq;
            sequenceContext.lastPolicyTriggerSources = decision.triggerSources;
        }
        else
        {
            if (!triggerMetadataValid)
                output->safetyClampMask |= FLIGHT_SEQUENCE_CLAMP_POLICY_INVALID;
            policyActionMask = 0u;
        }
    }
    sequenceContext.policyActionLevelMask = decision.actionMask &
        FLIGHT_SEQUENCE_POLICY_ACTION_ALL;

    if (facts->k5StandbyEdge != 0u)
    {
        output->requestDisarm = 1u;
        directDisarmActive = 1u;
        output->triggerSources |= FLIGHT_SEQUENCE_TRIGGER_K5_STANDBY;
        sequenceContext.pendingAutoTakeoff = 0u;
    }
    if (((policyActionMask & FLIGHT_SEQUENCE_POLICY_ACTION_ARM) != 0u) &&
        (directDisarmActive == 0u))
    {
        output->triggerSources |= policyTriggerSources;
        sequenceContext.latchedTriggerSources |= policyTriggerSources;
        if (policyPrimaryReason != CORE0_FAULT_REASON_NONE)
            sequenceContext.primaryReason = policyPrimaryReason;
        if (facts->faultLatched != 0u) output->acknowledgeFault = 1u;
        else if ((facts->safety.state == SAFETY_STATE_DISARMED ||
                  facts->safety.state == SAFETY_STATE_PROTECTED) &&
            (facts->initialized != 0u) && (facts->controlReady != 0u) &&
            (requiredLinkLost(facts) == 0u))
        {
            output->requestLaunch = 1u;
            if ((policyActionMask & FLIGHT_SEQUENCE_POLICY_ACTION_TAKEOFF) != 0u)
                sequenceContext.pendingAutoTakeoff = 1u;
        }
        else
        {
            sequenceContext.pendingAutoTakeoff = 0u;
            output->safetyClampMask |= (requiredLinkLost(facts) != 0u) ?
                FLIGHT_SEQUENCE_CLAMP_REQUIRED_LINK : FLIGHT_SEQUENCE_CLAMP_SAFETY_STATE;
        }
    }
    if (((policyActionMask & FLIGHT_SEQUENCE_POLICY_ACTION_TAKEOFF) != 0u) &&
        ((policyActionMask & FLIGHT_SEQUENCE_POLICY_ACTION_ARM) == 0u) && closedLoop &&
        (sequenceContext.stage == FLIGHT_SEQUENCE_STAGE_IDLE))
    {
        if ((facts->systemPhase == CORE_UX_PHASE_HOME) && (facts->standalone == 0u) &&
            (requiredLinkLost(facts) == 0u))
        {
            output->triggerSources |= policyTriggerSources;
            sequenceContext.latchedTriggerSources |= policyTriggerSources;
            if (policyPrimaryReason != CORE0_FAULT_REASON_NONE)
                sequenceContext.primaryReason = policyPrimaryReason;
            enterStage(FLIGHT_SEQUENCE_STAGE_WAIT, (float) facts->altitude.distanceMm);
        }
    }

    if (sequenceContext.stageElapsedMs < FLIGHT_SEQUENCE_ELAPSED_CAP_MS)
    {
        uint32_t room = FLIGHT_SEQUENCE_ELAPSED_CAP_MS - sequenceContext.stageElapsedMs;
        sequenceContext.stageElapsedMs += (dtMs < room) ? dtMs : room;
    }
    renderStage = sequenceContext.stage;
    renderBaseStage(facts, output, renderStage);

    policyContext.stage = renderStage;
    policyContext.stageElapsedMs = sequenceContext.stageElapsedMs;
    policyContext.dtMs = dtMs;
    policyContext.stageEntryAltitudeMm = sequenceContext.stageEntryAltitudeMm;
    memset(&decision, 0, sizeof(decision));
    policyFacts.coordinatorTransitionSeq = sequenceContext.transitionSeq;
    policyFacts.coordinatorEpisodeSeq = sequenceContext.episodeSeq;
    flightSequencePolicyApplyStage(&policyFacts, &policyContext, &decision);
    mergePolicy(&decision, renderStage, output);
    if (output->rejectedOverrideMask != 0u)
        output->safetyClampMask |= FLIGHT_SEQUENCE_CLAMP_POLICY_INVALID;

    if (renderStage == FLIGHT_SEQUENCE_STAGE_WAIT &&
        (((decision.overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) != 0u) ?
         (((output->rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) == 0u) &&
          decision.stageTransitionReady) :
         (sequenceContext.stageElapsedMs >= TAKEOFF_WAIT_MS)))
        enterStage(FLIGHT_SEQUENCE_STAGE_RAMP, sequenceContext.stageEntryAltitudeMm);
    else if (renderStage == FLIGHT_SEQUENCE_STAGE_RAMP &&
        (((decision.overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) != 0u) ?
         (((output->rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) == 0u) &&
          decision.stageTransitionReady) :
         (sequenceContext.stageElapsedMs >= TAKEOFF_RAMP_MS)))
        enterStage(FLIGHT_SEQUENCE_STAGE_CRUISE, sequenceContext.cruiseAltitudeMm);
    else if (renderStage == FLIGHT_SEQUENCE_STAGE_DESCENDING &&
        (decision.touchdown ||
         ((decision.overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) != 0u)))
    {
        uint8_t transitionOverrideValid = (uint8_t)
            ((decision.overrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) != 0u &&
             (output->rejectedOverrideMask & FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION) == 0u);
        uint8_t landReady = (uint8_t) (decision.touchdown ||
            (transitionOverrideValid && decision.stageTransitionReady));
        if (landReady) enterStage(FLIGHT_SEQUENCE_STAGE_LANDED, output->altitudeTargetMm);
    }
    else if (renderStage == FLIGHT_SEQUENCE_STAGE_LANDED)
        output->requestDisarm = 1u;

    if (closedLoop && confirmedLandingLinkLost(facts, closedLoop,
        &landingReason, &landingTrigger))
    {
        if ((sequenceContext.stage != FLIGHT_SEQUENCE_STAGE_DESCENDING) &&
            (sequenceContext.stage != FLIGHT_SEQUENCE_STAGE_LANDED))
        {
            sequenceContext.primaryReason = landingReason;
            sequenceContext.latchedTriggerSources |= landingTrigger;
            enterStage(FLIGHT_SEQUENCE_STAGE_DESCENDING,
                (float) facts->altitude.distanceMm);
            flightSequencePolicyReset(FLIGHT_SEQUENCE_RESET_ABORT);
            landingTriggeredThisStep = 1u;
        }
    }
    else if (closedLoop &&
        ((policyActionMask & FLIGHT_SEQUENCE_POLICY_ACTION_LAND) != 0u) &&
        (sequenceContext.stage != FLIGHT_SEQUENCE_STAGE_DESCENDING) &&
        (sequenceContext.stage != FLIGHT_SEQUENCE_STAGE_LANDED))
    {
        landingReason = (policyPrimaryReason != CORE0_FAULT_REASON_NONE) ?
            policyPrimaryReason : (policyContext.mode2RequestEvent ?
            CORE0_FAULT_REASON_LAND_LORA_MODE2 : CORE0_FAULT_REASON_LAND_LORA_MODE3);
        landingTrigger = policyTriggerSources;
        sequenceContext.primaryReason = landingReason;
        sequenceContext.latchedTriggerSources |= landingTrigger;
        enterStage(FLIGHT_SEQUENCE_STAGE_DESCENDING,
            (float) facts->altitude.distanceMm);
        flightSequencePolicyReset(FLIGHT_SEQUENCE_RESET_ABORT);
        landingTriggeredThisStep = 1u;
    }
    if ((sequenceContext.stage == FLIGHT_SEQUENCE_STAGE_DESCENDING) ||
        (sequenceContext.stage == FLIGHT_SEQUENCE_STAGE_LANDED))
    {
        output->landingActive = 1u;
        output->altReached = 0u;
        output->safetyClampMask |= FLIGHT_SEQUENCE_CLAMP_LANDING;
        output->triggerSources |= landingTrigger;
        output->primaryReason = sequenceContext.primaryReason;
        if (landingTriggeredThisStep != 0u)
        {
            /* 兼容既有语义：触发拍立即撤销运动资格，高度/RGB/蜂鸣从下一拍缓降输出接管。 */
            output->policyPositionActive = 1u;
        }
    }
    if (output->requestDisarm != 0u) directDisarmActive = 1u;

    if ((facts->safety.state != SAFETY_STATE_CLOSED_LOOP) ||
        (facts->safety.valid == 0u) || (facts->paramsValid == 0u) ||
        (facts->initialized == 0u) || (facts->controlReady == 0u) ||
        (directDisarmActive != 0u))
    {
        output->altitudeControlEnable = 0u;
        output->idleThrottleMode = 0u;
        output->altReached = 0u;
        output->policyPositionActive = 1u;
        output->safetyClampMask |= FLIGHT_SEQUENCE_CLAMP_SAFETY_STATE;
    }
    /* 唯一owner在目标/门设置后推进 altitudeHold，并以本拍fresh failsafe做最终钳制。 */
    pidFlightControllerSetIdleThrottleMode(output->idleThrottleMode);
    altitudeHoldSetControlEnabled(output->altitudeControlEnable);
    altitudeHoldSetTargetMm(output->altitudeTargetMm);
    altitudeHoldUpdate(facts->nowMs);
    altitudeHoldGetSnapshot(&output->altitude);
    if (output->altitude.failsafeStage != ALTITUDE_FAILSAFE_NORMAL)
    {
        output->rgbIntent = UART_LINK_RGB_DISCONNECT_WARN;
        output->buzzerPattern = UART_LINK_BUZZER_WARN;
    }
    if (output->altitude.failsafeStage == ALTITUDE_FAILSAFE_RAMP)
    {
        output->altReached = 0u;
        output->policyPositionActive = 1u;
        output->safetyClampMask |= FLIGHT_SEQUENCE_CLAMP_TOF_RAMP;
        output->triggerSources |= FLIGHT_SEQUENCE_TRIGGER_TOF_FAILSAFE;
        if (output->primaryReason == CORE0_FAULT_REASON_NONE)
            output->primaryReason = CORE0_FAULT_REASON_LAND_TOF_FAILSAFE;
    }
    if (output->altitude.requestDisarm != 0u)
    {
        output->requestDisarm = 1u;
        output->altReached = 0u;
        output->policyPositionActive = 1u;
        output->safetyClampMask |= FLIGHT_SEQUENCE_CLAMP_SAFETY_STATE;
    }
    if ((facts->readyBeepActive != 0u) && (output->landingActive == 0u) &&
        (output->altitude.failsafeStage == ALTITUDE_FAILSAFE_NORMAL) &&
        ((output->buzzerPattern == UART_LINK_BUZZER_SILENT) ||
         (output->buzzerPattern == UART_LINK_BUZZER_3S)))
        output->buzzerPattern = UART_LINK_BUZZER_THREE_BEEPS;

    /* 最终水平引导仲裁：Policy本地 > 普通视觉/MOTION；安全钳制已将Policy源置零。 */
    if (output->policyPositionActive == 0u)
    {
        uint8_t externalAllowed = (uint8_t) (output->allowExternalMotion && facts->motionValid &&
            facts->motionFenceOpen && !facts->standalone &&
            facts->systemPhase == CORE_UX_PHASE_HOME && !output->landingActive &&
            output->altitude.failsafeStage != ALTITUDE_FAILSAFE_RAMP);
        if (externalAllowed)
        {
            motionFeedforwardDiffUpdate(facts->motionVx, facts->motionVy,
                facts->motionSeq, facts->nowMs);
            if (renderStage == FLIGHT_SEQUENCE_STAGE_CRUISE)
            {
                output->bodyVelocityFwdMps = facts->motionVx *
                    sequenceParams.motionVelFfVxToFwd;
                output->bodyVelocityRightMps = facts->motionVy *
                    FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT_SIGN *
                    sequenceParams.motionVelFfVyToRight;
                output->bodyVelocityFwdMps += facts->motionWz *
                    sequenceParams.motionYawOrbitOffsetRightM;
                output->bodyVelocityRightMps += facts->motionWz *
                    sequenceParams.motionYawOrbitOffsetFwdM;
            }
            output->pitchFeedforwardRad = motionFeedforwardDiffGetDvX() *
                sequenceParams.motionFfVxToPitch;
            output->rollFeedforwardRad = motionFeedforwardDiffGetDvY() *
                sequenceParams.motionFfVyToRoll;
            output->yawRateRadS = facts->motionWz * sequenceParams.motionFfWzToYaw;
        }
        else motionFeedforwardDiffReset();

        if (output->allowVisionPosition &&
            (renderStage == FLIGHT_SEQUENCE_STAGE_CRUISE) &&
            sequenceParams.visionPosErrEnable && facts->visionFrameValid)
        {
            uint8_t visionFinite = (uint8_t) (finiteFloat(facts->visionErrX) &&
                finiteFloat(facts->visionErrY) && finiteFloat(facts->visionYawErr) &&
                facts->visionErrX >= -FLIGHT_SEQUENCE_MAX_VISION_ERROR_PX &&
                facts->visionErrX <= FLIGHT_SEQUENCE_MAX_VISION_ERROR_PX &&
                facts->visionErrY >= -FLIGHT_SEQUENCE_MAX_VISION_ERROR_PX &&
                facts->visionErrY <= FLIGHT_SEQUENCE_MAX_VISION_ERROR_PX &&
                facts->visionYawErr >= -FLIGHT_SEQUENCE_MAX_VISION_YAW_RAD &&
                facts->visionYawErr <= FLIGHT_SEQUENCE_MAX_VISION_YAW_RAD);
            if (facts->visionTargetValid && visionFinite)
            {
                sequenceContext.lastVisionHadTarget = 1u;
                output->visionErrX = facts->visionErrX;
                output->visionErrY = facts->visionErrY;
                output->visionYawErr = facts->visionYawErr;
                output->visionValid = 1u;
            }
            else if (sequenceContext.lastVisionHadTarget && visionFinite &&
                facts->targetLostAgeMs < 3000u)
            {
                output->visionErrX = facts->visionErrX;
                output->visionErrY = facts->visionErrY;
                output->visionValid = 1u;
            }
        }
    }
    else
    {
        if (output->landingActive != 0u)
        {
            /* 缓降保留Policy显式机体系命令，但撤销外部MOTION微分前馈及其历史。 */
            motionFeedforwardDiffReset();
            output->pitchFeedforwardRad = 0.0f;
            output->rollFeedforwardRad = 0.0f;
        }
        else
        {
            motionFeedforwardDiffUpdate(output->bodyVelocityFwdMps,
                output->bodyVelocityRightMps * FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT_SIGN,
                sequenceContext.cycleSeq, facts->nowMs);
            output->pitchFeedforwardRad = motionFeedforwardDiffGetDvX() *
                sequenceParams.motionFfVxToPitch;
            output->rollFeedforwardRad = motionFeedforwardDiffGetDvY() *
                sequenceParams.motionFfVyToRoll;
        }
    }

    if ((output->safetyClampMask & (FLIGHT_SEQUENCE_CLAMP_SAFETY_STATE |
        FLIGHT_SEQUENCE_CLAMP_TOF_RAMP)) != 0u)
    {
        output->visionValid = 0u;
        output->visionErrX = 0.0f;
        output->visionErrY = 0.0f;
        output->visionYawErr = 0.0f;
        output->bodyVelocityFwdMps = 0.0f;
        output->bodyVelocityRightMps = 0.0f;
        output->yawRateRadS = 0.0f;
        output->pitchFeedforwardRad = 0.0f;
        output->rollFeedforwardRad = 0.0f;
        motionFeedforwardDiffReset();
    }

    output->cycleSeq = sequenceContext.cycleSeq;
    output->episodeSeq = sequenceContext.episodeSeq;
    output->transitionSeq = sequenceContext.transitionSeq;
    output->triggerSources |= sequenceContext.latchedTriggerSources;
    if (output->primaryReason == CORE0_FAULT_REASON_NONE)
        output->primaryReason = sequenceContext.primaryReason;
    output->valid = 1u;
}
