#include "flightSequencePolicyInternal.h"

#include <string.h>

#include "configFlightSequence.h"
#include "coreDataTransfer.h"
#include "uartLinkProto.h"

/*
 * 现场唯一编辑面：触发选择与阶段位置命令均集中在本文件。
 * 不注册回调、不使用 weak/动态内存，也不进入 ISR。
 */
typedef struct
{
    float descentTargetMm;
    uint8_t descentPrimed;
    uint8_t descentReanchorPending;
} flightSequencePolicyPrivateStruct;

static flightSequencePolicyPrivateStruct policyPrivate;

static inline void flightSequencePolicySlowRise(
    const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision)
{
    float fraction;
    (void) facts;
    fraction = (TAKEOFF_RAMP_MS > 0u) ?
        ((float) context->stageElapsedMs / (float) TAKEOFF_RAMP_MS) : 1.0f;
    if (fraction > 1.0f) fraction = 1.0f;
    decision->overrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_RGB |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_BUZZER |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_REACHED;
    decision->altitudeTargetMm = context->stageEntryAltitudeMm + fraction *
        (context->cruiseAltitudeMm - context->stageEntryAltitudeMm);
    decision->bodyVelocityFwdMps = 0.0f;
    decision->bodyVelocityRightMps = 0.0f;
    decision->yawRateRadS = 0.0f;
    decision->allowVisionPosition = 0u;
    decision->allowExternalMotion = 1u;
    decision->localPositionValid = 0u; /* 默认保留HEAD的非巡航角度/yaw前馈；改为1即可启用本地命令并排他接管。 */
    decision->rgbIntent = UART_LINK_RGB_TKO_RAMP;
    decision->buzzerPattern = UART_LINK_BUZZER_1HZ;
    decision->altReached = 0u;
    decision->overrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL;
    decision->altitudeControlEnable = 1u;
    decision->idleThrottleMode = 0u;
}

static inline void flightSequencePolicySlowDescent(
    const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision)
{
    if (policyPrivate.descentPrimed == 0u)
    {
        policyPrivate.descentTargetMm = context->stageEntryAltitudeMm;
        policyPrivate.descentPrimed = 1u;
        policyPrivate.descentReanchorPending = facts->altitude.healthy ? 0u : 1u;
    }
    if (facts->altitude.healthy == 0u)
    {
        policyPrivate.descentReanchorPending = 1u;
    }
    else if (policyPrivate.descentReanchorPending != 0u)
    {
        policyPrivate.descentTargetMm = (float) facts->altitude.distanceMm;
        policyPrivate.descentReanchorPending = 0u;
    }
    else
    {
        policyPrivate.descentTargetMm -= LAND_DESCEND_RATE_MM_S *
            ((float) context->dtMs / 1000.0f);
        if (policyPrivate.descentTargetMm < LAND_FLOOR_MM)
            policyPrivate.descentTargetMm = LAND_FLOOR_MM;
    }

    decision->overrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_RGB |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_BUZZER |
        FLIGHT_SEQUENCE_POLICY_OVERRIDE_REACHED;
    decision->altitudeTargetMm = policyPrivate.descentTargetMm;
    decision->bodyVelocityFwdMps = 0.0f;
    decision->bodyVelocityRightMps = 0.0f;
    decision->yawRateRadS = 0.0f;
    decision->allowVisionPosition = 0u;
    decision->allowExternalMotion = 0u;
    decision->localPositionValid = 1u;
    decision->rgbIntent = UART_LINK_RGB_DISCONNECT_WARN;
    decision->buzzerPattern = UART_LINK_BUZZER_WARN;
    decision->altReached = 0u;
    decision->overrideMask |= FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL;
    decision->altitudeControlEnable = 1u;
    decision->idleThrottleMode = 0u;
    /* 目标到地板只表示继续保持最低高度，不能证明飞机已经触地。
     * 仅允许健康 ToF 的实测高度触发停桨，避免实际下降跟随滞后时高空 disarm。 */
    if (facts->altitude.healthy &&
        ((float) facts->altitude.distanceMm <= LAND_TOUCHDOWN_MM))
    {
        decision->touchdown = 1u;
    }
}

void flightSequencePolicyReset(flightSequenceResetReasonEnum reason)
{
    (void) reason;
    memset(&policyPrivate, 0, sizeof(policyPrivate));
}

void flightSequencePolicySelectTriggers(const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision)
{
    if ((facts == 0) || (context == 0) || (decision == 0)) return;

    if (facts->k5LaunchEdge != 0u)
    {
        decision->actionMask |= FLIGHT_SEQUENCE_POLICY_ACTION_ARM;
        decision->triggerSources |= FLIGHT_SEQUENCE_TRIGGER_K5_LAUNCH;
        decision->triggerEventSeq = facts->coordinatorCycleSeq;
        decision->triggerEventValid = 1u;
        if (facts->systemMode != (uint8_t) UART_LINK_SYS_MODE_LORA_FWD)
            decision->actionMask |= FLIGHT_SEQUENCE_POLICY_ACTION_TAKEOFF;
    }
    if (context->mode3RequestEvent != 0u)
    {
        decision->triggerSources |= FLIGHT_SEQUENCE_TRIGGER_LORA_MODE3;
        decision->triggerEventSeq = facts->mode3RequestSeq;
        decision->triggerEventValid = 1u;
        if (context->stage == FLIGHT_SEQUENCE_STAGE_IDLE)
            decision->actionMask |= FLIGHT_SEQUENCE_POLICY_ACTION_TAKEOFF;
        else
        {
            decision->actionMask |= FLIGHT_SEQUENCE_POLICY_ACTION_LAND;
            decision->primaryReason = CORE0_FAULT_REASON_LAND_LORA_MODE3;
        }
    }
    if ((context->mode2RequestEvent != 0u) &&
        (context->stage != FLIGHT_SEQUENCE_STAGE_IDLE))
    {
        decision->actionMask |= FLIGHT_SEQUENCE_POLICY_ACTION_LAND;
        decision->triggerSources |= FLIGHT_SEQUENCE_TRIGGER_LORA_MODE2;
        decision->triggerEventSeq = facts->mode2RequestSeq;
        decision->triggerEventValid = 1u;
        decision->primaryReason = CORE0_FAULT_REASON_LAND_LORA_MODE2;
    }
}

void flightSequencePolicyApplyStage(const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision)
{
    if ((facts == 0) || (context == 0) || (decision == 0)) return;
    if (context->stage == FLIGHT_SEQUENCE_STAGE_RAMP)
        flightSequencePolicySlowRise(facts, context, decision);
    else if (context->stage == FLIGHT_SEQUENCE_STAGE_DESCENDING)
        flightSequencePolicySlowDescent(facts, context, decision);
}
