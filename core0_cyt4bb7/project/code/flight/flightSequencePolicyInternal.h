#ifndef _FLIGHT_SEQUENCE_POLICY_INTERNAL_H_
#define _FLIGHT_SEQUENCE_POLICY_INTERNAL_H_

#include "flightSequenceCoordinator.h"

#define FLIGHT_SEQUENCE_POLICY_ACTION_ARM     (1u << 0)
#define FLIGHT_SEQUENCE_POLICY_ACTION_TAKEOFF (1u << 1)
#define FLIGHT_SEQUENCE_POLICY_ACTION_LAND    (1u << 2)

#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_ALTITUDE (1u << 0)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_POSITION (1u << 1)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_RGB      (1u << 2)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_BUZZER   (1u << 3)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_REACHED  (1u << 4)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_DISARM   (1u << 5)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_CONTROL  (1u << 6)
#define FLIGHT_SEQUENCE_POLICY_OVERRIDE_TRANSITION (1u << 7)

typedef struct
{
    flightSequenceStageEnum stage;
    uint32_t stageElapsedMs;
    uint32_t dtMs;
    float stageEntryAltitudeMm;
    float cruiseAltitudeMm;
    uint8_t mode3RequestEvent;
    uint8_t mode2RequestEvent;
} flightSequencePolicyContextStruct;

typedef struct
{
    uint32_t actionMask;
    uint32_t triggerSources;
    uint32_t triggerEventSeq;
    uint32_t overrideMask;
    float altitudeTargetMm;
    float bodyVelocityFwdMps;
    float bodyVelocityRightMps;
    float yawRateRadS;
    uint8_t allowVisionPosition;
    uint8_t allowExternalMotion;
    uint8_t localPositionValid;
    uint8_t rgbIntent;
    uint8_t buzzerPattern;
    uint8_t altReached;
    uint8_t requestDisarm;
    uint8_t touchdown;
    uint8_t altitudeControlEnable;
    uint8_t idleThrottleMode;
    uint8_t stageTransitionReady;
    uint8_t triggerEventValid;
    uint8_t primaryReason;
} flightSequencePolicyDecisionStruct;

void flightSequencePolicyReset(flightSequenceResetReasonEnum reason);
void flightSequencePolicySelectTriggers(const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision);
void flightSequencePolicyApplyStage(const flightSequenceFactsStruct *facts,
    const flightSequencePolicyContextStruct *context,
    flightSequencePolicyDecisionStruct *decision);

#endif /* _FLIGHT_SEQUENCE_POLICY_INTERNAL_H_ */
