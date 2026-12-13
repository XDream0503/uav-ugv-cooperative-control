#ifndef _FLIGHT_SEQUENCE_COORDINATOR_H_
#define _FLIGHT_SEQUENCE_COORDINATOR_H_

#include <stdint.h>

#include "modeFlight.h"
#include "altitudeHold.h"

typedef enum
{
    FLIGHT_SEQUENCE_STAGE_IDLE = 0u,
    FLIGHT_SEQUENCE_STAGE_WAIT = 1u,
    FLIGHT_SEQUENCE_STAGE_RAMP = 2u,
    FLIGHT_SEQUENCE_STAGE_CRUISE = 3u,
    FLIGHT_SEQUENCE_STAGE_DESCENDING = 4u,
    FLIGHT_SEQUENCE_STAGE_LANDED = 5u
} flightSequenceStageEnum;

typedef enum
{
    FLIGHT_SEQUENCE_RESET_INIT = 0u,
    FLIGHT_SEQUENCE_RESET_DISARM = 1u,
    FLIGHT_SEQUENCE_RESET_PROTECT = 2u,
    FLIGHT_SEQUENCE_RESET_MODE = 3u,
    FLIGHT_SEQUENCE_RESET_REJOIN = 4u,
    FLIGHT_SEQUENCE_RESET_ABORT = 5u
} flightSequenceResetReasonEnum;

#define FLIGHT_SEQUENCE_TRIGGER_K5_LAUNCH       (1u << 0)
#define FLIGHT_SEQUENCE_TRIGGER_K5_STANDBY      (1u << 1)
#define FLIGHT_SEQUENCE_TRIGGER_LORA_MODE3      (1u << 2)
#define FLIGHT_SEQUENCE_TRIGGER_LORA_MODE2      (1u << 3)
#define FLIGHT_SEQUENCE_TRIGGER_CORE1_LOST      (1u << 4)
#define FLIGHT_SEQUENCE_TRIGGER_CORE2_LOST      (1u << 5)
#define FLIGHT_SEQUENCE_TRIGGER_REQUIRED_VISION_FAULT (1u << 6)
#define FLIGHT_SEQUENCE_TRIGGER_TOF_FAILSAFE    (1u << 7)
#define FLIGHT_SEQUENCE_TRIGGER_CORE2_ATTITUDE_FAULT (1u << 8)
#define FLIGHT_SEQUENCE_TRIGGER_POLICY_CUSTOM0  (1u << 16)
#define FLIGHT_SEQUENCE_TRIGGER_POLICY_CUSTOM1  (1u << 17)
#define FLIGHT_SEQUENCE_TRIGGER_POLICY_CUSTOM2  (1u << 18)
#define FLIGHT_SEQUENCE_TRIGGER_POLICY_CUSTOM3  (1u << 19)
#define FLIGHT_SEQUENCE_TRIGGER_POLICY_MASK     (0x00FF0000u)

#define FLIGHT_SEQUENCE_REASON_POLICY_CUSTOM0   (0x80u)
#define FLIGHT_SEQUENCE_REASON_POLICY_CUSTOM1   (0x81u)

#define FLIGHT_SEQUENCE_CLAMP_NONE              (0u)
#define FLIGHT_SEQUENCE_CLAMP_SAFETY_STATE      (1u << 0)
#define FLIGHT_SEQUENCE_CLAMP_TOF_RAMP          (1u << 1)
#define FLIGHT_SEQUENCE_CLAMP_LANDING           (1u << 2)
#define FLIGHT_SEQUENCE_CLAMP_POLICY_INVALID    (1u << 3)
#define FLIGHT_SEQUENCE_CLAMP_REQUIRED_LINK     (1u << 4)

/* 完整前台事实快照。每个外部事实保留独立 valid/age/seq，Policy 不得把它们合成总 valid。 */
typedef struct
{
    uint32_t nowMs;
    uint32_t callerCycleSeq;
    uint32_t dtMs;
    uint32_t coordinatorCycleSeq;
    uint32_t coordinatorTransitionSeq;
    uint32_t coordinatorEpisodeSeq;
    flightSafetySnapshotStruct safety;
    uint8_t initialized;
    uint8_t controlReady;
    uint8_t systemMode;
    uint8_t systemPhase;
    uint8_t standalone;
    uint8_t paramsValid;
    uint8_t readyBeepActive;

    uint8_t k5LaunchEdge;
    uint8_t k5StandbyEdge;
    uint8_t faultLatched;
    uint8_t rejoinEdge;

    uint8_t mode3RequestValid;
    uint8_t mode3RequestLevel;
    uint16_t mode3RequestAgeMs;
    uint32_t mode3RequestSeq;
    uint8_t mode3RequestArmed;
    uint8_t mode2RequestValid;
    uint8_t mode2RequestLevel;
    uint16_t mode2RequestAgeMs;
    uint32_t mode2RequestSeq;
    uint8_t mode2RequestArmed;

    uint8_t core1Online;
    uint8_t core1FactValid;
    uint8_t core2FactValid;
    uint8_t requiredVisionFactValid;
    uint8_t core2LinkLost;
    uint8_t core2AttitudeFault;
    uint8_t requiredVisionFault;
    uint8_t visionFaultSource;
    uint8_t visionFaultClass;
    uint16_t core1AgeMs;
    uint16_t core2AgeMs;
    uint16_t requiredVisionAgeMs;
    uint32_t linkSeq;
    uint32_t core1Seq;
    uint32_t core2Seq;
    uint32_t requiredVisionSeq;

    altitudeHoldSnapshotStruct altitude;

    float visionErrX;
    float visionErrY;
    float visionYawErr;
    uint8_t visionTargetValid;
    uint8_t visionFrameValid;
    uint16_t visionAgeMs;
    uint16_t targetLostAgeMs;
    uint32_t visionSeq;

    /* ^ 灯板原始位置事实，来自独立视觉调试快照。 */
    float chevronX;
    float chevronY;
    float chevronOrientationRad;
    float chevronOrientationConfidence;
    uint8_t chevronPositionValid;
    uint8_t chevronOrientationValid;
    uint16_t chevronAgeMs;
    uint32_t chevronSeq;

    /* 信标/寻灯状态由 Core1 STATUS 的独立业务新鲜度发布。 */
    uint16_t beaconCount;
    uint8_t beaconAny;
    uint8_t beaconSearching;
    uint8_t beaconSearchTimedOut;
    uint8_t beaconStateValid;
    uint16_t beaconStateAgeMs;
    uint32_t beaconStateSeq;

    float motionVx;
    float motionVy;
    float motionWz;
    uint8_t motionValid;
    uint8_t motionFenceOpen;
    uint16_t motionAgeMs;
    uint32_t motionSeq;

    float kfVelocityFwdMps;
    float kfVelocityRightMps;
    uint8_t kfVelocityValid;
} flightSequenceFactsStruct;

typedef struct
{
    uint32_t cycleSeq;
    uint32_t episodeSeq;
    uint32_t transitionSeq;
    uint32_t triggerSources;
    uint32_t rejectedOverrideMask;
    uint32_t safetyClampMask;
    uint32_t stageElapsedMs;
    flightSequenceStageEnum stage;
    uint8_t primaryReason;
    uint8_t valid;
    uint8_t requestLaunch;
    uint8_t requestDisarm;
    uint8_t acknowledgeFault;
    uint8_t landingActive;
    uint8_t altitudeControlEnable;
    uint8_t idleThrottleMode;
    uint8_t altReached;
    uint8_t rgbIntent;
    uint8_t buzzerPattern;
    float altitudeTargetMm;

    /* 最终引导命令；调用层只允许机械提交，不得再解释来源或组合门。 */
    float visionErrX;
    float visionErrY;
    float visionYawErr;
    uint8_t visionValid;
    uint8_t visionHeld;
    uint8_t allowVisionPosition;
    uint8_t allowExternalMotion;
    float bodyVelocityFwdMps;
    float bodyVelocityRightMps;
    float yawRateRadS;
    float pitchFeedforwardRad;
    float rollFeedforwardRad;
    uint8_t policyPositionActive;

    altitudeHoldSnapshotStruct altitude;
} flightSequenceOutputStruct;

void flightSequenceInit(uint32_t nowMs);
void flightSequenceApplyParams(void);
void flightSequenceStep(const flightSequenceFactsStruct *facts,
    flightSequenceOutputStruct *output);
void flightSequenceReset(flightSequenceResetReasonEnum reason);

#endif /* _FLIGHT_SEQUENCE_COORDINATOR_H_ */
