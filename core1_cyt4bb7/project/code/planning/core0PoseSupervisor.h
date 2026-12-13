#ifndef CORE0_POSE_SUPERVISOR_H
#define CORE0_POSE_SUPERVISOR_H

#include <stdint.h>

typedef enum
{
    CORE0_POSE_STAGE_FRESH = 0u,
    CORE0_POSE_STAGE_HOLD,
    CORE0_POSE_STAGE_ZERO_WAIT,
    CORE0_POSE_STAGE_WAIT_FIRST,
    CORE0_POSE_STAGE_FAULT,
    CORE0_POSE_STAGE_LINK_BYPASS
} core0PoseStageEnum;

typedef struct
{
    uint8_t stage;
    uint8_t positionValid;
    uint8_t positionHolding;
    uint8_t headingValid;
    uint8_t headingHolding;
    uint8_t linkAlive;
    uint8_t poseEpoch;
    uint8_t confidenceQ8;
    uint8_t flags;
    uint8_t motionPermitted;
    uint16_t positionAgeMs;
    uint16_t headingAgeMs;
    float x;
    float y;
    float headingRad;
} core0PoseSupervisorSnapshot;

void core0PoseSupervisorInit(void);
void core0PoseSupervisorStep(uint32_t tickMs,
    uint16_t holdMs,
    float minHeadingConfidence,
    int8_t headingSign,
    float headingOffsetRad,
    core0PoseSupervisorSnapshot *snapshot);

#endif
