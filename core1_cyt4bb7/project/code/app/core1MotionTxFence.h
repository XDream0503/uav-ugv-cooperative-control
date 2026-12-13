#ifndef CORE1_MOTION_TX_FENCE_H
#define CORE1_MOTION_TX_FENCE_H

#include <stdint.h>

#define CORE1_MOTION_TX_REARM_MS (300u)

typedef struct
{
    uint32_t lastTxMs;
    uint8_t primed;
} core1MotionTxFenceState;

typedef struct
{
    float vx;
    float vy;
    float wz;
    uint8_t flags;
} core1MotionTxFenceFrame;

void core1MotionTxFenceReset(core1MotionTxFenceState *state);
uint8_t core1MotionTxFencePrepare(core1MotionTxFenceState *state,
    uint32_t nowMs, float vx, float vy, float wz, uint8_t flags,
    core1MotionTxFenceFrame *frame);

#endif /* CORE1_MOTION_TX_FENCE_H */
