#include "core1MotionTxFence.h"

#include <string.h>

void core1MotionTxFenceReset(core1MotionTxFenceState *state)
{
    if (state != 0) memset(state, 0, sizeof(*state));
}

uint8_t core1MotionTxFencePrepare(core1MotionTxFenceState *state,
    uint32_t nowMs, float vx, float vy, float wz, uint8_t flags,
    core1MotionTxFenceFrame *frame)
{
    uint8_t nonzero;
    if ((state == 0) || (frame == 0)) return 0u;
    nonzero = (uint8_t) ((vx != 0.0f) || (vy != 0.0f) ||
        (wz != 0.0f) || (flags != 0u));
    if ((nonzero != 0u) &&
        ((state->primed == 0u) ||
         ((uint32_t) (nowMs - state->lastTxMs) >= CORE1_MOTION_TX_REARM_MS)))
    {
        frame->vx = 0.0f;
        frame->vy = 0.0f;
        frame->wz = 0.0f;
        frame->flags = 0u;
        state->primed = 1u;
        state->lastTxMs = nowMs;
        return 0u;
    }
    frame->vx = vx;
    frame->vy = vy;
    frame->wz = wz;
    frame->flags = flags;
    state->primed = 1u;
    state->lastTxMs = nowMs;
    return 1u;
}
