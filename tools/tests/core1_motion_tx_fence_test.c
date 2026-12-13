#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "core1MotionTxFence.h"

int main(void)
{
    core1MotionTxFenceState state;
    core1MotionTxFenceFrame frame;
    memset(&state, 0, sizeof(state));
    memset(&frame, 0, sizeof(frame));

    /* 首个非零意图只能发显式零fence。 */
    assert(core1MotionTxFencePrepare(&state, 100u,
        1.0f, -2.0f, 0.5f, 1u, &frame) == 0u);
    assert(frame.vx == 0.0f && frame.vy == 0.0f && frame.wz == 0.0f &&
        frame.flags == 0u);

    /* 下一拍同一身份才允许真实非零。 */
    assert(core1MotionTxFencePrepare(&state, 101u,
        1.0f, -2.0f, 0.5f, 1u, &frame) == 1u);
    assert(frame.vx == 1.0f && frame.vy == -2.0f && frame.wz == 0.5f &&
        frame.flags == 1u);

    /* STATUS重绑、plan producer代次变化和物理失链共用生产reset入口。 */
    core1MotionTxFenceReset(&state);
    assert(state.primed == 0u);
    assert(core1MotionTxFencePrepare(&state, 102u,
        -1.0f, 2.0f, -0.5f, 0u, &frame) == 0u);
    assert(frame.vx == 0.0f && frame.vy == 0.0f && frame.wz == 0.0f);
    assert(core1MotionTxFencePrepare(&state, 103u,
        -1.0f, 2.0f, -0.5f, 0u, &frame) == 1u);
    assert(frame.vx == -1.0f && frame.vy == 2.0f && frame.wz == -0.5f);

    /* 300ms静默后的下一次非零同样重新建立零fence。 */
    assert(core1MotionTxFencePrepare(&state,
        103u + CORE1_MOTION_TX_REARM_MS,
        0.25f, 0.0f, 0.0f, 0u, &frame) == 0u);
    assert(frame.vx == 0.0f && frame.vy == 0.0f && frame.wz == 0.0f);

    puts("core1_motion_tx_fence_test: PASS");
    return 0;
}
