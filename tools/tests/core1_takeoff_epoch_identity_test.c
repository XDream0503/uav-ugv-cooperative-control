#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "core1TakeoffEpochIdentity.h"

static core1TakeoffEpochIdentityInput baseInput(void)
{
    core1TakeoffEpochIdentityInput input;
    memset(&input, 0, sizeof(input));
    input.planIdentityValid = 1u;
    input.core0StatusUsable = 1u;
    input.mode2Active = 1u;
    input.launched = 1u;
    input.planProducerGeneration = 10u;
    input.planEpoch = 1u;
    return input;
}

int main(void)
{
    core1TakeoffEpochIdentityState state;
    core1TakeoffEpochIdentityInput input = baseInput();

    core1TakeoffEpochIdentityReset(&state);
    input.altReached = 0u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 0u);
    assert(state.baselineProducerGeneration == 10u &&
        state.baselineEpoch == 1u);

    input.altReached = 1u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 0u);
    input.planEpoch = 2u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 1u);

    /* P1回归：活动episode中cm7_1重启后，即使新代epoch重新从1开始并与
     * 旧baseline数值碰撞，也必须由producer+epoch元组识别为新身份。 */
    input.planProducerGeneration = 11u;
    input.planEpoch = 1u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 1u);

    /* 新代epoch数值不同同样是新身份；STATUS空窗只门控输出，不改写基线。 */
    input.planEpoch = 3u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 1u);
    input.core0StatusUsable = 0u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 0u);
    input.core0StatusUsable = 1u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 1u);

    /* 明确退出本架次后才吸收当前元组为新baseline。 */
    input.launched = 0u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 0u);
    assert(state.episodeActive == 0u &&
        state.baselineProducerGeneration == 11u &&
        state.baselineEpoch == 3u);
    input.launched = 1u;
    input.altReached = 1u;
    assert(core1TakeoffEpochIdentityStep(&state, &input) == 0u);

    puts("core1_takeoff_epoch_identity_test: PASS");
    return 0;
}
