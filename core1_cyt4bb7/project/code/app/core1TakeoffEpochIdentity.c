#include "core1TakeoffEpochIdentity.h"

#include <string.h>

static void captureBaseline(core1TakeoffEpochIdentityState *state)
{
    state->baselineProducerGeneration = state->observedProducerGeneration;
    state->baselineEpoch = state->observedEpoch;
}

void core1TakeoffEpochIdentityReset(core1TakeoffEpochIdentityState *state)
{
    if (state != 0) memset(state, 0, sizeof(*state));
}

uint8_t core1TakeoffEpochIdentityStep(core1TakeoffEpochIdentityState *state,
    const core1TakeoffEpochIdentityInput *input)
{
    if ((state == 0) || (input == 0)) return 0u;
    if ((input->planIdentityValid != 0u) &&
        (input->planProducerGeneration != 0u))
    {
        state->observedProducerGeneration = input->planProducerGeneration;
        state->observedEpoch = input->planEpoch;
    }

    if (input->core0StatusUsable == 0u) return 0u;
    if ((input->mode2Active == 0u) || (input->launched == 0u))
    {
        state->episodeActive = 0u;
        captureBaseline(state);
        return 0u;
    }
    if (input->altReached == 0u)
    {
        /* 飞行中到顶事实短暂撤销时保留已建立episode；真正进入episode前
         * 则持续吸收当前producer+epoch作为旧身份基线。 */
        if (state->episodeActive == 0u) captureBaseline(state);
        return 0u;
    }
    if (state->episodeActive == 0u) state->episodeActive = 1u;
    if ((state->observedProducerGeneration == 0u) ||
        (state->observedEpoch == 0u)) return 0u;
    return (uint8_t) (
        (state->observedProducerGeneration !=
            state->baselineProducerGeneration) ||
        (state->observedEpoch != state->baselineEpoch));
}
