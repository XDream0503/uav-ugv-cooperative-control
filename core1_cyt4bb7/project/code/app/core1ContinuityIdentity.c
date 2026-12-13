#include "core1ContinuityIdentity.h"

#include <string.h>

void core1ContinuityIdentityReset(core1ContinuityIdentityState *state)
{
    if (state != 0) memset(state, 0, sizeof(*state));
}

uint8_t core1ContinuityIdentityObserve(core1ContinuityIdentityState *state,
    const core1ContinuityIdentityInput *input)
{
    uint8_t changed;
    if ((state == 0) || (input == 0)) return 0u;
    if (state->primed == 0u)
    {
        state->last = *input;
        state->primed = 1u;
        return 0u;
    }
    changed = (uint8_t) (memcmp(&state->last, input, sizeof(*input)) != 0);
    state->last = *input;
    return changed;
}

uint8_t core1ContinuityIdentityApply(core1ContinuityIdentityState *state,
    const core1ContinuityIdentityInput *input,
    beaconTargetContinuity *continuity,
    uint8_t *barrierPending,
    uint8_t *planForceStep)
{
    if ((continuity == 0) || (barrierPending == 0) ||
        (planForceStep == 0)) return 0u;
    if (core1ContinuityIdentityObserve(state, input) == 0u) return 0u;
    beaconTargetContinuityInit(continuity);
    *barrierPending = 1u;
    *planForceStep = 1u;
    return 1u;
}
