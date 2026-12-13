#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "core1ContinuityIdentity.h"

static core1ContinuityIdentityInput baseIdentity(void)
{
    core1ContinuityIdentityInput input;
    memset(&input, 0, sizeof(input));
    input.launched = 1u;
    input.core3ConfigValid = 1u;
    input.core4ConfigValid = 1u;
    input.core3Session = 30u;
    input.core4Session = 40u;
    input.core3Revision = 3u;
    input.core4Revision = 4u;
    input.core3Hash = 0x33333333u;
    input.core4Hash = 0x44444444u;
    return input;
}

static void expectChange(core1ContinuityIdentityInput next)
{
    core1ContinuityIdentityState state;
    beaconTargetContinuity continuity;
    core1ContinuityIdentityInput initial = baseIdentity();
    uint8_t barrierPending = 0u;
    uint8_t planForceStep = 0u;
    core1ContinuityIdentityReset(&state);
    beaconTargetContinuityInit(&continuity);
    continuity.last.valid = 1u;
    continuity.searchRunning = 1u;
    continuity.searchTimedOut = 1u;
    assert(core1ContinuityIdentityApply(&state, &initial, &continuity,
        &barrierPending, &planForceStep) == 0u);
    assert(continuity.last.valid == 1u);
    assert(core1ContinuityIdentityApply(&state, &initial, &continuity,
        &barrierPending, &planForceStep) == 0u);
    assert(core1ContinuityIdentityApply(&state, &next, &continuity,
        &barrierPending, &planForceStep) == 1u);
    assert(memcmp(&state.last, &next, sizeof(next)) == 0);
    assert(continuity.last.valid == 0u);
    assert(continuity.searchRunning == 0u);
    assert(continuity.searchTimedOut == 0u);
    assert(barrierPending == 1u);
    assert(planForceStep == 1u);
}

int main(void)
{
    core1ContinuityIdentityState state;
    core1ContinuityIdentityInput input = baseIdentity();
    core1ContinuityIdentityInput next;

    core1ContinuityIdentityReset(&state);
    assert(state.primed == 0u);
    assert(core1ContinuityIdentityObserve(&state, &input) == 0u);
    assert(state.primed == 1u);
    assert(core1ContinuityIdentityObserve(&state, &input) == 0u);

    next = input; next.launched = 0u; expectChange(next);
    next = input; next.core3Session = 1u; expectChange(next);
    next = input; next.core4Session = 1u; expectChange(next);
    next = input; next.core3Revision++; expectChange(next);
    next = input; next.core4Revision++; expectChange(next);
    next = input; next.core3Hash ^= 1u; expectChange(next);
    next = input; next.core4Hash ^= 1u; expectChange(next);
    next = input; next.core3ConfigValid = 0u; expectChange(next);
    next = input; next.core4ConfigValid = 0u; expectChange(next);

    core1ContinuityIdentityReset(&state);
    assert(state.primed == 0u);
    puts("core1_continuity_identity_test: PASS");
    return 0;
}
