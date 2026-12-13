#ifndef CORE1_CONTINUITY_IDENTITY_H
#define CORE1_CONTINUITY_IDENTITY_H

#include <stdint.h>

#include "beaconTargetContinuity.h"

typedef struct
{
    uint8_t launched;
    uint8_t core3ConfigValid;
    uint8_t core4ConfigValid;
    uint8_t padding;
    uint32_t core3Session;
    uint32_t core4Session;
    uint32_t core3Revision;
    uint32_t core4Revision;
    uint32_t core3Hash;
    uint32_t core4Hash;
} core1ContinuityIdentityInput;

typedef struct
{
    core1ContinuityIdentityInput last;
    uint8_t primed;
} core1ContinuityIdentityState;

void core1ContinuityIdentityReset(core1ContinuityIdentityState *state);
uint8_t core1ContinuityIdentityObserve(core1ContinuityIdentityState *state,
    const core1ContinuityIdentityInput *input);
uint8_t core1ContinuityIdentityApply(core1ContinuityIdentityState *state,
    const core1ContinuityIdentityInput *input,
    beaconTargetContinuity *continuity,
    uint8_t *barrierPending,
    uint8_t *planForceStep);

#endif /* CORE1_CONTINUITY_IDENTITY_H */
