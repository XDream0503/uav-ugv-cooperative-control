#ifndef CORE1_TAKEOFF_EPOCH_IDENTITY_H
#define CORE1_TAKEOFF_EPOCH_IDENTITY_H

#include <stdint.h>

typedef struct
{
    uint32_t observedProducerGeneration;
    uint32_t observedEpoch;
    uint32_t baselineProducerGeneration;
    uint32_t baselineEpoch;
    uint8_t episodeActive;
} core1TakeoffEpochIdentityState;

typedef struct
{
    uint32_t planProducerGeneration;
    uint32_t planEpoch;
    uint8_t planIdentityValid;
    uint8_t core0StatusUsable;
    uint8_t mode2Active;
    uint8_t launched;
    uint8_t altReached;
} core1TakeoffEpochIdentityInput;

void core1TakeoffEpochIdentityReset(core1TakeoffEpochIdentityState *state);
uint8_t core1TakeoffEpochIdentityStep(core1TakeoffEpochIdentityState *state,
    const core1TakeoffEpochIdentityInput *input);

#endif /* CORE1_TAKEOFF_EPOCH_IDENTITY_H */
