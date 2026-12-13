#ifndef _CURRENT_SENSE_H_
#define _CURRENT_SENSE_H_

#include <stdint.h>

typedef struct
{
    int16_t fl;
    int16_t fr;
    int16_t bl;
    int16_t br;
    uint32_t seq;
    uint8_t valid;
} currentSenseSnapshotStruct;

void currentSenseInit(void);
void currentSenseClearOffset(uint8_t sampleCount);
void currentSenseSample(void);
void currentSenseGetSnapshot(currentSenseSnapshotStruct *out);

#endif
