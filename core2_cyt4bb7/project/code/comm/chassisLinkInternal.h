#ifndef CHASSIS_LINK_INTERNAL_H
#define CHASSIS_LINK_INTERNAL_H

#include <stdint.h>

#include "THVD1450_protocol.h"

typedef struct
{
    float vx;
    float vy;
    float wz;
    uint8_t cmd;
    uint8_t sysByte;
    uint8_t valid;
} chassisLinkCommandDecodeStruct;

static inline uint32_t chassisLinkNextParamBridgeBootGeneration(
    uint32_t retained, uint32_t retainedInverse, uint32_t *nextInverse)
{
    uint32_t next = retained;
    if ((next == 0u) || (retainedInverse != ~next)) next = 0u;
    next++;
    if (next == 0u) next = 1u;
    *nextInverse = ~next;
    return next;
}

uint8_t chassisLinkCommandValid(float vx, float vy, float wz);
void chassisLinkDecodeCommand(const thvd1450FrameStruct* frame,
    chassisLinkCommandDecodeStruct* decoded);

#endif
