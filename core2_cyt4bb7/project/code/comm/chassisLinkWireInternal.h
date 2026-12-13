#ifndef CHASSIS_LINK_WIRE_INTERNAL_H
#define CHASSIS_LINK_WIRE_INTERNAL_H

#include <string.h>

#include "chassisLinkProtocol.h"

static void chassisLinkWireEncodeVector(uint8_t* payload, uint8_t type,
    float vx, float vy, float wz)
{
    payload[CHASSIS_LINK_TYPE_OFFSET] = type;
    memcpy(&payload[CHASSIS_LINK_VX_OFFSET], &vx, sizeof(vx));
    memcpy(&payload[CHASSIS_LINK_VY_OFFSET], &vy, sizeof(vy));
    memcpy(&payload[CHASSIS_LINK_WZ_OFFSET], &wz, sizeof(wz));
}

static void chassisLinkWireDecodeVector(const uint8_t* payload,
    float* vx, float* vy, float* wz)
{
    memcpy(vx, &payload[CHASSIS_LINK_VX_OFFSET], sizeof(*vx));
    memcpy(vy, &payload[CHASSIS_LINK_VY_OFFSET], sizeof(*vy));
    memcpy(wz, &payload[CHASSIS_LINK_WZ_OFFSET], sizeof(*wz));
}

#endif
