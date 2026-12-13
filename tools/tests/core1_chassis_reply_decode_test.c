#include <assert.h>
#include <string.h>

#include "chassisLinkInternal.h"

static uint32_t sendCount;

void thvd1450Init(void) {}
void thvd1450Poll(void) {}
thvd1450StatusEnum thvd1450ReadFrame(thvd1450FrameStruct *frame)
{
    (void) frame;
    return THVD1450_STATUS_NO_FRAME;
}
thvd1450StatusEnum thvd1450SendBytes(const uint8_t *payload, uint8_t length)
{
    (void) payload;
    (void) length;
    sendCount++;
    return THVD1450_STATUS_OK;
}

static thvd1450FrameStruct makeReply(uint8_t type, uint8_t control)
{
    thvd1450FrameStruct frame;
    memset(&frame, 0, sizeof(frame));
    frame.length = CHASSIS_LINK_TELEMETRY_LENGTH;
    frame.payload[CHASSIS_LINK_TYPE_OFFSET] = type;
    {
        const float vx = 0.1f;
        const float vy = -0.2f;
        const float wz = 0.3f;
        memcpy(&frame.payload[CHASSIS_LINK_VX_OFFSET], &vx, sizeof(vx));
        memcpy(&frame.payload[CHASSIS_LINK_VY_OFFSET], &vy, sizeof(vy));
        memcpy(&frame.payload[CHASSIS_LINK_WZ_OFFSET], &wz, sizeof(wz));
    }
    frame.payload[CHASSIS_LINK_CONTROL_OFFSET] = control;
    return frame;
}

int main(void)
{
    thvd1450FrameStruct frame;
    chassisLinkReplyStruct reply;

    frame = makeReply(CHASSIS_LINK_MSG_TELEMETRY,
        CHASSIS_LINK_STATUS_ENABLED | CHASSIS_LINK_STATUS_ATTITUDE_FAULT);
    assert(chassisLinkDecodeReply(&frame, &reply) == 1u);
    assert(reply.attitudeFault == 1u);
    assert(reply.motionValid == 0u);

    frame.payload[CHASSIS_LINK_CONTROL_OFFSET] = 0u;
    assert(chassisLinkDecodeReply(&frame, &reply) == 1u);
    assert(reply.attitudeFault == 0u);

    frame.payload[CHASSIS_LINK_CONTROL_OFFSET] = 0x80u;
    assert(chassisLinkDecodeReply(&frame, &reply) == 0u);

    frame = makeReply(CHASSIS_LINK_MSG_LORA_MOTION,
        CHASSIS_LINK_LORA_FLAG_TAKEOFF_REQ |
        CHASSIS_LINK_LORA_FLAG_ATTITUDE_FAULT);
    assert(chassisLinkDecodeReply(&frame, &reply) == 1u);
    assert(reply.motionValid == 1u);
    assert(reply.remoteTakeoffReq == 1u);
    assert(reply.attitudeFault == 1u);

    frame.payload[CHASSIS_LINK_CONTROL_OFFSET] = 0u;
    assert(chassisLinkDecodeReply(&frame, &reply) == 1u);
    assert(reply.attitudeFault == 0u);
    assert(reply.remoteTakeoffReq == 0u);

    frame.payload[CHASSIS_LINK_CONTROL_OFFSET] = 0x04u;
    assert(chassisLinkDecodeReply(&frame, &reply) == 0u);

    return 0;
}
