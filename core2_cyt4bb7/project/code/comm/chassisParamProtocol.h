#ifndef CHASSIS_PARAM_PROTOCOL_H
#define CHASSIS_PARAM_PROTOCOL_H

#include <stdint.h>

#include "chassisLinkProtocol.h"
#include "paramSyncGlobal.h"

#define CHASSIS_LINK_MSG_PARAM_REQUEST  (0x04u)
#define CHASSIS_LINK_MSG_PARAM_RESPONSE (0x05u)
#define CHASSIS_LINK_MSG_PARAM_GLOBAL_STATE   (0x06u)
#define CHASSIS_LINK_MSG_PARAM_GLOBAL_REQUEST (0x07u)
#define CHASSIS_PARAM_FRAME_BYTES       (15u)
#define CHASSIS_PARAM_DATA_BYTES        (3u)
#define CHASSIS_PARAM_OP_POLL           (0x7Fu)
#define CHASSIS_PARAM_STATUS_PENDING    (1u)
#define CHASSIS_PARAM_TRANSPORT_BEGIN   (0x80u)
#define CHASSIS_PARAM_TRANSPORT_MORE    (0x40u)
#define CHASSIS_PARAM_OWNER_RESTART     (0x20u)
#define CHASSIS_PARAM_STATUS_MASK       (0x3Fu)
#define CHASSIS_PARAM_GLOBAL_FRAME_BYTES (15u)
#define CHASSIS_PARAM_GLOBAL_DATA_BYTES  (10u)
#define CHASSIS_PARAM_GLOBAL_STATE_BYTES (28u)
#define CHASSIS_PARAM_GLOBAL_REQUEST_BYTES (12u)

typedef struct
{
    uint8_t streamSequence;
    uint8_t fragmentIndex;
    uint8_t fragmentCount;
    uint8_t length;
    uint8_t data[CHASSIS_PARAM_GLOBAL_DATA_BYTES];
} chassisParamGlobalFragment;

static inline uint8_t chassisParamGlobalFragmentEncode(uint8_t type,
    const chassisParamGlobalFragment *frame,
    uint8_t payload[CHASSIS_PARAM_GLOBAL_FRAME_BYTES])
{
    uint8_t i;
    if ((frame == 0) || (payload == 0) ||
        ((type != CHASSIS_LINK_MSG_PARAM_GLOBAL_STATE) &&
         (type != CHASSIS_LINK_MSG_PARAM_GLOBAL_REQUEST)) ||
        (frame->fragmentCount == 0u) ||
        (frame->fragmentIndex >= frame->fragmentCount) ||
        (frame->length > CHASSIS_PARAM_GLOBAL_DATA_BYTES)) return 0u;
    payload[0] = type; payload[1] = frame->streamSequence;
    payload[2] = frame->fragmentIndex; payload[3] = frame->fragmentCount;
    payload[4] = frame->length;
    for (i = 0u; i < CHASSIS_PARAM_GLOBAL_DATA_BYTES; i++)
        payload[5u + i] = (i < frame->length) ? frame->data[i] : 0u;
    return 1u;
}

static inline uint8_t chassisParamGlobalFragmentDecode(const uint8_t *payload,
    uint8_t payloadLength, uint8_t expectedType,
    chassisParamGlobalFragment *frame)
{
    uint8_t i;
    if ((payload == 0) || (frame == 0) ||
        (payloadLength != CHASSIS_PARAM_GLOBAL_FRAME_BYTES) ||
        (payload[0] != expectedType) || (payload[3] == 0u) ||
        (payload[2] >= payload[3]) ||
        (payload[4] > CHASSIS_PARAM_GLOBAL_DATA_BYTES)) return 0u;
    frame->streamSequence = payload[1]; frame->fragmentIndex = payload[2];
    frame->fragmentCount = payload[3]; frame->length = payload[4];
    for (i = 0u; i < CHASSIS_PARAM_GLOBAL_DATA_BYTES; i++)
        frame->data[i] = payload[5u + i];
    return 1u;
}

typedef struct
{
    uint32_t requestId;
    uint16_t offset;
    uint8_t op;
    uint8_t reserved;
    uint8_t target;
    uint8_t status;
    uint8_t length;
    uint8_t data[CHASSIS_PARAM_DATA_BYTES];
} chassisParamFrame;

static inline uint8_t chassisParamEncode(uint8_t type,
    const chassisParamFrame *frame, uint8_t payload[CHASSIS_PARAM_FRAME_BYTES])
{
    uint8_t i;
    if ((frame == 0) || (payload == 0) ||
        (frame->length > CHASSIS_PARAM_DATA_BYTES) ||
        ((type != CHASSIS_LINK_MSG_PARAM_REQUEST) &&
            (type != CHASSIS_LINK_MSG_PARAM_RESPONSE))) return 0u;
    payload[0] = type;
    payload[1] = frame->op;
    payload[2] = frame->reserved;
    payload[3] = frame->target;
    payload[4] = frame->status;
    payload[5] = (uint8_t) frame->requestId;
    payload[6] = (uint8_t) (frame->requestId >> 8);
    payload[7] = (uint8_t) (frame->requestId >> 16);
    payload[8] = (uint8_t) (frame->requestId >> 24);
    payload[9] = (uint8_t) frame->offset;
    payload[10] = (uint8_t) (frame->offset >> 8);
    payload[11] = frame->length;
    for (i = 0u; i < CHASSIS_PARAM_DATA_BYTES; i++)
        payload[12u + i] = (i < frame->length) ? frame->data[i] : 0u;
    return 1u;
}

static inline uint8_t chassisParamDecode(const uint8_t *payload,
    uint8_t payloadLength, uint8_t expectedType, chassisParamFrame *frame)
{
    uint8_t i;
    chassisParamFrame candidate;
    if ((payload == 0) || (frame == 0) ||
        (payloadLength != CHASSIS_PARAM_FRAME_BYTES) ||
        (payload[0] != expectedType) ||
        (payload[11] > CHASSIS_PARAM_DATA_BYTES)) return 0u;
    candidate.op = payload[1];
    candidate.reserved = payload[2];
    candidate.target = payload[3];
    candidate.status = payload[4];
    candidate.requestId = (uint32_t) payload[5] |
                              ((uint32_t) payload[6] << 8) | ((uint32_t) payload[7] << 16) |
                              ((uint32_t) payload[8] << 24);
    candidate.offset = (uint16_t) (payload[9] | ((uint16_t) payload[10] << 8));
    candidate.length = payload[11];
    for (i = 0u; i < CHASSIS_PARAM_DATA_BYTES; i++) candidate.data[i] = payload[12u + i];
    *frame = candidate;
    return 1u;
}

#endif
