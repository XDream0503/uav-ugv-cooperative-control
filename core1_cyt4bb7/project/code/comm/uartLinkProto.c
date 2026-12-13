#include "uartLinkProto.h"

/* float ↔ 4 字节小端互转（core0/core1 同为小端 ARM，按字节显式拼装传输）。 */
typedef union { float f; uint8_t b[4]; } uartLinkFloatBytes;

static uint8_t crc8AtmUpdate(uint8_t crc, uint8_t data)
{
    uint8_t bit;
    crc ^= data;
    for (bit = 0u; bit < 8u; bit++)
    {
        crc = (crc & 0x80u) ? (uint8_t)((crc << 1u) ^ 0x07u) : (uint8_t)(crc << 1u);
    }
    return crc;
}

static uint8_t xorU32Le(uint8_t value, uint32_t data)
{
    return (uint8_t)(value ^ (uint8_t)data ^ (uint8_t)(data >> 8)
        ^ (uint8_t)(data >> 16) ^ (uint8_t)(data >> 24));
}

static uint8_t xorU16Le(uint8_t value, uint16_t data)
{
    return (uint8_t)(value ^ (uint8_t)data ^ (uint8_t)(data >> 8));
}

static void putU32Le(uint8_t *buffer, uint8_t offset, uint32_t value)
{
    buffer[offset] = (uint8_t)value;
    buffer[offset + 1u] = (uint8_t)(value >> 8);
    buffer[offset + 2u] = (uint8_t)(value >> 16);
    buffer[offset + 3u] = (uint8_t)(value >> 24);
}

static uint32_t getU32Le(const uint8_t *buffer, uint8_t offset)
{
    return (uint32_t)buffer[offset]
        | ((uint32_t)buffer[offset + 1u] << 8)
        | ((uint32_t)buffer[offset + 2u] << 16)
        | ((uint32_t)buffer[offset + 3u] << 24);
}

/* 按 type 返回帧总长（含 HEAD/TAIL）；未知 type 返回 0。 */
static uint8_t uartLinkProtoFrameLen(uint8_t type)
{
    switch (type)
    {
        case UART_LINK_TYPE_PING:
        case UART_LINK_TYPE_ACK:
        case UART_LINK_TYPE_HEARTBEAT:
            return UART_LINK_FRAME_LENGTH;
        case UART_LINK_TYPE_STATUS:
            return UART_LINK_FRAME_LENGTH_STATUS;
        case UART_LINK_TYPE_CORE0_STATUS:
            return UART_LINK_FRAME_LENGTH_C0STATUS;
        case UART_LINK_TYPE_CORE0_POSE:
            return UART_LINK_FRAME_LENGTH_C0POSE;
        case UART_LINK_TYPE_MOTION:
            return UART_LINK_FRAME_LENGTH_MOTION;
        case UART_LINK_TYPE_KVM_CONTROL:
            return UART_LINK_FRAME_LENGTH_KVM_CONTROL;
        case UART_LINK_TYPE_KVM_EVENT:
            return UART_LINK_FRAME_LENGTH_KVM_EVENT;
        case UART_LINK_TYPE_KVM_STATUS:
        case UART_LINK_TYPE_PARAM_REQUEST:
        case UART_LINK_TYPE_PARAM_RESPONSE:
            return UART_LINK_FRAME_LENGTH_KVM_STATUS;
        case UART_LINK_TYPE_PARAM_GLOBAL_REQUEST:
            return UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_REQUEST;
        case UART_LINK_TYPE_PARAM_GLOBAL_STATE:
            return UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_STATE;
        default:
            return 0u;
    }
}

void uartLinkProtoInit(uartLinkParserStruct *parser)
{
    uint8_t i;

    if (0 == parser)
    {
        return;
    }

    parser->index = 0u;
    parser->expectLen = 0u;
    for (i = 0u; i < UART_LINK_FRAME_LENGTH_MAX; ++i)
    {
        parser->buffer[i] = 0u;
    }
}

uint8_t uartLinkProtoChecksum(const uartLinkFrameStruct *frame)
{
    if (0 == frame)
    {
        return 0u;
    }

    if (UART_LINK_TYPE_STATUS == frame->type)
    {
        uint8_t beaconLo = (uint8_t)(frame->beaconCount & 0xFFu);
        uint8_t beaconHi = (uint8_t)((frame->beaconCount >> 8) & 0xFFu);
        return (uint8_t)(frame->type ^ frame->sequence ^ beaconLo ^ beaconHi ^
            frame->linkFlags ^ frame->faultSource ^ frame->faultClass ^
            (uint8_t)frame->producerBootSession ^ (uint8_t)(frame->producerBootSession >> 8) ^
            (uint8_t)(frame->producerBootSession >> 16) ^ (uint8_t)(frame->producerBootSession >> 24));
    }

    if (UART_LINK_TYPE_CORE0_STATUS == frame->type)
    {
        uint8_t crc = 0u;
        crc = crc8AtmUpdate(crc, frame->type);
        crc = crc8AtmUpdate(crc, frame->sequence);
        crc = crc8AtmUpdate(crc, frame->safetyState);
        crc = crc8AtmUpdate(crc, frame->armProgress);
        crc = crc8AtmUpdate(crc, frame->statusFlags);
        crc = crc8AtmUpdate(crc, frame->sysCtrl);
        return crc8AtmUpdate(crc, frame->buzzer);
    }

    if (UART_LINK_TYPE_MOTION == frame->type)
    {
        uartLinkFloatBytes vx, vy, wz;
        uint8_t i;
        uint8_t x = 0u;
        vx.f = frame->motionVx;
        vy.f = frame->motionVy;
        wz.f = frame->motionWz;
        x = crc8AtmUpdate(x, frame->type);
        x = crc8AtmUpdate(x, frame->sequence);
        for (i = 0u; i < 4u; i++) x = crc8AtmUpdate(x, vx.b[i]);
        for (i = 0u; i < 4u; i++) x = crc8AtmUpdate(x, vy.b[i]);
        for (i = 0u; i < 4u; i++) x = crc8AtmUpdate(x, wz.b[i]);
        x = crc8AtmUpdate(x, frame->motionFlags);
        x = crc8AtmUpdate(x, (uint8_t)frame->producerBootSession);
        x = crc8AtmUpdate(x, (uint8_t)(frame->producerBootSession >> 8));
        x = crc8AtmUpdate(x, (uint8_t)(frame->producerBootSession >> 16));
        return crc8AtmUpdate(x, (uint8_t)(frame->producerBootSession >> 24));
    }

    if (UART_LINK_TYPE_CORE0_POSE == frame->type)
    {
        uartLinkFloatBytes yaw;
        uint8_t i;
        uint8_t x = (uint8_t)(frame->type ^ frame->sequence ^ frame->poseEpoch
            ^ (uint8_t)(frame->poseXQ8 & 0xFFu) ^ (uint8_t)((frame->poseXQ8 >> 8) & 0xFFu)
            ^ (uint8_t)(frame->poseYQ8 & 0xFFu) ^ (uint8_t)((frame->poseYQ8 >> 8) & 0xFFu));
        yaw.f = frame->poseOrientationRad;
        for (i = 0u; i < 4u; i++) x = (uint8_t)(x ^ yaw.b[i]);
        x = (uint8_t)(x ^ frame->poseConfidenceQ8 ^ frame->poseFlags);
        return x;
    }

    if (UART_LINK_TYPE_KVM_CONTROL == frame->type)
    {
        uint8_t x = (uint8_t)(frame->type ^ frame->sequence);
        x = xorU32Le(x, frame->kvmTargetSession);
        x = xorU32Le(x, frame->kvmRouteSession);
        x = xorU32Le(x, frame->kvmRouteEpoch);
        x = (uint8_t)(x ^ frame->kvmTarget);
        return xorU16Le(x, frame->kvmLeaseMs);
    }

    if (UART_LINK_TYPE_KVM_EVENT == frame->type)
    {
        uint8_t x = (uint8_t)(frame->type ^ frame->sequence);
        x = xorU32Le(x, frame->kvmTargetSession);
        x = xorU32Le(x, frame->kvmRouteSession);
        x = xorU32Le(x, frame->kvmRouteEpoch);
        x = xorU32Le(x, frame->kvmEventSeq);
        return (uint8_t)(x ^ frame->kvmTarget ^ frame->kvmKeyId ^ frame->kvmKeyState);
    }

    if (UART_LINK_TYPE_KVM_STATUS == frame->type)
    {
        uint8_t x = (uint8_t)(frame->type ^ frame->sequence);
        x = xorU32Le(x, frame->kvmTargetSession);
        x = xorU32Le(x, frame->kvmRouteSession);
        x = xorU32Le(x, frame->kvmRouteEpoch);
        x = xorU32Le(x, frame->kvmEventSeq);
        x = (uint8_t)(x ^ frame->kvmTarget ^ frame->kvmActiveTarget
            ^ frame->kvmMenuStates ^ frame->kvmFlags ^ frame->kvmAckResult);
        return xorU16Le(x, frame->kvmCore3AgeMs);
    }

    if ((UART_LINK_TYPE_PARAM_REQUEST == frame->type) ||
        (UART_LINK_TYPE_PARAM_RESPONSE == frame->type))
    {
        uint8_t crc = 0u;
        uint8_t i;
        crc = crc8AtmUpdate(crc, frame->type);
        crc = crc8AtmUpdate(crc, frame->sequence);
        crc = crc8AtmUpdate(crc, frame->paramOp);
        crc = crc8AtmUpdate(crc, frame->paramReserved);
        crc = crc8AtmUpdate(crc, frame->paramTarget);
        crc = crc8AtmUpdate(crc, frame->paramStatus);
        for (i = 0u; i < 4u; i++) crc = crc8AtmUpdate(crc,
            (uint8_t)(frame->paramRequestId >> (8u * i)));
        crc = crc8AtmUpdate(crc, (uint8_t)frame->paramOffset);
        crc = crc8AtmUpdate(crc, (uint8_t)(frame->paramOffset >> 8));
        crc = crc8AtmUpdate(crc, frame->paramLength);
        for (i = 0u; i < UART_LINK_PARAM_DATA_BYTES; i++)
            crc = crc8AtmUpdate(crc,
                (i < frame->paramLength) ? frame->paramData[i] : 0u);
        return crc;
    }

    if (UART_LINK_TYPE_PARAM_GLOBAL_REQUEST == frame->type)
    {
        uint8_t crc = 0u;
        uint8_t i;
        crc = crc8AtmUpdate(crc, frame->type);
        crc = crc8AtmUpdate(crc, frame->sequence);
        for (i = 0u; i < 4u; i++) crc = crc8AtmUpdate(crc,
            (uint8_t)(frame->paramGlobalRequest.producerBootGeneration >> (8u * i)));
        for (i = 0u; i < 4u; i++) crc = crc8AtmUpdate(crc,
            (uint8_t)(frame->paramGlobalRequest.sequence >> (8u * i)));
        crc = crc8AtmUpdate(crc, frame->paramGlobalRequest.origin);
        crc = crc8AtmUpdate(crc, frame->paramGlobalRequest.action);
        crc = crc8AtmUpdate(crc, frame->paramGlobalRequest.slot);
        return crc8AtmUpdate(crc, frame->paramGlobalRequest.reserved);
    }

    if (UART_LINK_TYPE_PARAM_GLOBAL_STATE == frame->type)
    {
        const uint32_t words[5] = {
            frame->paramGlobalState.coordinatorBootGeneration,
            frame->paramGlobalState.sequence,
            frame->paramGlobalState.requestBootGeneration,
            frame->paramGlobalState.requestSequence,
            frame->paramGlobalState.transactionId
        };
        const uint8_t bytes[8] = {
            frame->paramGlobalState.origin, frame->paramGlobalState.action,
            frame->paramGlobalState.slot, frame->paramGlobalState.phase,
            frame->paramGlobalState.target, frame->paramGlobalState.error,
            frame->paramGlobalState.readyMask, frame->paramGlobalState.flags
        };
        uint8_t crc = 0u;
        uint8_t i, j;
        crc = crc8AtmUpdate(crc, frame->type);
        crc = crc8AtmUpdate(crc, frame->sequence);
        for (i = 0u; i < 5u; i++)
            for (j = 0u; j < 4u; j++) crc = crc8AtmUpdate(crc,
                (uint8_t)(words[i] >> (8u * j)));
        for (i = 0u; i < 8u; i++) crc = crc8AtmUpdate(crc, bytes[i]);
        return crc;
    }

    /* 基础帧：type ^ seq ^ value */
    return (uint8_t)(frame->type ^ frame->sequence ^ frame->value);
}

uartLinkProtoStatusEnum uartLinkProtoEncode(const uartLinkFrameStruct *frame, uint8_t *buffer, uint8_t bufferSize)
{
    uint8_t frameLen;

    if (0 == frame || 0 == buffer)
    {
        return UART_LINK_PROTO_STATUS_INVALID_PARAM;
    }

    frameLen = uartLinkProtoFrameLen(frame->type);
    if (0u == frameLen)
    {
        return UART_LINK_PROTO_STATUS_TYPE_ERROR;
    }
    if (bufferSize < frameLen)
    {
        return UART_LINK_PROTO_STATUS_INVALID_PARAM;
    }

    buffer[0] = UART_LINK_FRAME_HEAD;
    buffer[1] = frame->type;
    buffer[2] = frame->sequence;

    if (UART_LINK_TYPE_STATUS == frame->type)
    {
        buffer[3] = (uint8_t)(frame->beaconCount & 0xFFu);
        buffer[4] = (uint8_t)((frame->beaconCount >> 8) & 0xFFu);
        buffer[5] = frame->linkFlags;
        buffer[6] = frame->faultSource;
        buffer[7] = frame->faultClass;
        putU32Le(buffer, 8u, frame->producerBootSession);
        buffer[12] = uartLinkProtoChecksum(frame);
        buffer[13] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_CORE0_STATUS == frame->type)
    {
        buffer[3] = frame->safetyState;
        buffer[4] = frame->armProgress;
        buffer[5] = frame->statusFlags;
        buffer[6] = frame->sysCtrl;
        buffer[7] = frame->buzzer;
        buffer[8] = uartLinkProtoChecksum(frame);
        buffer[9] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_MOTION == frame->type)
    {
        uartLinkFloatBytes vx, vy, wz;
        uint8_t i;
        vx.f = frame->motionVx;
        vy.f = frame->motionVy;
        wz.f = frame->motionWz;
        for (i = 0u; i < 4u; i++) buffer[3u + i] = vx.b[i];
        for (i = 0u; i < 4u; i++) buffer[7u + i] = vy.b[i];
        for (i = 0u; i < 4u; i++) buffer[11u + i] = wz.b[i];
        buffer[15] = frame->motionFlags;
        putU32Le(buffer, 16u, frame->producerBootSession);
        buffer[20] = uartLinkProtoChecksum(frame);
        buffer[21] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_CORE0_POSE == frame->type)
    {
        uartLinkFloatBytes yaw;
        uint8_t i;
        yaw.f = frame->poseOrientationRad;
        buffer[3] = frame->poseEpoch;
        buffer[4] = (uint8_t)(frame->poseXQ8 & 0xFFu);
        buffer[5] = (uint8_t)((frame->poseXQ8 >> 8) & 0xFFu);
        buffer[6] = (uint8_t)(frame->poseYQ8 & 0xFFu);
        buffer[7] = (uint8_t)((frame->poseYQ8 >> 8) & 0xFFu);
        for (i = 0u; i < 4u; i++) buffer[8u + i] = yaw.b[i];
        buffer[12] = frame->poseConfidenceQ8;
        buffer[13] = frame->poseFlags;
        buffer[14] = uartLinkProtoChecksum(frame);
        buffer[15] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_KVM_CONTROL == frame->type)
    {
        putU32Le(buffer, 3u, frame->kvmTargetSession);
        putU32Le(buffer, 7u, frame->kvmRouteSession);
        putU32Le(buffer, 11u, frame->kvmRouteEpoch);
        buffer[15] = frame->kvmTarget;
        buffer[16] = (uint8_t)frame->kvmLeaseMs;
        buffer[17] = (uint8_t)(frame->kvmLeaseMs >> 8);
        buffer[18] = uartLinkProtoChecksum(frame);
        buffer[19] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_KVM_EVENT == frame->type)
    {
        putU32Le(buffer, 3u, frame->kvmTargetSession);
        putU32Le(buffer, 7u, frame->kvmRouteSession);
        putU32Le(buffer, 11u, frame->kvmRouteEpoch);
        putU32Le(buffer, 15u, frame->kvmEventSeq);
        buffer[19] = frame->kvmTarget;
        buffer[20] = frame->kvmKeyId;
        buffer[21] = frame->kvmKeyState;
        buffer[22] = uartLinkProtoChecksum(frame);
        buffer[23] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_KVM_STATUS == frame->type)
    {
        putU32Le(buffer, 3u, frame->kvmTargetSession);
        putU32Le(buffer, 7u, frame->kvmRouteSession);
        putU32Le(buffer, 11u, frame->kvmRouteEpoch);
        putU32Le(buffer, 15u, frame->kvmEventSeq);
        buffer[19] = frame->kvmTarget;
        buffer[20] = frame->kvmActiveTarget;
        buffer[21] = frame->kvmMenuStates;
        buffer[22] = frame->kvmFlags;
        buffer[23] = frame->kvmAckResult;
        buffer[24] = (uint8_t)frame->kvmCore3AgeMs;
        buffer[25] = (uint8_t)(frame->kvmCore3AgeMs >> 8);
        buffer[26] = uartLinkProtoChecksum(frame);
        buffer[27] = UART_LINK_FRAME_TAIL;
    }
    else if ((UART_LINK_TYPE_PARAM_REQUEST == frame->type) ||
        (UART_LINK_TYPE_PARAM_RESPONSE == frame->type))
    {
        uint8_t i;
        if (frame->paramLength > UART_LINK_PARAM_DATA_BYTES)
            return UART_LINK_PROTO_STATUS_INVALID_PARAM;
        buffer[3] = frame->paramOp;
        buffer[4] = frame->paramReserved;
        buffer[5] = frame->paramTarget;
        buffer[6] = frame->paramStatus;
        putU32Le(buffer, 7u, frame->paramRequestId);
        buffer[11] = (uint8_t)frame->paramOffset;
        buffer[12] = (uint8_t)(frame->paramOffset >> 8);
        buffer[13] = frame->paramLength;
        for (i = 0u; i < UART_LINK_PARAM_DATA_BYTES; i++)
            buffer[14u + i] = (i < frame->paramLength) ? frame->paramData[i] : 0u;
        buffer[26] = uartLinkProtoChecksum(frame);
        buffer[27] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_PARAM_GLOBAL_REQUEST == frame->type)
    {
        putU32Le(buffer, 3u, frame->paramGlobalRequest.producerBootGeneration);
        putU32Le(buffer, 7u, frame->paramGlobalRequest.sequence);
        buffer[11] = frame->paramGlobalRequest.origin;
        buffer[12] = frame->paramGlobalRequest.action;
        buffer[13] = frame->paramGlobalRequest.slot;
        buffer[14] = frame->paramGlobalRequest.reserved;
        buffer[15] = uartLinkProtoChecksum(frame);
        buffer[16] = UART_LINK_FRAME_TAIL;
    }
    else if (UART_LINK_TYPE_PARAM_GLOBAL_STATE == frame->type)
    {
        putU32Le(buffer, 3u, frame->paramGlobalState.coordinatorBootGeneration);
        putU32Le(buffer, 7u, frame->paramGlobalState.sequence);
        putU32Le(buffer, 11u, frame->paramGlobalState.requestBootGeneration);
        putU32Le(buffer, 15u, frame->paramGlobalState.requestSequence);
        putU32Le(buffer, 19u, frame->paramGlobalState.transactionId);
        buffer[23] = frame->paramGlobalState.origin;
        buffer[24] = frame->paramGlobalState.action;
        buffer[25] = frame->paramGlobalState.slot;
        buffer[26] = frame->paramGlobalState.phase;
        buffer[27] = frame->paramGlobalState.target;
        buffer[28] = frame->paramGlobalState.error;
        buffer[29] = frame->paramGlobalState.readyMask;
        buffer[30] = frame->paramGlobalState.flags;
        buffer[31] = uartLinkProtoChecksum(frame);
        buffer[32] = UART_LINK_FRAME_TAIL;
    }
    else
    {
        buffer[3] = frame->value;
        buffer[4] = uartLinkProtoChecksum(frame);
        buffer[5] = UART_LINK_FRAME_TAIL;
    }

    return UART_LINK_PROTO_STATUS_OK;
}

uartLinkProtoStatusEnum uartLinkProtoInputByte(uartLinkParserStruct *parser, uint8_t data, uartLinkFrameStruct *frame)
{
    uint8_t frameLen;

    if (0 == parser || 0 == frame)
    {
        return UART_LINK_PROTO_STATUS_INVALID_PARAM;
    }

    /* 等待帧头：index==0 时只接受 HEAD，其余字节丢弃。 */
    if (0u == parser->index && UART_LINK_FRAME_HEAD != data)
    {
        return UART_LINK_PROTO_STATUS_OK;
    }

    parser->buffer[parser->index] = data;
    parser->index++;

    /* 读到 type（index==2 即第 2 字节落位后）确定期望帧长。 */
    if (2u == parser->index)
    {
        parser->expectLen = uartLinkProtoFrameLen(parser->buffer[1]);
        if (0u == parser->expectLen)
        {
            /* 未知 type：复位重新找帧头，报类型错。 */
            parser->index = 0u;
            return UART_LINK_PROTO_STATUS_TYPE_ERROR;
        }
    }

    /* expectLen 未定或未集满，继续收。 */
    if (parser->index < 2u || parser->index < parser->expectLen)
    {
        return UART_LINK_PROTO_STATUS_OK;
    }

    /* 集满一帧，解析。 */
    frameLen = parser->expectLen;
    parser->index = 0u;
    parser->expectLen = 0u;

    frame->type = parser->buffer[1];
    frame->sequence = parser->buffer[2];
    frame->value = 0u;
    frame->beaconCount = 0u;
    frame->linkFlags = 0u;
    frame->faultSource = 0u;
    frame->faultClass = 0u;
    frame->producerBootSession = 0u;
    frame->safetyState = 0u;
    frame->armProgress = 0u;
    frame->statusFlags = 0u;
    frame->sysCtrl = 0u;
    frame->buzzer = 0u;
    frame->poseEpoch = 0u;
    frame->poseXQ8 = 0u;
    frame->poseYQ8 = 0u;
    frame->poseOrientationRad = 0.0f;
    frame->poseConfidenceQ8 = 0u;
    frame->poseFlags = 0u;
    frame->motionVx = 0.0f;
    frame->motionVy = 0.0f;
    frame->motionWz = 0.0f;
    frame->motionFlags = 0u;
    frame->kvmTargetSession = 0u;
    frame->kvmRouteSession = 0u;
    frame->kvmRouteEpoch = 0u;
    frame->kvmEventSeq = 0u;
    frame->kvmLeaseMs = 0u;
    frame->kvmCore3AgeMs = 0u;
    frame->kvmTarget = UART_LINK_KVM_TARGET_CORE0;
    frame->kvmActiveTarget = UART_LINK_KVM_TARGET_CORE0;
    frame->kvmKeyId = 0u;
    frame->kvmKeyState = 0u;
    frame->kvmMenuStates = 0xFFu;
    frame->kvmFlags = 0u;
    frame->kvmAckResult = UART_LINK_KVM_ACK_NONE;
    frame->paramRequestId = 0u;
    frame->paramOffset = 0u;
    frame->paramOp = 0u;
    frame->paramReserved = 0u;
    frame->paramTarget = 0u;
    frame->paramStatus = 0u;
    frame->paramLength = 0u;
    { uint8_t i; for (i = 0u; i < UART_LINK_PARAM_DATA_BYTES; i++) frame->paramData[i] = 0u; }
    frame->paramGlobalRequest.producerBootGeneration = 0u;
    frame->paramGlobalRequest.sequence = 0u;
    frame->paramGlobalRequest.origin = 0u;
    frame->paramGlobalRequest.action = 0u;
    frame->paramGlobalRequest.slot = 0u;
    frame->paramGlobalRequest.reserved = 0u;
    frame->paramGlobalState.coordinatorBootGeneration = 0u;
    frame->paramGlobalState.sequence = 0u;
    frame->paramGlobalState.requestBootGeneration = 0u;
    frame->paramGlobalState.requestSequence = 0u;
    frame->paramGlobalState.transactionId = 0u;
    frame->paramGlobalState.origin = 0u;
    frame->paramGlobalState.action = 0u;
    frame->paramGlobalState.slot = 0u;
    frame->paramGlobalState.phase = 0u;
    frame->paramGlobalState.target = 0u;
    frame->paramGlobalState.error = 0u;
    frame->paramGlobalState.readyMask = 0u;
    frame->paramGlobalState.flags = 0u;

    if (UART_LINK_TYPE_STATUS == frame->type)
    {
        frame->beaconCount = (uint16_t)(parser->buffer[3] | ((uint16_t)parser->buffer[4] << 8));
        frame->linkFlags = parser->buffer[5];
        frame->faultSource = parser->buffer[6];
        frame->faultClass = parser->buffer[7];
        frame->producerBootSession = getU32Le(parser->buffer, 8u);
    }
    else if (UART_LINK_TYPE_CORE0_STATUS == frame->type)
    {
        frame->safetyState = parser->buffer[3];
        frame->armProgress = parser->buffer[4];
        frame->statusFlags = parser->buffer[5];
        frame->sysCtrl = parser->buffer[6];
        frame->buzzer = parser->buffer[7];
    }
    else if (UART_LINK_TYPE_MOTION == frame->type)
    {
        uartLinkFloatBytes vx, vy, wz;
        uint8_t i;
        for (i = 0u; i < 4u; i++) vx.b[i] = parser->buffer[3u + i];
        for (i = 0u; i < 4u; i++) vy.b[i] = parser->buffer[7u + i];
        for (i = 0u; i < 4u; i++) wz.b[i] = parser->buffer[11u + i];
        frame->motionVx = vx.f;
        frame->motionVy = vy.f;
        frame->motionWz = wz.f;
        frame->motionFlags = parser->buffer[15];
        frame->producerBootSession = getU32Le(parser->buffer, 16u);
    }
    else if (UART_LINK_TYPE_CORE0_POSE == frame->type)
    {
        uartLinkFloatBytes yaw;
        uint8_t i;
        frame->poseEpoch = parser->buffer[3];
        frame->poseXQ8 = (uint16_t)(parser->buffer[4] | ((uint16_t)parser->buffer[5] << 8));
        frame->poseYQ8 = (uint16_t)(parser->buffer[6] | ((uint16_t)parser->buffer[7] << 8));
        for (i = 0u; i < 4u; i++) yaw.b[i] = parser->buffer[8u + i];
        frame->poseOrientationRad = yaw.f;
        frame->poseConfidenceQ8 = parser->buffer[12];
        frame->poseFlags = parser->buffer[13];
    }
    else if (UART_LINK_TYPE_KVM_CONTROL == frame->type)
    {
        frame->kvmTargetSession = getU32Le(parser->buffer, 3u);
        frame->kvmRouteSession = getU32Le(parser->buffer, 7u);
        frame->kvmRouteEpoch = getU32Le(parser->buffer, 11u);
        frame->kvmTarget = parser->buffer[15];
        frame->kvmLeaseMs = (uint16_t)(parser->buffer[16] | ((uint16_t)parser->buffer[17] << 8));
    }
    else if (UART_LINK_TYPE_KVM_EVENT == frame->type)
    {
        frame->kvmTargetSession = getU32Le(parser->buffer, 3u);
        frame->kvmRouteSession = getU32Le(parser->buffer, 7u);
        frame->kvmRouteEpoch = getU32Le(parser->buffer, 11u);
        frame->kvmEventSeq = getU32Le(parser->buffer, 15u);
        frame->kvmTarget = parser->buffer[19];
        frame->kvmKeyId = parser->buffer[20];
        frame->kvmKeyState = parser->buffer[21];
    }
    else if (UART_LINK_TYPE_KVM_STATUS == frame->type)
    {
        frame->kvmTargetSession = getU32Le(parser->buffer, 3u);
        frame->kvmRouteSession = getU32Le(parser->buffer, 7u);
        frame->kvmRouteEpoch = getU32Le(parser->buffer, 11u);
        frame->kvmEventSeq = getU32Le(parser->buffer, 15u);
        frame->kvmTarget = parser->buffer[19];
        frame->kvmActiveTarget = parser->buffer[20];
        frame->kvmMenuStates = parser->buffer[21];
        frame->kvmFlags = parser->buffer[22];
        frame->kvmAckResult = parser->buffer[23];
        frame->kvmCore3AgeMs = (uint16_t)(parser->buffer[24] | ((uint16_t)parser->buffer[25] << 8));
    }
    else if ((UART_LINK_TYPE_PARAM_REQUEST == frame->type) ||
        (UART_LINK_TYPE_PARAM_RESPONSE == frame->type))
    {
        uint8_t i;
        frame->paramOp = parser->buffer[3];
        frame->paramReserved = parser->buffer[4];
        frame->paramTarget = parser->buffer[5];
        frame->paramStatus = parser->buffer[6];
        frame->paramRequestId = getU32Le(parser->buffer, 7u);
        frame->paramOffset = (uint16_t)(parser->buffer[11] | ((uint16_t)parser->buffer[12] << 8));
        frame->paramLength = parser->buffer[13];
        if (frame->paramLength > UART_LINK_PARAM_DATA_BYTES)
            return UART_LINK_PROTO_STATUS_INVALID_PARAM;
        for (i = 0u; i < UART_LINK_PARAM_DATA_BYTES; i++)
            frame->paramData[i] = parser->buffer[14u + i];
    }
    else if (UART_LINK_TYPE_PARAM_GLOBAL_REQUEST == frame->type)
    {
        frame->paramGlobalRequest.producerBootGeneration = getU32Le(parser->buffer, 3u);
        frame->paramGlobalRequest.sequence = getU32Le(parser->buffer, 7u);
        frame->paramGlobalRequest.origin = parser->buffer[11];
        frame->paramGlobalRequest.action = parser->buffer[12];
        frame->paramGlobalRequest.slot = parser->buffer[13];
        frame->paramGlobalRequest.reserved = parser->buffer[14];
        if (paramSyncGlobalRequestIsValid(&frame->paramGlobalRequest) == 0u)
            return UART_LINK_PROTO_STATUS_INVALID_PARAM;
    }
    else if (UART_LINK_TYPE_PARAM_GLOBAL_STATE == frame->type)
    {
        frame->paramGlobalState.coordinatorBootGeneration = getU32Le(parser->buffer, 3u);
        frame->paramGlobalState.sequence = getU32Le(parser->buffer, 7u);
        frame->paramGlobalState.requestBootGeneration = getU32Le(parser->buffer, 11u);
        frame->paramGlobalState.requestSequence = getU32Le(parser->buffer, 15u);
        frame->paramGlobalState.transactionId = getU32Le(parser->buffer, 19u);
        frame->paramGlobalState.origin = parser->buffer[23];
        frame->paramGlobalState.action = parser->buffer[24];
        frame->paramGlobalState.slot = parser->buffer[25];
        frame->paramGlobalState.phase = parser->buffer[26];
        frame->paramGlobalState.target = parser->buffer[27];
        frame->paramGlobalState.error = parser->buffer[28];
        frame->paramGlobalState.readyMask = parser->buffer[29];
        frame->paramGlobalState.flags = parser->buffer[30];
    }
    else
    {
        frame->value = parser->buffer[3];
    }

    if (uartLinkProtoChecksum(frame) != parser->buffer[frameLen - 2u])
    {
        return UART_LINK_PROTO_STATUS_CHECK_ERROR;
    }
    if (UART_LINK_FRAME_TAIL != parser->buffer[frameLen - 1u])
    {
        return UART_LINK_PROTO_STATUS_TAIL_ERROR;
    }

    return UART_LINK_PROTO_STATUS_FRAME_READY;
}
