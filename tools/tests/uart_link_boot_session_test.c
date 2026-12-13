#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "uartLinkProto.h"

static uartLinkFrameStruct decode(const uint8_t *wire, uint8_t length)
{
    uartLinkParserStruct parser;
    uartLinkFrameStruct frame;
    uint8_t i;
    uartLinkProtoInit(&parser);
    memset(&frame, 0, sizeof(frame));
    for (i = 0u; i < length; ++i)
    {
        uartLinkProtoStatusEnum status = uartLinkProtoInputByte(&parser, wire[i], &frame);
        if (i + 1u == length) assert(status == UART_LINK_PROTO_STATUS_FRAME_READY);
    }
    return frame;
}

static void assertChecksumRejected(const uint8_t *wire, uint8_t length)
{
    uartLinkParserStruct parser;
    uartLinkFrameStruct frame;
    uint8_t i;
    uint8_t rejected = 0u;
    uartLinkProtoInit(&parser);
    memset(&frame, 0, sizeof(frame));
    for (i = 0u; i < length; ++i)
    {
        uartLinkProtoStatusEnum status = uartLinkProtoInputByte(&parser,
            wire[i], &frame);
        if (status == UART_LINK_PROTO_STATUS_CHECK_ERROR) rejected = 1u;
    }
    assert(rejected != 0u);
}

int main(void)
{
    uartLinkFrameStruct input;
    uartLinkFrameStruct output;
    uint8_t wire[UART_LINK_FRAME_LENGTH_MAX];

    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_STATUS;
    input.sequence = 0xFEu;
    input.beaconCount = 7u;
    input.linkFlags = UART_LINK_STATUS_FLAG_REQUIRED_VISION_FAULT;
    input.faultSource = 4u;
    input.faultClass = 2u;
    input.producerBootSession = 0x12345678u;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) == UART_LINK_PROTO_STATUS_OK);
    output = decode(wire, UART_LINK_FRAME_LENGTH_STATUS);
    assert(output.producerBootSession == input.producerBootSession);
    assert(output.faultSource == input.faultSource && output.faultClass == input.faultClass);

    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_MOTION;
    input.sequence = 1u;
    input.motionVx = 1.25f;
    input.motionVy = -2.5f;
    input.motionWz = 0.75f;
    input.producerBootSession = 0xA5C33C5Au;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) == UART_LINK_PROTO_STATUS_OK);
    output = decode(wire, UART_LINK_FRAME_LENGTH_MOTION);
    assert(output.producerBootSession == input.producerBootSession);
    assert(output.motionVx == input.motionVx && output.motionVy == input.motionVy &&
        output.motionWz == input.motionWz);

    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_CORE0_POSE;
    input.sequence = 0xA5u;
    input.poseEpoch = 7u;
    input.poseXQ8 = 80u * 256u;
    input.poseYQ8 = 60u * 256u;
    input.poseOrientationRad = -0.35f;
    input.poseConfidenceQ8 = 201u;
    input.poseFlags = UART_LINK_POSE_FLAG_TRACK_LOCKED |
        UART_LINK_POSE_FLAG_POSITION_NUMERIC_VALID |
        UART_LINK_POSE_FLAG_POSITION_FRESH |
        UART_LINK_POSE_FLAG_HEADING_FRESH;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) == UART_LINK_PROTO_STATUS_OK);
    output = decode(wire, UART_LINK_FRAME_LENGTH_C0POSE);
    assert(output.sequence == input.sequence && output.poseEpoch == input.poseEpoch);
    assert(output.poseXQ8 == input.poseXQ8 && output.poseYQ8 == input.poseYQ8);
    assert(output.poseOrientationRad == input.poseOrientationRad);
    assert(output.poseConfidenceQ8 == input.poseConfidenceQ8);
    assert(output.poseFlags == input.poseFlags);
    wire[13] ^= UART_LINK_POSE_FLAG_HEADING_FRESH;
    assertChecksumRejected(wire, UART_LINK_FRAME_LENGTH_C0POSE);

    /* 普通参数帧继续使用线路requestId/reserved，不复用邮箱事务身份。 */
    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_PARAM_REQUEST;
    input.sequence = 3u;
    input.paramRequestId = 0x89ABCDEFu;
    input.paramOffset = 17u;
    input.paramOp = 2u;
    input.paramReserved = 0u;
    input.paramTarget = 0u;
    input.paramLength = 2u;
    input.paramData[0] = 4u;
    input.paramData[1] = 5u;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) == UART_LINK_PROTO_STATUS_OK);
    output = decode(wire, UART_LINK_FRAME_LENGTH_PARAM);
    assert(output.paramRequestId == input.paramRequestId);
    assert(output.paramReserved == 0u && output.paramOffset == input.paramOffset);

    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_PARAM_GLOBAL_REQUEST;
    input.sequence = 4u;
    input.paramGlobalRequest.producerBootGeneration = 0x10203040u;
    input.paramGlobalRequest.sequence = 9u;
    input.paramGlobalRequest.origin = 0u;
    input.paramGlobalRequest.action = PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME;
    input.paramGlobalRequest.slot = 5u;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) == UART_LINK_PROTO_STATUS_OK);
    output = decode(wire, UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_REQUEST);
    assert(memcmp(&output.paramGlobalRequest, &input.paramGlobalRequest,
        sizeof(input.paramGlobalRequest)) == 0);

    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_PARAM_GLOBAL_STATE;
    input.sequence = 5u;
    input.paramGlobalState.coordinatorBootGeneration = 0x55667788u;
    input.paramGlobalState.sequence = 11u;
    input.paramGlobalState.requestBootGeneration = 0x10203040u;
    input.paramGlobalState.requestSequence = 9u;
    input.paramGlobalState.transactionId = 0x11223344u;
    input.paramGlobalState.origin = 0u;
    input.paramGlobalState.action = PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME;
    input.paramGlobalState.slot = 5u;
    input.paramGlobalState.phase = PARAM_SYNC_GLOBAL_PHASE_REQUESTED;
    input.paramGlobalState.target = 0u;
    input.paramGlobalState.flags = PARAM_SYNC_GLOBAL_FLAG_BUSY;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) == UART_LINK_PROTO_STATUS_OK);
    output = decode(wire, UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_STATE);
    assert(memcmp(&output.paramGlobalState, &input.paramGlobalState,
        sizeof(input.paramGlobalState)) == 0);

    assert(uartLinkRxSessionClassify(1u, 9u, 0u) ==
        UART_LINK_RX_SESSION_REJECT);
    assert(uartLinkRxSessionClassify(0u, 9u, 9u) ==
        UART_LINK_RX_SESSION_ACCEPT);
    assert(uartLinkRxSessionClassify(0u, 9u, 10u) ==
        UART_LINK_RX_SESSION_REJECT);
    assert(uartLinkRxSessionClassify(1u, 9u, 1u) ==
        UART_LINK_RX_SESSION_REBIND);
    assert(uartLinkRxSessionClassify(1u, 9u, 9u) ==
        UART_LINK_RX_SESSION_REBIND);

    puts("uart_link_boot_session_test: PASS");
    return 0;
}
