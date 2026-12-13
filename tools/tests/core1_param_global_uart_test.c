#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "uartLinkProto.h"

static uartLinkProtoStatusEnum decode(const uint8_t *wire, uint8_t length,
    uartLinkFrameStruct *frame)
{
    uartLinkParserStruct parser;
    uartLinkProtoStatusEnum status = UART_LINK_PROTO_STATUS_OK;
    uint8_t i;
    uartLinkProtoInit(&parser);
    memset(frame, 0, sizeof(*frame));
    for (i = 0u; i < length; i++)
        status = uartLinkProtoInputByte(&parser, wire[i], frame);
    return status;
}

static void testGlobalRequest(void)
{
    uartLinkFrameStruct input;
    uartLinkFrameStruct output;
    uint8_t wire[UART_LINK_FRAME_LENGTH_MAX];
    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_PARAM_GLOBAL_REQUEST;
    input.sequence = 0x5Au;
    input.paramGlobalRequest.producerBootGeneration = 0x12345678u;
    input.paramGlobalRequest.sequence = 0x87654321u;
    input.paramGlobalRequest.origin = 3u;
    input.paramGlobalRequest.action = PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY;
    input.paramGlobalRequest.slot = 5u;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) ==
        UART_LINK_PROTO_STATUS_OK);
    assert(decode(wire, UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_REQUEST, &output) ==
        UART_LINK_PROTO_STATUS_FRAME_READY);
    assert(output.sequence == input.sequence);
    assert(memcmp(&output.paramGlobalRequest, &input.paramGlobalRequest,
        sizeof(input.paramGlobalRequest)) == 0);

    wire[13] = 0u;
    assert(decode(wire, UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_REQUEST, &output) ==
        UART_LINK_PROTO_STATUS_INVALID_PARAM);
}

static void testGlobalState(void)
{
    uartLinkFrameStruct input;
    uartLinkFrameStruct output;
    uint8_t wire[UART_LINK_FRAME_LENGTH_MAX];
    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_PARAM_GLOBAL_STATE;
    input.sequence = 0xA5u;
    input.paramGlobalState.coordinatorBootGeneration = 11u;
    input.paramGlobalState.sequence = 12u;
    input.paramGlobalState.requestBootGeneration = 21u;
    input.paramGlobalState.requestSequence = 22u;
    input.paramGlobalState.transactionId = 23u;
    input.paramGlobalState.origin = 4u;
    input.paramGlobalState.action = PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME;
    input.paramGlobalState.slot = 2u;
    input.paramGlobalState.phase = PARAM_SYNC_GLOBAL_PHASE_COMMITTING;
    input.paramGlobalState.target = 3u;
    input.paramGlobalState.error = PARAM_SYNC_GLOBAL_ERROR_NONE;
    input.paramGlobalState.readyMask = 0x1Fu;
    input.paramGlobalState.flags = PARAM_SYNC_GLOBAL_FLAG_BUSY;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) ==
        UART_LINK_PROTO_STATUS_OK);
    assert(decode(wire, UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_STATE, &output) ==
        UART_LINK_PROTO_STATUS_FRAME_READY);
    assert(output.sequence == input.sequence);
    assert(memcmp(&output.paramGlobalState, &input.paramGlobalState,
        sizeof(input.paramGlobalState)) == 0);

    wire[29] ^= 0x01u;
    assert(decode(wire, UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_STATE, &output) ==
        UART_LINK_PROTO_STATUS_CHECK_ERROR);
}

static void testNormalParamIdentityUnchanged(void)
{
    uartLinkFrameStruct input;
    uartLinkFrameStruct output;
    uint8_t wire[UART_LINK_FRAME_LENGTH_MAX];
    memset(&input, 0, sizeof(input));
    input.type = UART_LINK_TYPE_PARAM_REQUEST;
    input.sequence = 7u;
    input.paramOp = 2u;
    input.paramReserved = 0xA6u;
    input.paramTarget = 4u;
    input.paramRequestId = 0xCAFEBABEu;
    assert(uartLinkProtoEncode(&input, wire, sizeof(wire)) ==
        UART_LINK_PROTO_STATUS_OK);
    assert(decode(wire, UART_LINK_FRAME_LENGTH_PARAM, &output) ==
        UART_LINK_PROTO_STATUS_FRAME_READY);
    assert(output.paramRequestId == input.paramRequestId);
    assert(output.paramReserved == input.paramReserved);
}

int main(void)
{
    testGlobalRequest();
    testGlobalState();
    testNormalParamIdentityUnchanged();
    puts("core1_param_global_uart_test: PASS");
    return 0;
}
