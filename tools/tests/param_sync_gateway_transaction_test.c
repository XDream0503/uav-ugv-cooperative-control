#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define UART_0 (0u)
#define ZF_DRIVER_UART_EXTERNAL_IO
#define PARAM_SYNC_GATEWAY_HOST_TEST
#include "../../core1_cyt4bb7/project/code/comm/paramSyncGateway.c"

static uint8_t captured[PARAM_SYNC_GATEWAY_WIRE_MAX];
static uint16_t capturedLength;
static paramSyncMailboxRequest mailboxRequest;
static uint8_t mailboxRequestReady;
static paramSyncMailboxResponse mailboxResponse;
static uint8_t mailboxResponseReady;

void uart_write_buffer(int uart, const uint8_t *data, uint32_t length)
{
    (void) uart;
    assert(length <= sizeof(captured));
    memcpy(captured, data, length);
    capturedLength = (uint16_t) length;
}

uint8_t uart_query_byte(int uart, uint8_t *data)
{
    (void) uart;
    (void) data;
    return 0u;
}

uint8_t uart_query_buffer(int uart, uint8_t *data)
{
    (void) uart;
    (void) data;
    return 0u;
}

uint8_t paramSyncMailboxPublishRequest(const paramSyncMailboxRequest *request)
{
    mailboxRequest = *request;
    mailboxRequestReady = 1u;
    return 1u;
}

uint8_t paramSyncMailboxTryReadRequest(paramSyncMailboxRequest *request)
{
    if (mailboxRequestReady == 0u) return 0u;
    *request = mailboxRequest;
    return 1u;
}

uint8_t paramSyncMailboxTryReadResponse(paramSyncMailboxResponse *response)
{
    if (mailboxResponseReady == 0u) return 0u;
    *response = mailboxResponse;
    mailboxResponseReady = 0u;
    return 1u;
}

uint8_t chassisLinkSendParamRequest(const chassisParamFrame *request)
{
    (void) request;
    return 1u;
}

uint8_t chassisLinkTryReadParamResponse(chassisParamFrame *response)
{
    (void) response;
    return 0u;
}

void coreDataWriteParamGlobalState(const paramSyncGlobalState *state)
{
    assert(paramSyncGlobalStateIsValid(state) != 0u);
}

uint8_t coreDataTryReadParamGlobalRequest(paramSyncGlobalRequest *request)
{
    (void) request;
    return 0u;
}

void crossCoreLinkPublishParamGlobalState(const paramSyncGlobalState *state)
{
    (void) state;
}

uint8_t crossCoreLinkTakeParamGlobalRequest(paramSyncGlobalRequest *request)
{
    (void) request;
    return 0u;
}

uint8_t chassisLinkTryReadParamGlobalRequest(paramSyncGlobalRequest *request)
{
    (void) request;
    return 0u;
}

uint8_t chassisLinkSendParamGlobalState(const paramSyncGlobalState *state)
{
    (void) state;
    return 1u;
}

uint8_t crossCoreLinkSendParamRequest(const uartLinkFrameStruct *request)
{
    (void) request;
    return 1u;
}

uint8_t crossCoreLinkTakeParamResponse(uartLinkFrameStruct *response)
{
    (void) response;
    return 0u;
}

static paramSyncGatewayFrame responseFrame(void)
{
    paramSyncGatewayFrame decoded;
    assert(capturedLength > 1u);
    assert(captured[capturedLength - 1u] == 0u);
    assert(paramSyncGatewayDecode(captured, capturedLength - 1u, &decoded));
    return decoded;
}

static paramSyncGatewayFrame request(uint8_t type, uint8_t target,
    uint32_t session, uint32_t sequence)
{
    paramSyncGatewayFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.messageType = type;
    frame.target = target;
    frame.session = session;
    frame.sequence = sequence;
    return frame;
}

static void enterReadySession(uint32_t session)
{
    paramSyncGatewayFrame frame;
    paramSyncGatewayFrame reply;
    paramSyncGatewayInit();
    recoveryDiscoveryDone = 1u;
    paramSyncGatewayHostTargetMask = PARAM_GATEWAY_TARGET_MASK;
    frame = request(PARAM_GATEWAY_MSG_HELLO, 0xFFu, session, 1u);
    frame.payloadLength = 4u;
    putU32(frame.payload, session);
    handleFrame(&frame, 10u);
    reply = responseFrame();
    assert(reply.messageType == PARAM_GATEWAY_MSG_HELLO_ACK);
    assert(reply.payloadLength == 10u);
    assert(getU32(&reply.payload[4]) == (PARAM_GATEWAY_CAP_READ |
        PARAM_GATEWAY_CAP_LIBRARY_RUNTIME_SPLIT));
    assert(reply.payload[8u] == 1u);
    assert(reply.payload[9u] == PARAM_GATEWAY_TARGET_MASK);
}

static void testHelloRetryUsesAdvancingSequence(void)
{
    paramSyncGatewayFrame frame;
    paramSyncGatewayFrame reply;
    const uint32_t session = 0x10203040u;
    enterReadySession(session);
    frame = request(PARAM_GATEWAY_MSG_HELLO, 0xFFu, session, 2u);
    frame.payloadLength = 4u;
    putU32(frame.payload, session);
    handleFrame(&frame, 11u);
    assert(responseFrame().messageType == PARAM_GATEWAY_MSG_HELLO_ACK);
    handleFrame(&frame, 12u);
    reply = responseFrame();
    assert(reply.messageType == PARAM_GATEWAY_MSG_ERROR);
    assert(memcmp(reply.payload, "SEQUENCE", 8u) == 0);
}

static void testUnavailableHelloReportsMaskWithoutSession(void)
{
    paramSyncGatewayFrame frame;
    paramSyncGatewayFrame reply;
    const uint32_t session = 0x55667788u;
    paramSyncGatewayInit();
    recoveryDiscoveryDone = 1u;
    paramSyncGatewayHostTargetMask = 0x07u;
    frame = request(PARAM_GATEWAY_MSG_HELLO, 0xFFu, session, 1u);
    frame.payloadLength = 4u;
    putU32(frame.payload, session);
    handleFrame(&frame, 20u);
    reply = responseFrame();
    assert(reply.messageType == PARAM_GATEWAY_MSG_HELLO_ACK);
    assert(reply.payload[8u] == 0u && reply.payload[9u] == 0x07u);
    assert(activeSession == 0u);
}

static void testReadOnlyDispatchUsesFreshRequestIdentity(void)
{
    paramSyncGatewayFrame frame;
    const uint32_t session = 0xCAFED00Du;
    enterReadySession(session);
    mailboxRequestReady = 0u;
    frame = request(PARAM_GATEWAY_MSG_READ_RUNTIME_META, 1u, session, 2u);
    handleFrame(&frame, 30u);
    assert(mailboxRequestReady != 0u);
    assert(requestPending != 0u);
    assert(mailboxRequest.target == 1u);
    assert(mailboxRequest.op == PARAM_SYNC_OP_READ_RUNTIME_META);
    assert(mailboxRequest.transactionId == session);
    assert(mailboxRequest.offset == pendingMailboxSequence);

    memset(&mailboxResponse, 0, sizeof(mailboxResponse));
    mailboxResponse.producerBootGeneration = 9u;
    mailboxResponse.sequence = 1u;
    mailboxResponse.transactionId = mailboxRequest.transactionId;
    mailboxResponse.offset = mailboxRequest.offset;
    mailboxResponse.op = mailboxRequest.op;
    mailboxResponse.target = mailboxRequest.target;
    mailboxResponse.status = PARAM_SYNC_STATUS_OK;
    mailboxResponse.dataLength = 32u;
    mailboxResponse.data[0u] = 1u;
    mailboxResponseReady = 1u;
    paramSyncGatewayPoll(31u);
    assert(responseFrame().messageType == PARAM_GATEWAY_MSG_RUNTIME_META);
}

static void testInvalidPublicMutationShapeIsRejected(void)
{
    paramSyncGatewayFrame frame;
    paramSyncGatewayFrame reply;
    const uint32_t session = 0x12345678u;
    enterReadySession(session);
    frame = request(9u, 0xFFu, session, 2u);
    handleFrame(&frame, 40u);
    reply = responseFrame();
    assert(reply.messageType == PARAM_GATEWAY_MSG_ERROR);
    assert(memcmp(reply.payload, "FRAME", 5u) == 0);
}

int main(void)
{
    testHelloRetryUsesAdvancingSequence();
    testUnavailableHelloReportsMaskWithoutSession();
    testReadOnlyDispatchUsesFreshRequestIdentity();
    testInvalidPublicMutationShapeIsRejected();
    puts("param sync gateway read-only transaction tests PASS");
    return 0;
}
