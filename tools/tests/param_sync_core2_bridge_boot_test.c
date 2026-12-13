
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CY_CORE_CM7_1 (1)
#include "../../core2_cyt4bb7/project/code/comm/chassisLink.c"

static paramSyncMailboxRequest capturedRequest;
static uint8_t publishCount;
static paramSyncMailboxResponse fakeResponse;
static uint8_t fakeResponseValid;
static chassisParamFrame lastWireResponse;
static uint8_t lastWireResponseValid;

void thvd1450Init(void)
{
}

void thvd1450Poll(void)
{
}

thvd1450StatusEnum thvd1450ReadFrame(thvd1450FrameStruct *frame)
{
    (void) frame;
    return THVD1450_STATUS_NO_FRAME;
}

thvd1450StatusEnum thvd1450SendBytes(const uint8_t *payload, uint8_t length)
{
    if (chassisParamDecode(payload, length,
            CHASSIS_LINK_MSG_PARAM_RESPONSE, &lastWireResponse) != 0u)
        lastWireResponseValid = 1u;
    return THVD1450_STATUS_OK;
}

uint8_t paramSyncMailboxPublishRequest(
    const paramSyncMailboxRequest *request)
{
    capturedRequest = *request;
    publishCount++;
    return 1u;
}

uint8_t paramSyncMailboxTryReadRequest(paramSyncMailboxRequest *request)
{
    if (publishCount == 0u) return 0u;
    *request = capturedRequest;
    return 1u;
}

uint8_t paramSyncMailboxTryReadResponse(paramSyncMailboxResponse *response)
{
    if (fakeResponseValid == 0u) return 0u;
    *response = fakeResponse;
    return 1u;
}

static void resetRetainedPair(uint32_t retained, uint32_t inverse)
{
    core2ParamBridgeBootRetained = retained;
    core2ParamBridgeBootInverseRetained = inverse;
    memset(&capturedRequest, 0, sizeof(capturedRequest));
    memset(&fakeResponse, 0, sizeof(fakeResponse));
    publishCount = 0u;
    fakeResponseValid = 0u;
    lastWireResponseValid = 0u;
}

static void testInitAdvancesAndPublishesRetainedGeneration(void)
{
    resetRetainedPair(0u, 0u);
    chassisLinkInit();
    assert(paramBridgeBootGeneration == 1u);
    assert(core2ParamBridgeBootRetained == 1u);
    assert(core2ParamBridgeBootInverseRetained == ~1u);
    paramExpectedBytes = 7u;
    assert(chassisLinkPublishParamAssembly() != 0u);
    assert(publishCount == 1u);
    assert(capturedRequest.producerBootGeneration == 1u);
    assert(capturedRequest.sequence == 1u);
    assert(capturedRequest.transactionId == 1u);
    assert(capturedRequest.offset == 1u);

    chassisLinkInit();
    assert(paramBridgeBootGeneration == 2u);
    assert(core2ParamBridgeBootRetained == 2u);
    assert(core2ParamBridgeBootInverseRetained == ~2u);
    paramExpectedBytes = 9u;
    assert(chassisLinkPublishParamAssembly() != 0u);
    assert(capturedRequest.producerBootGeneration == 2u);
    assert(capturedRequest.sequence == 2u);
    assert(capturedRequest.transactionId == 2u);
    assert(capturedRequest.offset == 2u);
}

static void testCorruptRetainedPairRestartsAtOne(void)
{
    resetRetainedPair(99u, 0u);
    chassisLinkInit();
    assert(paramBridgeBootGeneration == 1u);
    assert(core2ParamBridgeBootRetained == 1u);
    assert(core2ParamBridgeBootInverseRetained == ~1u);
}

static void testParamTransportExpiresAndLinkLossClearsIt(void)
{
    uint32_t i;
    chassisLinkInit();
    paramWireRequest = 0x12345678u;
    paramAssemblyActive = 1u;
    paramCachedResponseValid = 1u;
    paramQuietMs = 0u;
    linkCommandAgeMs = 0u;
    for (i = 0u; i < CHASSIS_LINK_PARAM_TRANSPORT_TIMEOUT_MS; i++)
        chassisLinkTickMs();
    assert(paramWireRequest != 0u);
    chassisLinkPoll();
    assert(paramWireRequest == 0u);
    assert(paramAssemblyActive == 0u);
    assert(paramCachedResponseValid == 0u);

    paramWireRequest = 0x89ABCDEFu;
    paramAssemblyActive = 1u;
    paramCachedResponseValid = 1u;
    paramQuietMs = 0u;
    linkCommandAgeMs = CHASSIS_LINK_CMD_TIMEOUT_MS;
    chassisLinkPoll();
    assert(paramWireRequest == 0u);
    assert(paramAssemblyActive == 0u);
    assert(paramCachedResponseValid == 0u);
}

static void handleWire(const chassisParamFrame *wire)
{
    thvd1450FrameStruct frame;
    memset(&frame, 0, sizeof(frame));
    assert(chassisParamEncode(CHASSIS_LINK_MSG_PARAM_REQUEST, wire,
        frame.payload) != 0u);
    frame.length = CHASSIS_PARAM_FRAME_BYTES;
    chassisLinkHandleParamRequest(&frame);
}

static void testStaleMailboxResponseCannotReplayAfterBridgeRestart(void)
{
    chassisParamFrame wire;
    resetRetainedPair(0u, 0u);
    capturedRequest.producerBootGeneration = 41u;
    capturedRequest.sequence = 9u;
    publishCount = 1u;
    fakeResponse.producerBootGeneration = 99u;
    fakeResponse.sequence = 5u;
    fakeResponse.transactionId = 1u;
    fakeResponse.offset = 10u;
    fakeResponse.op = PARAM_SYNC_OP_READ_META;
    fakeResponse.slot = 0u;
    fakeResponse.target = 2u;
    fakeResponse.status = PARAM_SYNC_STATUS_OK;
    fakeResponseValid = 1u;

    chassisLinkInit();
    assert(paramBridgeBootGeneration == 42u);
    assert(paramRequestSequence == 9u);
    assert(paramOwnerBootGeneration == 99u);
    assert(paramOwnerResponseSequence == 5u);
    linkCommandAgeMs = 0u;
    linkCommand.cmd = CHASSIS_LINK_CMD_ESTOP;
    linkCommand.vx = linkCommand.vy = linkCommand.wz = 0.0f;

    memset(&wire, 0, sizeof(wire));
    wire.requestId = 1u;
    wire.offset = 0u;
    wire.op = PARAM_SYNC_OP_READ_META;
    wire.target = 2u;
    wire.status = CHASSIS_PARAM_TRANSPORT_BEGIN;
    handleWire(&wire);
    assert(publishCount == 2u);
    assert(capturedRequest.producerBootGeneration == 42u);
    assert(capturedRequest.sequence == 10u);
    assert(capturedRequest.transactionId == 10u);
    assert(capturedRequest.offset == 10u);

    wire.op = CHASSIS_PARAM_OP_POLL;
    wire.status = 0u;
    wire.offset = 0u;
    handleWire(&wire);
    assert(paramCachedResponseValid == 0u);

    fakeResponse.sequence = 6u;
    fakeResponse.transactionId = capturedRequest.transactionId;
    fakeResponse.offset = capturedRequest.offset;
    handleWire(&wire);
    assert(paramCachedResponseValid != 0u);
    assert(paramOwnerResponseSequence == 6u);

    lastWireResponseValid = 0u;
    wire.requestId = 2u;
    handleWire(&wire);
    assert(lastWireResponseValid != 0u);
    assert(lastWireResponse.requestId == 2u);
    assert((lastWireResponse.status & CHASSIS_PARAM_STATUS_MASK) ==
        PARAM_SYNC_STATUS_REJECTED);
}

int main(void)
{
    testInitAdvancesAndPublishesRetainedGeneration();
    testCorruptRetainedPairRestartsAtOne();
    testParamTransportExpiresAndLinkLossClearsIt();
    testStaleMailboxResponseCannotReplayAfterBridgeRestart();
    puts("Core2 parameter bridge boot generation tests PASS");
    return 0;
}
