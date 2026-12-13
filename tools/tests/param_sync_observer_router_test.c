#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "coreDataTransfer.h"
#include "observerLinkCore1Endpoint.h"
#include "paramSyncMailbox.h"

static paramSyncGlobalState injectedState;
static uint8_t injectedStateValid;
static observerLinkCore1EndpointStatus observerStatus[2];
static paramSyncGlobalRequest injectedRequest[2];
static uint8_t injectedRequestReady[2];
static core1ParamObserverBridgeStruct publishedBridge[2];
static uint32_t publishedBridgeCount[2];
static paramSyncGlobalState queuedState[2];
static uint32_t queuedStateCount[2];
static paramSyncMailboxResponse publishedMailboxResponse;
static uint8_t publishedMailboxResponseValid;
static paramSyncMailboxRequest injectedMailboxRequest;
static uint8_t injectedMailboxRequestReady;
static observerParamFrame queuedParamRequest[2];
static uint32_t queuedParamRequestCount[2];
static observerParamFrame injectedParamResponse[2];
static uint8_t injectedParamResponseReady[2];
static uint32_t localPlanBoot = 0x7101u;

uint32_t coreDataGetPlanBootGeneration(void)
{
    return localPlanBoot;
}

uint8_t coreDataTryReadParamGlobalState(paramSyncGlobalState *state)
{
    if (state == 0 || injectedStateValid == 0u) return 0u;
    *state = injectedState;
    return 1u;
}

void coreDataWriteParamObserverBridge(
    const core1ParamObserverBridgeStruct *bridge)
{
    uint8_t index;
    assert(coreDataParamObserverBridgeIsValid(bridge) != 0u);
    index = (uint8_t) (bridge->source - 3u);
    publishedBridge[index] = *bridge;
    publishedBridgeCount[index]++;
}

static void getStatus(uint8_t source,
    observerLinkCore1EndpointStatus *status)
{
    *status = observerStatus[source - 3u];
}

void core3LinkCore1GetStatus(observerLinkCore1EndpointStatus *status)
{
    getStatus(3u, status);
}

void core4LinkCore1GetStatus(observerLinkCore1EndpointStatus *status)
{
    getStatus(4u, status);
}

static uint8_t queueState(uint8_t source,
    const paramSyncGlobalState *state)
{
    uint8_t index = (uint8_t) (source - 3u);
    queuedState[index] = *state;
    queuedStateCount[index]++;
    return 1u;
}

uint8_t core3LinkCore1QueueParamGlobalState(
    const paramSyncGlobalState *state)
{
    return queueState(3u, state);
}

uint8_t core4LinkCore1QueueParamGlobalState(
    const paramSyncGlobalState *state)
{
    return queueState(4u, state);
}

static uint8_t takeRequest(uint8_t source, paramSyncGlobalRequest *request)
{
    uint8_t index = (uint8_t) (source - 3u);
    if (injectedRequestReady[index] == 0u) return 0u;
    *request = injectedRequest[index];
    injectedRequestReady[index] = 0u;
    return 1u;
}

uint8_t core3LinkCore1TakeParamGlobalRequest(paramSyncGlobalRequest *request)
{
    return takeRequest(3u, request);
}

uint8_t core4LinkCore1TakeParamGlobalRequest(paramSyncGlobalRequest *request)
{
    return takeRequest(4u, request);
}

uint8_t core3LinkCore1QueueParamRequest(const uint8_t *payload,
    uint16_t length)
{
    assert(observerParamDecode(payload, length, &queuedParamRequest[0]) != 0u);
    queuedParamRequestCount[0]++;
    return 1u;
}
uint8_t core4LinkCore1QueueParamRequest(const uint8_t *payload,
    uint16_t length)
{
    assert(observerParamDecode(payload, length, &queuedParamRequest[1]) != 0u);
    queuedParamRequestCount[1]++;
    return 1u;
}
static uint8_t takeParamResponse(uint8_t source, uint8_t *payload,
    uint16_t capacity, uint16_t *length)
{
    uint8_t index = (uint8_t) (source - 3u);
    uint16_t encodedLength = 0u;
    if (injectedParamResponseReady[index] == 0u) return 0u;
    assert(observerParamEncode(&injectedParamResponse[index], payload,
               &encodedLength) != 0u);
    assert(encodedLength <= capacity);
    *length = encodedLength;
    injectedParamResponseReady[index] = 0u;
    return 1u;
}
uint8_t core3LinkCore1TakeParamResponse(uint8_t *payload,
    uint16_t capacity, uint16_t *length)
{
    return takeParamResponse(3u, payload, capacity, length);
}
uint8_t core4LinkCore1TakeParamResponse(uint8_t *payload,
    uint16_t capacity, uint16_t *length)
{
    return takeParamResponse(4u, payload, capacity, length);
}
uint8_t paramSyncMailboxTryReadRequest(paramSyncMailboxRequest *request)
{
    if (request == 0 || injectedMailboxRequestReady == 0u) return 0u;
    *request = injectedMailboxRequest;
    return 1u;
}
uint8_t paramSyncMailboxPublishResponse(
    const paramSyncMailboxResponse *response)
{
    publishedMailboxResponse = *response;
    publishedMailboxResponseValid = 1u;
    return 1u;
}

#include "../../core1_cyt4bb7/project/code/comm/paramSyncObserverRouter.c"

static paramSyncGlobalState readyState(uint32_t boot, uint32_t sequence)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = boot;
    state.sequence = sequence;
    state.origin = 0xFFu;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_READY;
    state.target = 0xFFu;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_READY |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static paramSyncGlobalRequest requestFor(uint8_t source)
{
    paramSyncGlobalRequest request;
    memset(&request, 0, sizeof(request));
    request.producerBootGeneration = (uint32_t) (100u + source);
    request.sequence = 1u;
    request.origin = source;
    request.action = PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME;
    request.slot = 2u;
    return request;
}

static void setObserversReady(void)
{
    uint8_t i;
    memset(observerStatus, 0, sizeof(observerStatus));
    for (i = 0u; i < 2u; i++)
    {
        observerStatus[i].online = 1u;
        observerStatus[i].protocolCompatible = 1u;
        observerStatus[i].peerSession = (uint32_t) (31u + i);
        observerStatus[i].peerCapabilities = OBSERVER_LINK_CAP_PARAM_SYNC;
    }
}

static observerParamFrame startOrdinaryRequest(uint32_t boot,
    uint32_t sequence, uint8_t op, uint16_t dataLength, uint32_t tickMs)
{
    uint32_t before = queuedParamRequestCount[0];
    memset(&injectedMailboxRequest, 0, sizeof(injectedMailboxRequest));
    injectedMailboxRequest.producerBootGeneration = boot;
    injectedMailboxRequest.sequence = sequence;
    injectedMailboxRequest.transactionId = 0xABCD0000u | sequence;
    injectedMailboxRequest.op = op;
    injectedMailboxRequest.slot = 2u;
    injectedMailboxRequest.target = 3u;
    injectedMailboxRequest.dataLength = dataLength;
    if (dataLength != 0u)
    {
        uint16_t i;
        for (i = 0u; i < dataLength; i++)
            injectedMailboxRequest.data[i] = (uint8_t) (0x40u + i);
    }
    injectedMailboxRequestReady = 1u;
    paramSyncObserverRouterPoll(tickMs);
    assert(queuedParamRequestCount[0] == before + 1u);
    return queuedParamRequest[0];
}

static observerParamFrame deliverOrdinaryReply(
    const observerParamFrame *reply, uint32_t tickMs, uint8_t expectNext)
{
    uint32_t before = queuedParamRequestCount[0];
    injectedParamResponse[0] = *reply;
    injectedParamResponseReady[0] = 1u;
    paramSyncObserverRouterPoll(tickMs);
    assert(queuedParamRequestCount[0] == before + expectNext);
    return queuedParamRequest[0];
}

static void completeOrdinaryNoData(observerParamFrame begin,
    uint32_t tickMs)
{
    observerParamFrame reply = begin;
    observerParamFrame poll;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    reply.length = 0u;
    poll = deliverOrdinaryReply(&reply, tickMs, 1u);
    assert(poll.op == OBSERVER_PARAM_OP_POLL);
    reply = poll;
    reply.op = g_request.op;
    reply.status = PARAM_SYNC_STATUS_OK;
    reply.totalLength = 0u;
    reply.length = 0u;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, tickMs + 1u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_OK);
}

static void testOrdinaryTransactionIdentityAndReplyValidation(void)
{
    observerParamFrame begin;
    observerParamFrame reply;
    observerParamFrame data;
    observerParamFrame poll;
    uint32_t firstWireTransaction;

    injectedStateValid = 0u;
    memset(queuedParamRequestCount, 0, sizeof(queuedParamRequestCount));
    memset(injectedParamResponseReady, 0, sizeof(injectedParamResponseReady));
    paramSyncObserverRouterInit();

    begin = startOrdinaryRequest(0xA001u, 1u, PARAM_SYNC_OP_QUERY, 0u, 10u);
    firstWireTransaction = begin.transactionId;
    assert(firstWireTransaction != 0u && firstWireTransaction != 0xFFFFFFFFu);
    completeOrdinaryNoData(begin, 11u);

    begin = startOrdinaryRequest(0xA002u, 1u, PARAM_SYNC_OP_QUERY, 0u, 20u);
    assert(begin.transactionId != firstWireTransaction);
    completeOrdinaryNoData(begin, 21u);

    begin = startOrdinaryRequest(0xA002u, 2u, PARAM_SYNC_OP_QUERY, 0u, 30u);
    reply = begin;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    reply.target ^= 1u;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, 31u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_INVALID);

    begin = startOrdinaryRequest(0xA002u, 3u,
        PARAM_SYNC_OP_PREPARE_CHUNK, 3u, 40u);
    reply = begin;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    data = deliverOrdinaryReply(&reply, 41u, 1u);
    assert(data.op == PARAM_SYNC_OP_PREPARE_CHUNK && data.length == 3u);
    reply = data;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    reply.length = 1u;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, 42u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_INVALID);

    begin = startOrdinaryRequest(0xA002u, 4u, PARAM_SYNC_OP_QUERY, 0u, 50u);
    reply = begin;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    poll = deliverOrdinaryReply(&reply, 51u, 1u);
    reply = poll;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    reply.totalLength = 1u;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, 52u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_INVALID);

    begin = startOrdinaryRequest(0xA002u, 5u,
        PARAM_SYNC_OP_PREPARE_CHUNK, 3u, 60u);
    reply = begin;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    data = deliverOrdinaryReply(&reply, 61u, 1u);
    reply = data;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    reply.length = 0u;
    poll = deliverOrdinaryReply(&reply, 62u, 1u);
    reply = poll;
    reply.op = PARAM_SYNC_OP_PREPARE_CHUNK;
    reply.status = PARAM_SYNC_STATUS_OK;
    reply.totalLength = 3u;
    reply.length = 3u;
    reply.data[0] = 7u;
    reply.data[1] = 8u;
    reply.data[2] = 9u;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, 63u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_OK);
    assert(publishedMailboxResponse.dataLength == 3u);
    assert(memcmp(publishedMailboxResponse.data, reply.data, 3u) == 0);

    begin = startOrdinaryRequest(0xA002u, 6u,
        PARAM_SYNC_OP_READ_CHUNK, 0u, 70u);
    reply = begin;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    poll = deliverOrdinaryReply(&reply, 71u, 1u);
    reply = poll;
    reply.op = PARAM_SYNC_OP_READ_CHUNK;
    reply.status = PARAM_SYNC_STATUS_OK | OBSERVER_PARAM_TRANSPORT_MORE;
    reply.totalLength = (uint16_t) (OBSERVER_PARAM_DATA_BYTES + 1u);
    reply.payloadCrc32 = 0x11223344u;
    reply.length = OBSERVER_PARAM_DATA_BYTES;
    memset(reply.data, 0x5Au, reply.length);
    poll = deliverOrdinaryReply(&reply, 72u, 1u);
    reply = poll;
    reply.op = PARAM_SYNC_OP_READ_CHUNK;
    reply.status = PARAM_SYNC_STATUS_OK;
    reply.totalLength = (uint16_t) (OBSERVER_PARAM_DATA_BYTES + 2u);
    reply.payloadCrc32 = 0x11223344u;
    reply.length = 2u;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, 73u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_INVALID);

    begin = startOrdinaryRequest(0xA002u, 7u,
        PARAM_SYNC_OP_READ_CHUNK, 0u, 80u);
    reply = begin;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    poll = deliverOrdinaryReply(&reply, 81u, 1u);
    reply = poll;
    reply.op = PARAM_SYNC_OP_READ_CHUNK;
    reply.status = PARAM_SYNC_STATUS_OK | OBSERVER_PARAM_TRANSPORT_MORE;
    reply.totalLength = (uint16_t) (OBSERVER_PARAM_DATA_BYTES + 1u);
    reply.payloadCrc32 = 0x55667788u;
    reply.length = OBSERVER_PARAM_DATA_BYTES;
    memset(reply.data, 0xA5u, reply.length);
    poll = deliverOrdinaryReply(&reply, 82u, 1u);
    reply = poll;
    reply.op = PARAM_SYNC_OP_READ_CHUNK;
    reply.status = PARAM_SYNC_STATUS_OK;
    reply.totalLength = (uint16_t) (OBSERVER_PARAM_DATA_BYTES + 1u);
    reply.payloadCrc32 = 0x55667789u;
    reply.length = 1u;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, 83u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_INVALID);

    begin = startOrdinaryRequest(0xA002u, 8u,
        PARAM_SYNC_OP_READ_CHUNK, 0u, 90u);
    reply = begin;
    reply.status = PARAM_SYNC_STATUS_PENDING;
    poll = deliverOrdinaryReply(&reply, 91u, 1u);
    reply = poll;
    reply.op = PARAM_SYNC_OP_READ_CHUNK;
    reply.status = PARAM_SYNC_STATUS_OK;
    reply.totalLength = 1u;
    reply.payloadCrc32 = 0xCAFEBABEu;
    reply.length = 1u;
    reply.data[0] = 0x3Cu;
    publishedMailboxResponseValid = 0u;
    (void) deliverOrdinaryReply(&reply, 92u, 0u);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.status == PARAM_SYNC_STATUS_OK);
    assert(publishedMailboxResponse.payloadCrc32 == 0xCAFEBABEu);
    assert(publishedMailboxResponse.dataLength == 1u &&
           publishedMailboxResponse.data[0] == 0x3Cu);
}

static void testOrdinaryRetainedRequestFence(void)
{
    observerParamFrame begin;
    uint32_t before;

    begin = startOrdinaryRequest(0xA100u, 11u,
        PARAM_SYNC_OP_QUERY, 0u, 100u);
    completeOrdinaryNoData(begin, 101u);
    before = queuedParamRequestCount[0];

    /* init看到保留邮箱旧请求时只建立基线。 */
    paramSyncObserverRouterInit();
    paramSyncObserverRouterPoll(110u);
    assert(queuedParamRequestCount[0] == before);

    injectedMailboxRequest.sequence = 10u;
    paramSyncObserverRouterPoll(111u);
    assert(queuedParamRequestCount[0] == before);

    injectedMailboxRequest.sequence = 12u;
    injectedMailboxRequest.transactionId++;
    paramSyncObserverRouterPoll(112u);
    assert(queuedParamRequestCount[0] == before + 1u);
}

int main(void)
{
    uint8_t i;
    uint32_t firstRouterBoot;
    setObserversReady();
    testOrdinaryTransactionIdentityAndReplyValidation();
    testOrdinaryRetainedRequestFence();
    memset(publishedBridge, 0, sizeof(publishedBridge));
    memset(publishedBridgeCount, 0, sizeof(publishedBridgeCount));
    memset(queuedState, 0, sizeof(queuedState));
    memset(queuedStateCount, 0, sizeof(queuedStateCount));
    paramSyncObserverRouterInit();
    assert(publishedBridgeCount[0] == 1u &&
        publishedBridgeCount[1] == 1u);
    assert(publishedBridge[0].flags == 0u &&
        publishedBridge[1].flags == 0u);

    injectedState = readyState(0xC101u, 1u);
    injectedStateValid = 1u;
    paramSyncObserverRouterPoll(10u);
    assert((publishedBridge[0].flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) == 0u); /* 首帧只建baseline。 */

    injectedState = readyState(0xC101u, 2u);
    paramSyncObserverRouterPoll(60u);
    assert(queuedStateCount[0] != 0u && queuedStateCount[1] != 0u);
    assert((publishedBridge[0].flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) != 0u);
    assert((publishedBridge[1].flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) != 0u);

    injectedRequest[0] = requestFor(3u);
    injectedRequest[1] = requestFor(4u);
    injectedRequestReady[0] = injectedRequestReady[1] = 1u;
    paramSyncObserverRouterPoll(70u);
    for (i = 0u; i < 2u; i++)
    {
        assert((publishedBridge[i].flags &
            CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID) != 0u);
        assert(publishedBridge[i].request.origin == (uint8_t) (i + 3u));
    }

    injectedState = readyState(0xC101u, 3u);
    injectedState.requestBootGeneration = injectedRequest[0].producerBootGeneration;
    injectedState.requestSequence = injectedRequest[0].sequence;
    injectedState.transactionId = 0x3333u;
    injectedState.origin = 3u;
    injectedState.action = injectedRequest[0].action;
    injectedState.slot = injectedRequest[0].slot;
    injectedState.phase = PARAM_SYNC_GLOBAL_PHASE_LOCKING;
    injectedState.target = 0u;
    injectedState.flags = PARAM_SYNC_GLOBAL_FLAG_BUSY;
    assert(paramSyncGlobalStateIsValid(&injectedState) != 0u);
    paramSyncObserverRouterPoll(80u);
    assert((publishedBridge[0].flags &
        CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID) == 0u);
    assert((publishedBridge[1].flags &
        CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID) == 0u);

    paramSyncObserverRouterPoll(380u);
    assert((publishedBridge[0].flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) == 0u);
    injectedState = readyState(0xC101u, 4u);
    paramSyncObserverRouterPoll(390u);
    assert((publishedBridge[0].flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) != 0u);

    injectedState = readyState(0xC102u, 1u);
    paramSyncObserverRouterPoll(400u);
    assert((publishedBridge[0].flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) == 0u);
    injectedState = readyState(0xC102u, 2u);
    paramSyncObserverRouterPoll(450u);
    assert((publishedBridge[0].flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) != 0u);

    memset(&g_request, 0, sizeof(g_request));
    g_request.target = 3u;
    g_request.op = PARAM_SYNC_OP_QUERY;
    g_request.sequence = 9u;
    publishedMailboxResponseValid = 0u;
    publish(PARAM_SYNC_STATUS_FAILED);
    assert(publishedMailboxResponseValid != 0u);
    firstRouterBoot = publishedMailboxResponse.producerBootGeneration;
    assert(firstRouterBoot == localPlanBoot);
    localPlanBoot++;
    paramSyncObserverRouterInit();
    publishedMailboxResponseValid = 0u;
    g_request.target = 3u;
    g_request.op = PARAM_SYNC_OP_QUERY;
    g_request.sequence = 10u;
    publish(PARAM_SYNC_STATUS_FAILED);
    assert(publishedMailboxResponseValid != 0u);
    assert(publishedMailboxResponse.producerBootGeneration == localPlanBoot);
    assert(publishedMailboxResponse.producerBootGeneration != firstRouterBoot);
    return 0;
}
