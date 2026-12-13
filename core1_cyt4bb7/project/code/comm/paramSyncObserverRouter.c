#include "paramSyncObserverRouter.h"

#include <string.h>

#include "core3LinkCore1.h"
#include "core4LinkCore1.h"
#include "coreDataTransfer.h"
#include "paramSyncMailbox.h"

#define OBSERVER_ROUTER_TIMEOUT_MS (800u)
#define OBSERVER_GLOBAL_BRIDGE_HEARTBEAT_MS (50u)
#define OBSERVER_GLOBAL_STATE_FRESH_MS (300u)

typedef enum
{
    ROUTER_IDLE = 0u,
    ROUTER_WAIT_BEGIN,
    ROUTER_WAIT_DATA,
    ROUTER_WAIT_POLL
} observerRouterState;

static observerRouterState g_state;
static paramSyncMailboxRequest g_request;
static observerParamFrame g_wire;
static uint8_t g_responseData[PARAM_SYNC_MAILBOX_DATA_MAX];
static uint16_t g_requestOffset, g_responseLength, g_responseExpectedLength;
static uint32_t g_deadlineMs, g_lastBoot, g_lastSequence, g_responseSequence;
static uint32_t g_routerBootGeneration, g_requestPeerSession;
static uint32_t g_wireTransactionSequence, g_wireTransactionId;
static uint32_t g_responsePayloadCrc32;
static uint8_t g_sendPending, g_responseIdentityPrimed;

typedef struct
{
    paramSyncGlobalRequest request;
    uint32_t requestCoordinatorBoot;
    uint32_t peerSession;
    uint32_t queuedStateBoot;
    uint32_t queuedStateSequence;
    uint32_t bridgeSequence;
    uint32_t bridgeLastPublishMs;
    uint8_t source;
    uint8_t ready;
    uint8_t requestPending;
    uint8_t bridgeDirty;
} observerGlobalRoute;

static observerGlobalRoute g_globalRoutes[2];
static paramSyncGlobalState g_latestGlobalState;
static uint8_t g_latestGlobalStateValid;
static uint8_t g_latestGlobalStatePrimed;
static uint32_t g_latestGlobalStateLastAdvanceMs;

static void getObserverStatus(uint8_t source,
    observerLinkCore1EndpointStatus *status)
{
    if (source == 3u) core3LinkCore1GetStatus(status);
    else core4LinkCore1GetStatus(status);
}

static uint8_t queueGlobalState(uint8_t source,
    const paramSyncGlobalState *state)
{
    return (source == 3u) ?
        core3LinkCore1QueueParamGlobalState(state) :
        core4LinkCore1QueueParamGlobalState(state);
}

static uint8_t takeGlobalRequest(uint8_t source,
    paramSyncGlobalRequest *request)
{
    return (source == 3u) ?
        core3LinkCore1TakeParamGlobalRequest(request) :
        core4LinkCore1TakeParamGlobalRequest(request);
}

static uint8_t sequenceNewer(uint32_t value, uint32_t previous)
{
    return (uint8_t) ((int32_t) (value - previous) > 0);
}

static uint8_t observerReady(
    const observerLinkCore1EndpointStatus *status)
{
    return (uint8_t) (status->online != 0u &&
        status->protocolCompatible != 0u && status->peerSession != 0u &&
        (status->peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) != 0u);
}

static void clearGlobalRequest(observerGlobalRoute *route)
{
    if (route->requestPending != 0u)
    {
        memset(&route->request, 0, sizeof(route->request));
        route->requestCoordinatorBoot = 0u;
        route->requestPending = 0u;
        route->bridgeDirty = 1u;
    }
}

static void publishGlobalBridge(observerGlobalRoute *route,
    uint32_t tickMs, uint8_t force)
{
    core1ParamObserverBridgeStruct bridge;
    if (force == 0u && route->bridgeDirty == 0u &&
        (uint32_t) (tickMs - route->bridgeLastPublishMs) <
            OBSERVER_GLOBAL_BRIDGE_HEARTBEAT_MS) return;
    memset(&bridge, 0, sizeof(bridge));
    route->bridgeSequence++;
    if (route->bridgeSequence == 0u) route->bridgeSequence = 1u;
    bridge.magic = CORE1_PARAM_OBSERVER_MAGIC;
    bridge.producerBootGeneration = coreDataGetPlanBootGeneration();
    bridge.publishSequence = route->bridgeSequence;
    bridge.source = route->source;
    if (route->ready != 0u)
    {
        bridge.peerSession = route->peerSession;
        bridge.flags = CORE1_PARAM_OBSERVER_FLAG_READY;
        if (route->requestPending != 0u)
        {
            bridge.request = route->request;
            bridge.flags |= CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID;
        }
    }
    coreDataWriteParamObserverBridge(&bridge);
    route->bridgeLastPublishMs = tickMs;
    route->bridgeDirty = 0u;
}

static void acceptLatestGlobalState(uint32_t tickMs)
{
    paramSyncGlobalState state;
    uint8_t i;
    if (coreDataTryReadParamGlobalState(&state) == 0u) return;
    if (g_latestGlobalStatePrimed == 0u ||
        state.coordinatorBootGeneration !=
            g_latestGlobalState.coordinatorBootGeneration)
    {
        if (g_latestGlobalStatePrimed != 0u)
        {
            for (i = 0u; i < 2u; i++)
                clearGlobalRequest(&g_globalRoutes[i]);
        }
        g_latestGlobalState = state;
        g_latestGlobalStateValid = 0u;
        g_latestGlobalStatePrimed = 1u;
        g_latestGlobalStateLastAdvanceMs = tickMs;
        for (i = 0u; i < 2u; i++)
        {
            g_globalRoutes[i].queuedStateBoot = 0u;
            g_globalRoutes[i].queuedStateSequence = 0u;
        }
        return;
    }
    if (sequenceNewer(state.sequence, g_latestGlobalState.sequence) == 0u)
        return;
    g_latestGlobalState = state;
    g_latestGlobalStateValid = 1u;
    g_latestGlobalStatePrimed = 1u;
    g_latestGlobalStateLastAdvanceMs = tickMs;
    for (i = 0u; i < 2u; i++)
    {
        g_globalRoutes[i].queuedStateBoot = 0u;
        g_globalRoutes[i].queuedStateSequence = 0u;
    }
}

static void pollGlobalRoute(observerGlobalRoute *route, uint32_t tickMs)
{
    observerLinkCore1EndpointStatus status;
    paramSyncGlobalRequest request;
    uint8_t ready;
    getObserverStatus(route->source, &status);
    ready = (uint8_t) (observerReady(&status) != 0u &&
        g_latestGlobalStateValid != 0u);
    if (ready == 0u || route->ready == 0u ||
        route->peerSession != status.peerSession)
    {
        if (ready == 0u || route->peerSession != status.peerSession)
            clearGlobalRequest(route);
        route->queuedStateBoot = 0u;
        route->queuedStateSequence = 0u;
    }
    if (route->ready != ready ||
        route->peerSession != (ready != 0u ? status.peerSession : 0u))
        route->bridgeDirty = 1u;
    route->ready = ready;
    route->peerSession = (ready != 0u) ? status.peerSession : 0u;

    if (ready != 0u && g_latestGlobalStateValid != 0u &&
        (route->queuedStateBoot !=
             g_latestGlobalState.coordinatorBootGeneration ||
         route->queuedStateSequence != g_latestGlobalState.sequence) &&
        queueGlobalState(route->source, &g_latestGlobalState) != 0u)
    {
        route->queuedStateBoot =
            g_latestGlobalState.coordinatorBootGeneration;
        route->queuedStateSequence = g_latestGlobalState.sequence;
    }

    if (takeGlobalRequest(route->source, &request) != 0u &&
        ready != 0u && request.origin == route->source &&
        paramSyncGlobalRequestIsValid(&request) != 0u &&
        g_latestGlobalStateValid != 0u &&
        paramSyncGlobalStateReady(&g_latestGlobalState) != 0u)
    {
        if (route->requestPending == 0u ||
            (route->request.producerBootGeneration ==
                 request.producerBootGeneration &&
             route->request.sequence == request.sequence))
        {
            route->request = request;
            route->requestCoordinatorBoot =
                g_latestGlobalState.coordinatorBootGeneration;
            route->requestPending = 1u;
            route->bridgeDirty = 1u;
        }
    }

    if (route->requestPending != 0u &&
        (ready == 0u || g_latestGlobalStateValid == 0u ||
         route->requestCoordinatorBoot !=
             g_latestGlobalState.coordinatorBootGeneration ||
         paramSyncGlobalStateMatchesRequest(&g_latestGlobalState,
             &route->request) != 0u ||
         paramSyncGlobalStateReady(&g_latestGlobalState) == 0u))
        clearGlobalRequest(route);
    publishGlobalBridge(route, tickMs, 0u);
}

static void pollGlobalRoutes(uint32_t tickMs)
{
    uint8_t i;
    acceptLatestGlobalState(tickMs);
    if (g_latestGlobalStateValid != 0u &&
        (uint32_t) (tickMs - g_latestGlobalStateLastAdvanceMs) >=
            OBSERVER_GLOBAL_STATE_FRESH_MS)
    {
        g_latestGlobalStateValid = 0u;
        for (i = 0u; i < 2u; i++)
            clearGlobalRequest(&g_globalRoutes[i]);
    }
    pollGlobalRoute(&g_globalRoutes[0], tickMs);
    pollGlobalRoute(&g_globalRoutes[1], tickMs);
}

static uint8_t queueRequest(const uint8_t *payload, uint16_t length)
{
    return (g_request.target == 3u) ? core3LinkCore1QueueParamRequest(payload, length) : core4LinkCore1QueueParamRequest(payload, length);
}

static uint8_t takeResponse(uint8_t *payload, uint16_t capacity, uint16_t *length)
{
    return (g_request.target == 3u) ? core3LinkCore1TakeParamResponse(payload, capacity, length) : core4LinkCore1TakeParamResponse(payload, capacity, length);
}

static void publish(uint8_t status)
{
    paramSyncMailboxResponse response;
    memset(&response, 0, sizeof(response));
    g_responseSequence++;
    if (g_responseSequence == 0u) g_responseSequence = 1u;
    if (g_routerBootGeneration == 0u) return;
    response.producerBootGeneration = g_routerBootGeneration;
    response.sequence = g_responseSequence;
    response.transactionId = g_request.transactionId;
    response.offset = g_request.offset;
    response.payloadCrc32 = g_responseIdentityPrimed != 0u ?
        g_responsePayloadCrc32 : 0u;
    response.dataLength = g_responseLength;
    response.op = g_request.op;
    response.slot = g_request.slot;
    response.target = g_request.target;
    response.status = status;
    memcpy(response.data, g_responseData, g_responseLength);
    (void) paramSyncMailboxPublishResponse(&response);
    g_state = ROUTER_IDLE;
    g_sendPending = 0u;
}

static void setPoll(void)
{
    g_wire.op = OBSERVER_PARAM_OP_POLL;
    g_wire.offset = g_responseLength;
    g_wire.totalLength = 0u;
    g_wire.payloadCrc32 = 0u;
    g_wire.length = 0u;
    g_wire.status = 0u;
    g_state = ROUTER_WAIT_POLL;
    g_sendPending = 1u;
}

static void setData(void)
{
    uint16_t remaining = (uint16_t) (g_request.dataLength - g_requestOffset);
    g_wire.offset = g_requestOffset;
    g_wire.totalLength = g_request.dataLength;
    g_wire.payloadCrc32 = g_request.payloadCrc32;
    g_wire.length = (remaining > OBSERVER_PARAM_DATA_BYTES) ? OBSERVER_PARAM_DATA_BYTES : (uint8_t) remaining;
    g_wire.status = 0u;
    memcpy(g_wire.data, &g_request.data[g_requestOffset], g_wire.length);
    g_state = ROUTER_WAIT_DATA;
    g_sendPending = 1u;
}

static uint32_t nextWireTransactionId(void)
{
    g_wireTransactionSequence++;
    if (g_wireTransactionSequence == 0u ||
        g_wireTransactionSequence == 0xFFFFFFFFu)
        g_wireTransactionSequence = 1u;
    return g_wireTransactionSequence;
}

static uint8_t replyStatusValid(const observerParamFrame *reply)
{
    uint8_t status;
    uint8_t transport;
    if (reply == 0) return 0u;
    status = (uint8_t) (reply->status & OBSERVER_PARAM_STATUS_MASK);
    transport = (uint8_t) (reply->status &
        (uint8_t) ~OBSERVER_PARAM_STATUS_MASK);
    return (uint8_t) (status <= PARAM_SYNC_STATUS_FAILED &&
        (transport == 0u || transport == OBSERVER_PARAM_TRANSPORT_MORE));
}

static uint8_t replyMatchesCurrentPhase(const observerParamFrame *reply)
{
    uint8_t status;
    uint8_t more;
    uint16_t remaining;
    uint8_t expectedLength;
    if (reply == 0 || reply->transactionId != g_wireTransactionId ||
        reply->slot != g_request.slot || reply->target != g_request.target ||
        replyStatusValid(reply) == 0u) return 0u;
    status = (uint8_t) (reply->status & OBSERVER_PARAM_STATUS_MASK);
    more = (uint8_t) (reply->status & OBSERVER_PARAM_TRANSPORT_MORE);
    if (g_state == ROUTER_WAIT_BEGIN || g_state == ROUTER_WAIT_DATA)
    {
        return (uint8_t) (status != PARAM_SYNC_STATUS_OK &&
            reply->op == g_request.op &&
            reply->offset == g_wire.offset &&
            reply->totalLength == g_request.dataLength &&
            reply->payloadCrc32 == 0u && reply->length == 0u && more == 0u);
    }
    if (g_state != ROUTER_WAIT_POLL ||
        reply->offset != g_responseLength) return 0u;
    if (status == PARAM_SYNC_STATUS_PENDING)
    {
        return (uint8_t) (reply->op == OBSERVER_PARAM_OP_POLL &&
            reply->totalLength == 0u && reply->payloadCrc32 == 0u &&
            reply->length == 0u && more == 0u);
    }
    if (reply->op == OBSERVER_PARAM_OP_POLL)
    {
        return (uint8_t) (status != PARAM_SYNC_STATUS_OK &&
            reply->totalLength == 0u && reply->payloadCrc32 == 0u &&
            reply->length == 0u && more == 0u);
    }
    if (reply->op != g_request.op ||
        reply->totalLength > sizeof(g_responseData) ||
        reply->offset > reply->totalLength ||
        (g_responseIdentityPrimed != 0u &&
         (reply->totalLength != g_responseExpectedLength ||
          reply->payloadCrc32 != g_responsePayloadCrc32))) return 0u;
    remaining = (uint16_t) (reply->totalLength - reply->offset);
    expectedLength = (remaining > OBSERVER_PARAM_DATA_BYTES) ?
        OBSERVER_PARAM_DATA_BYTES : (uint8_t) remaining;
    return (uint8_t) (reply->length == expectedLength &&
        ((remaining > expectedLength) ?
            (more != 0u) : (more == 0u)));
}

static void startRequest(const paramSyncMailboxRequest *request, uint32_t tickMs)
{
    observerLinkCore1EndpointStatus status;
    g_request = *request;
    memset(&g_wire, 0, sizeof(g_wire));
    g_wireTransactionId = nextWireTransactionId();
    g_wire.transactionId = g_wireTransactionId;
    g_wire.op = request->op;
    g_wire.slot = request->slot;
    g_wire.target = request->target;
    g_wire.status = OBSERVER_PARAM_TRANSPORT_BEGIN;
    g_wire.totalLength = request->dataLength;
    g_wire.payloadCrc32 = request->payloadCrc32;
    g_requestOffset = 0u;
    g_responseLength = 0u;
    g_responseExpectedLength = 0u;
    g_responsePayloadCrc32 = 0u;
    g_responseIdentityPrimed = 0u;
    g_deadlineMs = tickMs + OBSERVER_ROUTER_TIMEOUT_MS;
    g_state = ROUTER_WAIT_BEGIN;
    g_sendPending = 1u;
    getObserverStatus(request->target, &status);
    if (observerReady(&status) == 0u)
    {
        publish(PARAM_SYNC_STATUS_FAILED);
        return;
    }
    g_requestPeerSession = status.peerSession;
}

void paramSyncObserverRouterInit(void)
{
    paramSyncMailboxRequest retainedRequest;
    g_state = ROUTER_IDLE;
    g_sendPending = 0u;
    g_lastBoot = g_lastSequence = g_responseSequence = 0u;
    if (paramSyncMailboxTryReadRequest(&retainedRequest) != 0u)
    {
        /* 共享邮箱是保留快照；重启只建立基线，不能重放旧请求。 */
        g_lastBoot = retainedRequest.producerBootGeneration;
        g_lastSequence = retainedRequest.sequence;
    }
    g_routerBootGeneration = coreDataGetPlanBootGeneration();
    g_requestPeerSession = 0u;
    g_wireTransactionSequence = 0u;
    g_wireTransactionId = 0u;
    memset(g_globalRoutes, 0, sizeof(g_globalRoutes));
    memset(&g_latestGlobalState, 0, sizeof(g_latestGlobalState));
    g_latestGlobalStateValid = 0u;
    g_latestGlobalStatePrimed = 0u;
    g_latestGlobalStateLastAdvanceMs = 0u;
    g_globalRoutes[0].source = 3u;
    g_globalRoutes[1].source = 4u;
    g_globalRoutes[0].bridgeDirty = 1u;
    g_globalRoutes[1].bridgeDirty = 1u;
    publishGlobalBridge(&g_globalRoutes[0], 0u, 1u);
    publishGlobalBridge(&g_globalRoutes[1], 0u, 1u);
}

void paramSyncObserverRouterPoll(uint32_t tickMs)
{
    paramSyncMailboxRequest request;
    observerParamFrame reply;
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length;
    uint8_t status;
    observerLinkCore1EndpointStatus ownerStatus;

    pollGlobalRoutes(tickMs);

    if (g_state == ROUTER_IDLE && paramSyncMailboxTryReadRequest(&request) &&
        (request.producerBootGeneration != g_lastBoot ||
         sequenceNewer(request.sequence, g_lastSequence) != 0u))
    {
        g_lastBoot = request.producerBootGeneration;
        g_lastSequence = request.sequence;
        if (request.target == 3u || request.target == 4u) startRequest(&request, tickMs);
    }
    if (g_state == ROUTER_IDLE) return;
    getObserverStatus(g_request.target, &ownerStatus);
    if (observerReady(&ownerStatus) == 0u ||
        ownerStatus.peerSession != g_requestPeerSession)
    {
        publish(PARAM_SYNC_STATUS_FAILED);
        return;
    }
    if ((int32_t) (tickMs - g_deadlineMs) >= 0)
    {
        publish(PARAM_SYNC_STATUS_FAILED);
        return;
    }
    if (takeResponse(payload, sizeof(payload), &length) &&
        observerParamDecode(payload, length, &reply) &&
        reply.transactionId == g_wireTransactionId)
    {
        if (replyMatchesCurrentPhase(&reply) == 0u)
        {
            publish(PARAM_SYNC_STATUS_INVALID);
            return;
        }
        status = (uint8_t) (reply.status & OBSERVER_PARAM_STATUS_MASK);
        if (g_state == ROUTER_WAIT_BEGIN)
        {
            if (status != PARAM_SYNC_STATUS_PENDING)
            {
                publish(status);
                return;
            }
            if (g_request.dataLength == 0u) setPoll();
            else setData();
        }
        else if (g_state == ROUTER_WAIT_DATA)
        {
            if (status != PARAM_SYNC_STATUS_PENDING)
            {
                publish(status);
                return;
            }
            g_requestOffset = (uint16_t) (g_requestOffset + g_wire.length);
            if (g_requestOffset >= g_request.dataLength) setPoll();
            else setData();
        }
        else if (status == PARAM_SYNC_STATUS_PENDING)
        {
            setPoll();
        }
        else if (reply.offset != g_responseLength ||
                 (uint32_t) g_responseLength + reply.length > sizeof(g_responseData))
        {
            publish(PARAM_SYNC_STATUS_INVALID);
            return;
        }
        else
        {
            if (g_responseIdentityPrimed == 0u)
            {
                g_responseExpectedLength = reply.totalLength;
                g_responsePayloadCrc32 = reply.payloadCrc32;
                g_responseIdentityPrimed = 1u;
            }
            memcpy(&g_responseData[g_responseLength], reply.data, reply.length);
            g_responseLength = (uint16_t) (g_responseLength + reply.length);
            if ((reply.status & OBSERVER_PARAM_TRANSPORT_MORE) != 0u) setPoll();
            else
            {
                publish(status);
                return;
            }
        }
    }
    if (g_sendPending && observerParamEncode(&g_wire, payload, &length) &&
        queueRequest(payload, length))
        g_sendPending = 0u;
}
