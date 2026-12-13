

#include <assert.h>
#include <stdio.h>
#include <string.h>

#if defined(TEST_CORE1_ENDPOINT)
#include "../../core1_cyt4bb7/project/code/comm/observerLinkCore1Endpoint.c"
#elif defined(TEST_CORE4_RECEIVER)
#include "../../core4_cyt4bb7/project/code/comm/core4LinkCore4.c"
#else
#include "../../core3_cyt4bb7/project/code/comm/core3LinkCore3.c"
#endif

void coreDataTestClean(volatile void *address, int32_t size)
{
    (void) address;
    (void) size;
}
void coreDataTestInvalidate(volatile void *address, int32_t size)
{
    (void) address;
    (void) size;
}
void coreDataTestDsb(void)
{
}

static uint32_t fullCapabilities(void)
{
    return OBSERVER_LINK_CAP_BINARY_CC |
           OBSERVER_LINK_CAP_LEGACY_CANNY |
           OBSERVER_LINK_CAP_CONFIG_STAGING |
           OBSERVER_LINK_CAP_CONFIG_APPLY |
           OBSERVER_LINK_CAP_KVM |
           OBSERVER_LINK_CAP_MENU_STATUS |
           OBSERVER_LINK_CAP_PLANNING_TRACKS |
           OBSERVER_LINK_CAP_CAMERA_CONTROL |
           OBSERVER_LINK_CAP_CONTROL_STATUS |
           OBSERVER_LINK_CAP_PARAM_SYNC;
}

static observerLinkFrame helloFrame(uint8_t role, uint32_t session,
    uint32_t packetSeq)
{
    observerLinkFrame frame;
    uint16_t length = 0u;
    memset(&frame, 0, sizeof(frame));
    frame.major = OBSERVER_LINK_PROTOCOL_MAJOR;
    frame.minor = OBSERVER_LINK_PROTOCOL_MINOR;
    frame.type = OBSERVER_LINK_MSG_HELLO;
    frame.bootSession = session;
    frame.packetSeq = packetSeq;
    assert(observerLinkEncodeHello(role, fullCapabilities(), frame.payload,
               &length) == 1u);
    frame.payloadLength = length;
    return frame;
}

#if defined(TEST_CORE1_ENDPOINT)
static uint8_t invalidConfigProvider(void *context, uint8_t source,
    observerLinkSharedConfig *config)
{
    (void) context;
    (void) source;
    (void) config;
    return 0u;
}

static observerLinkFrame kvmAckFrame(uint32_t packetSeq,
    uint32_t targetSession)
{
    observerLinkFrame frame;
    observerLinkKvmAck ack;
    uint16_t length = 0u;
    memset(&frame, 0, sizeof(frame));
    memset(&ack, 0, sizeof(ack));
    frame.major = OBSERVER_LINK_PROTOCOL_MAJOR;
    frame.minor = OBSERVER_LINK_PROTOCOL_MINOR;
    frame.type = OBSERVER_LINK_MSG_KVM_ACK;
    frame.bootSession = 7u;
    frame.packetSeq = packetSeq;
    ack.targetSession = targetSession;
    ack.target = OBSERVER_LINK_KVM_TARGET_CORE3;
    assert(observerLinkEncodeKvmAck(&ack, frame.payload, &length) == 1u);
    frame.payloadLength = length;
    return frame;
}

static observerLinkFrame kvmMenuFrame(uint32_t packetSeq,
    uint32_t targetSession)
{
    observerLinkFrame frame;
    observerLinkKvmMenuStatus status;
    uint16_t length = 0u;
    memset(&frame, 0, sizeof(frame));
    memset(&status, 0, sizeof(status));
    frame.major = OBSERVER_LINK_PROTOCOL_MAJOR;
    frame.minor = OBSERVER_LINK_PROTOCOL_MINOR;
    frame.type = OBSERVER_LINK_MSG_KVM_MENU_STATUS;
    frame.bootSession = 7u;
    frame.packetSeq = packetSeq;
    status.targetSession = targetSession;
    status.target = OBSERVER_LINK_KVM_TARGET_CORE3;
    status.flags = OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID |
                   OBSERVER_LINK_KVM_MENU_FLAG_HOME_READY;
    assert(observerLinkEncodeKvmMenuStatus(&status, frame.payload,
               &length) == 1u);
    frame.payloadLength = length;
    return frame;
}

static void initCore1Endpoint(observerLinkCore1EndpointContext *context,
    endpointPrivate **endpoint)
{
    observerLinkCore1EndpointDescriptor descriptor;
    memset(context, 0, sizeof(*context));
    memset(&descriptor, 0, sizeof(descriptor));
    descriptor.uart = UART_5;
    descriptor.rxPin = 50u;
    descriptor.txPin = 51u;
    descriptor.expectedRole = OBSERVER_LINK_ROLE_CORE3;
    descriptor.sourceId = OBSERVER_LINK_SOURCE_CORE3;
    descriptor.kvmTarget = OBSERVER_LINK_KVM_TARGET_CORE3;
    descriptor.configProvider = invalidConfigProvider;
    assert(observerLinkCore1EndpointInit(context, &descriptor, 0u) == 1u);
    *endpoint = privateFromContext(context);
}

static void testCore1Endpoint(void)
{
    observerLinkCore1EndpointContext context;
    observerLinkCore1EndpointDescriptor descriptor;
    endpointPrivate *endpoint;
    observerLinkFrame frame;
    uint32_t rxFrames;
    memset(&context, 0, sizeof(context));
    memset(&descriptor, 0, sizeof(descriptor));
    descriptor.uart = UART_5;
    descriptor.rxPin = 50u;
    descriptor.txPin = 51u;
    descriptor.expectedRole = OBSERVER_LINK_ROLE_CORE3;
    descriptor.sourceId = OBSERVER_LINK_SOURCE_CORE3;
    descriptor.kvmTarget = OBSERVER_LINK_KVM_TARGET_CORE3;
    descriptor.configProvider = invalidConfigProvider;
    assert(observerLinkCore1EndpointInit(&context, &descriptor, 0u) == 1u);
    endpoint = privateFromContext(&context);

    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 7u, 10u);
    handleFrame(endpoint, &frame, 1u);
    assert(endpoint->status.online == 1u);
    assert(endpoint->status.peerSession == 7u);
    assert(endpoint->rxPacketSeq == 10u);

    endpoint->planningPublishedValid = 1u;
    endpoint->kvmAckReady = 1u;
    endpoint->status.healthValid = 1u;
    rxFrames = endpoint->status.rxFrames;
    handleFrame(endpoint, &frame, 2u);
    assert(endpoint->status.rxFrames == rxFrames);
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 9u, 11u);
    handleFrame(endpoint, &frame, 3u);
    assert(endpoint->status.peerSession == 7u);
    assert(endpoint->status.rxFrames == rxFrames);

    observerLinkCore1EndpointPoll(&context, 601u);
    assert(endpoint->status.online == 0u);
    assert(endpoint->planningPublishedValid == 0u);
    assert(endpoint->kvmAckReady == 0u);
    assert(endpoint->status.healthValid == 0u);

    /* 同数值session与回退session都只能在timeout离线栅栏后由合格HELLO重绑。 */
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 7u, 1u);
    handleFrame(endpoint, &frame, 602u);
    assert(endpoint->status.online == 1u);
    assert(endpoint->status.peerSession == 7u);
    assert(endpoint->rxPacketSeq == 1u);
    observerLinkCore1EndpointPoll(&context, 1202u);
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 1u, 1u);
    handleFrame(endpoint, &frame, 1203u);
    assert(endpoint->status.peerSession == 1u);
    assert(endpoint->rxPacketSeq == 1u);
}

static void testCore1EndpointKvmEligibility(void)
{
    observerLinkCore1EndpointContext context;
    endpointPrivate *endpoint;
    observerLinkFrame frame;
    observerLinkKvmControl control;
    observerLinkKvmEvent event;
    observerLinkKvmAck ack;
    observerLinkKvmMenuStatus menu;
    uint32_t ageMs;

    initCore1Endpoint(&context, &endpoint);
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 7u, 10u);
    handleFrame(endpoint, &frame, 1u);
    assert(kvmEligible(endpoint) == 1u);

    memset(&control, 0, sizeof(control));
    control.targetSession = 7u;
    control.target = OBSERVER_LINK_KVM_TARGET_CORE3;
    memset(&event, 0, sizeof(event));
    event.targetSession = 7u;
    event.target = OBSERVER_LINK_KVM_TARGET_CORE3;
    assert(observerLinkCore1EndpointQueueKvmControl(&context, &control) == 1u);
    assert(observerLinkCore1EndpointQueueKvmEvent(&context, &event) == 1u);
    control.targetSession = 8u;
    event.targetSession = 8u;
    assert(observerLinkCore1EndpointQueueKvmControl(&context, &control) == 0u);
    assert(observerLinkCore1EndpointQueueKvmEvent(&context, &event) == 0u);

    frame = kvmAckFrame(11u, 7u);
    handleFrame(endpoint, &frame, 2u);
    frame = kvmMenuFrame(12u, 7u);
    handleFrame(endpoint, &frame, 3u);
    assert(endpoint->kvmAckReady == 1u && endpoint->kvmMenuValid == 1u);
    endpoint->planningPublishedValid = 1u;

    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 7u, 13u);
    frame.minor = (uint8_t) (OBSERVER_LINK_PROTOCOL_MINOR + 1u);
    handleFrame(endpoint, &frame, 4u);
    assert(endpoint->status.online == 1u);
    assert(endpoint->status.peerSession == 7u);
    assert(endpoint->rxPacketSeq == 13u);
    assert(endpoint->status.protocolCompatible == 0u);
    assert(endpoint->status.peerCapabilities == 0u);
    assert(endpoint->planningPublishedValid == 0u);
    assert(endpoint->kvmControlPending == 0u);
    assert(endpoint->kvmEventPending == 0u);
    assert(endpoint->kvmAckReady == 0u);
    assert(endpoint->kvmMenuValid == 0u);

    control.targetSession = 7u;
    event.targetSession = 7u;
    assert(observerLinkCore1EndpointQueueKvmControl(&context, &control) == 0u);
    assert(observerLinkCore1EndpointQueueKvmEvent(&context, &event) == 0u);
    assert(observerLinkCore1EndpointTakeKvmAck(&context, &ack) == 0u);
    assert(observerLinkCore1EndpointGetKvmMenuStatus(&context, &menu,
               5u, &ageMs) == 0u);

    frame.packetSeq = 14u;
    handleFrame(endpoint, &frame, 200u);
    frame.major = (uint8_t) (OBSERVER_LINK_PROTOCOL_MAJOR + 1u);
    frame.minor = OBSERVER_LINK_PROTOCOL_MINOR;
    frame.packetSeq = 15u;
    handleFrame(endpoint, &frame, 500u);
    observerLinkCore1EndpointPoll(&context, 599u);
    assert(endpoint->status.online == 1u);
    assert(endpoint->status.protocolCompatible == 0u);
    assert(endpoint->kvmControlPending == 0u);
    assert(endpoint->kvmEventPending == 0u);

    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 7u, 16u);
    handleFrame(endpoint, &frame, 501u);
    assert(kvmEligible(endpoint) == 1u);
    assert(observerLinkCore1EndpointTakeKvmAck(&context, &ack) == 0u);
    assert(observerLinkCore1EndpointGetKvmMenuStatus(&context, &menu,
               502u, &ageMs) == 0u);
    assert(observerLinkCore1EndpointQueueKvmControl(&context, &control) == 1u);

    endpoint->status.configCompatible = 1u;
    endpoint->planningPublishedValid = 1u;
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 7u, 17u);
    assert(observerLinkEncodeHello(OBSERVER_LINK_ROLE_CORE3,
               fullCapabilities() & ~OBSERVER_LINK_CAP_MENU_STATUS,
               frame.payload, &frame.payloadLength) == 1u);
    handleFrame(endpoint, &frame, 503u);
    assert(endpoint->status.protocolCompatible == 1u);
    assert(endpoint->status.planningCompatible == 1u);
    assert(endpoint->status.configCompatible == 1u);
    assert(endpoint->planningPublishedValid == 1u);
    assert(endpoint->kvmControlPending == 0u);
    assert(observerLinkCore1EndpointQueueKvmControl(&context, &control) == 0u);

    frame = helloFrame(OBSERVER_LINK_ROLE_CORE3, 7u, 18u);
    handleFrame(endpoint, &frame, 504u);
    assert(kvmEligible(endpoint) == 1u);
    assert(endpoint->kvmAckReady == 0u && endpoint->kvmMenuValid == 0u);
    assert(endpoint->kvmControlArmed == 0u);
    assert(observerLinkCore1EndpointQueueKvmControl(&context, &control) == 1u);
    frame = kvmAckFrame(19u, 8u);
    handleFrame(endpoint, &frame, 505u);
    frame = kvmMenuFrame(20u, 8u);
    handleFrame(endpoint, &frame, 506u);
    assert(endpoint->kvmAckReady == 0u && endpoint->kvmMenuValid == 0u);

    frame = helloFrame(OBSERVER_LINK_ROLE_CORE4, 7u, 21u);
    handleFrame(endpoint, &frame, 507u);
    assert(endpoint->status.online == 1u);
    assert(endpoint->status.peerSession == 7u);
    assert(endpoint->status.protocolCompatible == 0u);
    assert(endpoint->kvmAckReady == 0u && endpoint->kvmMenuValid == 0u);
}

#else
#if defined(TEST_CORE4_RECEIVER)
#define RECEIVER_INIT         core4LinkCore4Init
#define RECEIVER_POLL         core4LinkCore4Poll
#define QUEUE_PLANNING        core4LinkCore4QueuePlanningTrackSnapshot
#define RECEIVER_SOURCE       OBSERVER_LINK_SOURCE_CORE4
#define RECEIVER_PARAM_TARGET (4u)
#else
#define RECEIVER_INIT         core3LinkCore3Init
#define RECEIVER_POLL         core3LinkCore3Poll
#define QUEUE_PLANNING        core3LinkCore3QueuePlanningTrackSnapshot
#define RECEIVER_SOURCE       OBSERVER_LINK_SOURCE_CORE3
#define RECEIVER_PARAM_TARGET (3u)
#endif

static observerLinkFrame paramFrame(const observerParamFrame *param)
{
    observerLinkFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = OBSERVER_LINK_MSG_PARAM_REQUEST;
    assert(observerParamEncode(param, frame.payload, &frame.payloadLength) == 1u);
    return frame;
}

static void prepareOwnerResponseWait(uint32_t transactionId,
    uint32_t requestSequence)
{
    memset(&g_paramAssembly, 0, sizeof(g_paramAssembly));
    g_paramAssembly.transactionId = transactionId;
    g_paramAssembly.offset = requestSequence;
    g_paramAssembly.op = PARAM_SYNC_OP_READ_RUNTIME_META;
    g_paramAssembly.slot = 0u;
    g_paramAssembly.target = RECEIVER_PARAM_TARGET;
    g_paramAssemblyActive = 0u;
    g_paramResponseValid = 0u;
    g_paramWaitingOwner = 1u;
    g_paramOwnerDeadlineMs = 1000u;
}

static void publishOwnerResponse(uint32_t ownerBoot, uint32_t sequence,
    uint32_t transactionId, uint32_t requestSequence)
{
    paramSyncMailboxResponse response;
    memset(&response, 0, sizeof(response));
    response.producerBootGeneration = ownerBoot;
    response.sequence = sequence;
    response.transactionId = transactionId;
    response.offset = requestSequence;
    response.payloadCrc32 = 0xA5A50000u | sequence;
    response.op = PARAM_SYNC_OP_READ_RUNTIME_META;
    response.slot = 0u;
    response.target = RECEIVER_PARAM_TARGET;
    response.status = PARAM_SYNC_STATUS_OK;
    assert(paramSyncMailboxPublishResponse(&response) != 0u);
}

static void pollOwnerResponse(uint32_t transactionId, uint32_t tickMs)
{
    observerParamFrame param;
    observerLinkFrame frame;
    memset(&param, 0, sizeof(param));
    param.op = OBSERVER_PARAM_OP_POLL;
    param.slot = 0u;
    param.target = RECEIVER_PARAM_TARGET;
    param.transactionId = transactionId;
    frame = paramFrame(&param);
    handleParamRequest(&frame, tickMs);
}

static void testParamOwnerBootRebaseline(void)
{
    const uint32_t bootA = 0x3301u;
    const uint32_t bootB = 0x3302u;

    RECEIVER_INIT(0u);
    prepareOwnerResponseWait(101u, 11u);
    publishOwnerResponse(bootA, 1u, 101u, 11u);
    pollOwnerResponse(101u, 10u);
    assert(g_paramResponseValid != 0u);
    assert(g_paramOwnerBootPrimed != 0u && g_paramOwnerBoot == bootA);
    assert((g_paramReply.status & OBSERVER_PARAM_STATUS_MASK) ==
           PARAM_SYNC_STATUS_OK);

    prepareOwnerResponseWait(102u, 12u);
    publishOwnerResponse(bootB, 2u, 102u, 12u);
    pollOwnerResponse(102u, 20u);
    assert(g_paramResponseValid == 0u && g_paramWaitingOwner == 0u);
    assert(g_paramOwnerBootPrimed != 0u && g_paramOwnerBoot == bootB);
    assert((g_paramReply.status & OBSERVER_PARAM_STATUS_MASK) ==
           PARAM_SYNC_STATUS_FAILED);

    prepareOwnerResponseWait(103u, 13u);
    publishOwnerResponse(bootB, 3u, 103u, 13u);
    pollOwnerResponse(103u, 30u);
    assert(g_paramResponseValid != 0u && g_paramWaitingOwner == 0u);
    assert(g_paramOwnerBoot == bootB);
    assert(g_paramReply.payloadCrc32 == (0xA5A50000u | 3u));
    assert((g_paramReply.status & OBSERVER_PARAM_STATUS_MASK) ==
           PARAM_SYNC_STATUS_OK);
}

static void testParamRetainedMailboxFence(void)
{
    const uint32_t ownerBoot = 0x4401u;
    const uint32_t transactionId = 0x44020001u;
    paramSyncMailboxRequest request;

    memset(&request, 0, sizeof(request));
    request.producerBootGeneration = 0x4403u;
    request.sequence = 41u;
    request.transactionId = transactionId;
    request.offset = 41u;
    request.op = PARAM_SYNC_OP_READ_RUNTIME_META;
    request.slot = 0u;
    request.target = RECEIVER_PARAM_TARGET;
    assert(paramSyncMailboxPublishRequest(&request) != 0u);
    publishOwnerResponse(ownerBoot, 17u, transactionId, 41u);

    RECEIVER_INIT(0u);
    assert(g_paramRequestSequence == 41u);
    assert(g_paramOwnerBootPrimed != 0u &&
           g_paramOwnerBoot == ownerBoot &&
           g_paramOwnerResponseSequence == 17u);

    /* 即使请求关联字段碰巧相同，重启前的保留应答也只能作为基线。 */
    prepareOwnerResponseWait(transactionId, 41u);
    pollOwnerResponse(transactionId, 10u);
    assert(g_paramResponseValid == 0u && g_paramWaitingOwner != 0u);
    assert((g_paramReply.status & OBSERVER_PARAM_STATUS_MASK) ==
           PARAM_SYNC_STATUS_PENDING);

    publishOwnerResponse(ownerBoot, 18u, transactionId, 41u);
    pollOwnerResponse(transactionId, 11u);
    assert(g_paramResponseValid != 0u && g_paramWaitingOwner == 0u);
    assert(g_paramOwnerResponseSequence == 18u);
    assert(g_paramReply.payloadCrc32 == (0xA5A50000u | 18u));
}

static void testParamReadRequestOwnerTimeout(void)
{
    observerParamFrame param;
    observerLinkFrame frame;
    RECEIVER_INIT(0u);
    memset(&param, 0, sizeof(param));
    param.op = PARAM_SYNC_OP_READ_RUNTIME_META;
    param.slot = 0u;
    param.target = RECEIVER_PARAM_TARGET;
    param.status = OBSERVER_PARAM_TRANSPORT_BEGIN;
    param.transactionId = 0x31415926u;
    param.totalLength = 0u;
    frame = paramFrame(&param);
    handleParamRequest(&frame, 10u);
    assert(g_paramAssemblyActive == 0u && g_paramWaitingOwner == 1u);

    memset(&param, 0, sizeof(param));
    param.op = OBSERVER_PARAM_OP_POLL;
    param.slot = 0u;
    param.target = RECEIVER_PARAM_TARGET;
    param.transactionId = 0x31415926u;
    frame = paramFrame(&param);
    handleParamRequest(&frame, 513u);
    assert(g_paramWaitingOwner == 0u);
    assert((g_paramReply.status & OBSERVER_PARAM_STATUS_MASK) ==
           PARAM_SYNC_STATUS_FAILED);
}

static void testPlanningLatestRejectBackpressure(void)
{
    observerLinkPlanningTrackSnapshot active;
    observerLinkPlanningTrackSnapshot older;
    observerLinkPlanningTrackSnapshot newer;
    uint8_t i;
    RECEIVER_INIT(0u);
    memset(&active, 0, sizeof(active));
    active.valid = 1u;
    active.sourceId = RECEIVER_SOURCE;
    assert(QUEUE_PLANNING(&active) == 1u);
    older = active;
    newer = active;
    older.retainedCount = OBSERVER_LINK_MAX_TRACKS;
    newer.retainedCount = OBSERVER_LINK_MAX_TRACKS;
    for (i = 0u; i < OBSERVER_LINK_MAX_TRACKS; i++)
    {
        older.tracks[i].trackId = (uint16_t) (1u + i);
        older.tracks[i].flags = OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
        newer.tracks[i].trackId = (uint16_t) (101u + i);
        newer.tracks[i].flags = OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
    }
    assert(QUEUE_PLANNING(&older) == 1u);
    assert(g_planningLatestValid == 1u);
    assert(g_planningLatest.tracks[0].trackId == 1u);
    assert(QUEUE_PLANNING(&newer) == 0u);
    assert(g_planningLatest.tracks[0].trackId == 1u);
    assert(g_planningLatest.tracks[OBSERVER_LINK_MAX_TRACKS - 1u].trackId ==
           OBSERVER_LINK_MAX_TRACKS);
}

static void testObserverReceiver(void)
{
    observerLinkFrame frame;
    uint32_t rxFrames;
    RECEIVER_INIT(0u);
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE1, 7u, 10u);
    handleFrame(&frame, 1u);
    assert(g_status.online == 1u);
    assert(g_status.ownerSession == 7u);
    assert(g_status.bindingEpoch == 1u);
    assert(g_rxPacketSeq == 10u);

    g_stagedValid = 1u;
    g_ackPending = 1u;
    g_kvmControlReady = 1u;
    g_planningLatestValid = 1u;
    g_healthPending = 1u;
    g_status.appliedRevision = 3u;
    rxFrames = g_status.rxFrames;
    handleFrame(&frame, 2u);
    assert(g_status.rxFrames == rxFrames);
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE1, 9u, 11u);
    handleFrame(&frame, 3u);
    assert(g_status.ownerSession == 7u);
    assert(g_status.bindingEpoch == 1u);
    assert(g_status.rxFrames == rxFrames);

    RECEIVER_POLL(601u);
    assert(g_status.online == 0u);
    assert(g_stagedValid == 0u && g_ackPending == 0u);
    assert(g_kvmControlReady == 0u && g_planningLatestValid == 0u);
    assert(g_healthPending == 0u && g_status.appliedRevision == 0u);
    assert(g_status.bindingEpoch == 1u);

    frame = helloFrame(OBSERVER_LINK_ROLE_CORE1, 7u, 1u);
    handleFrame(&frame, 602u);
    assert(g_status.online == 1u);
    assert(g_status.ownerSession == 7u);
    assert(g_status.bindingEpoch == 2u);
    assert(g_rxPacketSeq == 1u);

    RECEIVER_POLL(1202u);
    frame = helloFrame(OBSERVER_LINK_ROLE_CORE1, 1u, 1u);
    handleFrame(&frame, 1203u);
    assert(g_status.ownerSession == 1u);
    assert(g_status.bindingEpoch == 3u);
    assert(g_rxPacketSeq == 1u);
}
#endif

int main(void)
{
#if defined(TEST_CORE1_ENDPOINT)
    testCore1Endpoint();
    testCore1EndpointKvmEligibility();
    puts("observer_receiver_state_test (core1 endpoint): PASS");
#elif defined(TEST_CORE4_RECEIVER)
    testObserverReceiver();
    testPlanningLatestRejectBackpressure();
    testParamReadRequestOwnerTimeout();
    testParamOwnerBootRebaseline();
    testParamRetainedMailboxFence();
    puts("observer_receiver_state_test (core4): PASS");
#else
    testObserverReceiver();
    testPlanningLatestRejectBackpressure();
    testParamReadRequestOwnerTimeout();
    testParamOwnerBootRebaseline();
    testParamRetainedMailboxFence();
    puts("observer_receiver_state_test (core3): PASS");
#endif
    return 0;
}
