#include "observerLinkCore1Endpoint.h"

#include <stddef.h>
#include <string.h>

#include "zf_driver_uart.h"

#if defined(__ICCARM__)
#include "cy_device_headers.h"
#include "scb/cy_scb_uart.h"
#define ENDPOINT_UART(value)   ((uart_index_enum) (value))
#define ENDPOINT_TX_PIN(value) ((uart_tx_pin_enum) (value))
#define ENDPOINT_RX_PIN(value) ((uart_rx_pin_enum) (value))
#else
#define ENDPOINT_UART(value)   (value)
#define ENDPOINT_TX_PIN(value) (value)
#define ENDPOINT_RX_PIN(value) (value)
#endif

#define ENDPOINT_MAGIC               (0x4F4C4531u)
#define ENDPOINT_RX_RING_BYTES       (2048u)
#define ENDPOINT_RX_RING_MASK        (ENDPOINT_RX_RING_BYTES - 1u)
#define ENDPOINT_HELLO_PERIOD_MS     (500u)
#define ENDPOINT_HEARTBEAT_PERIOD_MS (200u)
#define ENDPOINT_CONFIG_PERIOD_MS    (200u)
#define ENDPOINT_CONFIG_REFRESH_MS   (1000u)
#define ENDPOINT_DIAG_PERIOD_MS      (1000u)
#define ENDPOINT_TIMEOUT_MS          (600u)
#define ENDPOINT_OVERLAY_MAX_AGE_MS  (100u)

typedef struct
{
    uint32_t magic;
    observerLinkCore1EndpointDescriptor descriptor;
    observerLinkParser parser;
    observerLinkCore1EndpointStatus status;
    observerLinkSharedConfig desired;
    observerLinkKvmControl kvmControl;
    observerLinkKvmEvent kvmEvent;
    observerLinkKvmAck kvmAck;
    observerLinkKvmMenuStatus kvmMenuStatus;
    observerLinkControlStatus controlStatus;
    observerLinkViewOverlay viewOverlay;
    observerLinkPlanningTrackSnapshot planningBuild;
    observerLinkPlanningTrackSnapshot planningPublished;
    uint32_t packetSeq;
    uint32_t rxPacketSeq;
    uint8_t rxPacketSeqPrimed;
    uint32_t lastHelloTickMs;
    uint32_t lastHeartbeatTickMs;
    uint32_t lastConfigTickMs;
    uint32_t lastDiagTickMs;
    uint32_t txEpochTickMs;
    uint32_t lastDeferredTickMs;
    uint32_t kvmMenuTickMs;
    uint32_t planningPublishedTickMs;
    uint32_t planningTransportAgeMs;
    uint32_t viewOverlayTickMs;
    volatile uint32_t rxRingOverflow;
    volatile uint16_t rxHead;
    volatile uint16_t rxTail;
    uint8_t rxRing[ENDPOINT_RX_RING_BYTES];
    uint8_t kvmControlPending;
    uint8_t kvmEventPending;
    uint8_t kvmAckReady;
    uint8_t kvmMenuValid;
    uint8_t kvmControlArmed;
    uint8_t planningBuildMask;
    uint8_t planningExpectedMask;
    uint8_t planningPublishedValid;
    uint8_t viewOverlayPending;
    uint8_t txDataCredits;
    uint8_t txControlCredits;
    uint8_t paramRequest[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint8_t paramResponse[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t paramRequestLength;
    uint16_t paramResponseLength;
    uint8_t paramRequestPending;
    uint8_t paramResponseReady;
    paramSyncGlobalState paramGlobalState;
    paramSyncGlobalRequest paramGlobalRequest;
    uint8_t paramGlobalStatePending;
    uint8_t paramGlobalRequestReady;
} endpointPrivate;

typedef char endpoint_context_size_assert[(sizeof(endpointPrivate) <= OBSERVER_LINK_CORE1_ENDPOINT_CONTEXT_BYTES) ? 1 : -1];
typedef char endpoint_ring_size_assert[((ENDPOINT_RX_RING_BYTES & ENDPOINT_RX_RING_MASK) == 0u) ? 1 : -1];

static endpointPrivate *privateFromContext(observerLinkCore1EndpointContext *context)
{
    if (context == NULL) return NULL;
    return (endpointPrivate *) (void *) context->bytes;
}

static endpointPrivate *initializedPrivate(observerLinkCore1EndpointContext *context)
{
    endpointPrivate *endpoint = privateFromContext(context);
    if ((endpoint == NULL) || (endpoint->magic != ENDPOINT_MAGIC)) return NULL;
    return endpoint;
}

static void publishBarrier(void)
{
#if defined(__ICCARM__)
    __DMB();
#elif defined(__GNUC__)
    __atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

static uint8_t descriptorIsValid(
    const observerLinkCore1EndpointDescriptor *descriptor)
{
    if ((descriptor == NULL) || (descriptor->configProvider == NULL) ||
        ((descriptor->expectedRole != OBSERVER_LINK_ROLE_CORE3) &&
            (descriptor->expectedRole != OBSERVER_LINK_ROLE_CORE4)) ||
        ((descriptor->sourceId != OBSERVER_LINK_SOURCE_CORE3) &&
            (descriptor->sourceId != OBSERVER_LINK_SOURCE_CORE4)) ||
        (descriptor->expectedRole != descriptor->sourceId) ||
        (descriptor->kvmTarget != descriptor->sourceId))
    {
        return 0u;
    }
    return 1u;
}

#if defined(__ICCARM__)
__no_init uint32_t endpointBootCounterRetained;
__no_init uint32_t endpointBootCounterInverseRetained;
#else
static uint32_t endpointBootCounterRetained;
static uint32_t endpointBootCounterInverseRetained;
#endif
static uint32_t endpointBootGeneration;

static uint32_t getEndpointBootGeneration(void)
{
    if (endpointBootGeneration == 0u)
    {
        uint32_t value = endpointBootCounterRetained;
        if ((value == 0u) || (endpointBootCounterInverseRetained != ~value)) value = 0u;
        value++;
        if (value == 0u) value = 1u;
        endpointBootCounterRetained = value;
        endpointBootCounterInverseRetained = ~value;
        endpointBootGeneration = value;
    }
    return endpointBootGeneration;
}

static uint32_t makeBootSession(uint32_t tickMs)
{
    (void) tickMs;
    return getEndpointBootGeneration();
}

static uint8_t helloIdentifiesPeer(const endpointPrivate *endpoint,
    const observerLinkFrame *frame)
{
    uint8_t role;
    uint32_t capabilities;
    const uint32_t required = OBSERVER_LINK_CAP_BINARY_CC |
                              OBSERVER_LINK_CAP_LEGACY_CANNY |
                              OBSERVER_LINK_CAP_CONFIG_STAGING |
                              OBSERVER_LINK_CAP_CONFIG_APPLY |
                              OBSERVER_LINK_CAP_PLANNING_TRACKS |
                              OBSERVER_LINK_CAP_CAMERA_CONTROL |
                              OBSERVER_LINK_CAP_CONTROL_STATUS;
    return (uint8_t) ((frame->major == OBSERVER_LINK_PROTOCOL_MAJOR) &&
                      (frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
                      (observerLinkDecodeHello(frame->payload, frame->payloadLength,
                           &role, &capabilities) != 0u) &&
                      (role == endpoint->descriptor.expectedRole) &&
                      ((capabilities & required) == required));
}

static void clearPlanningState(endpointPrivate *endpoint)
{
    memset(&endpoint->planningBuild, 0, sizeof(endpoint->planningBuild));
    memset(&endpoint->planningPublished, 0, sizeof(endpoint->planningPublished));
    endpoint->planningBuildMask = 0u;
    endpoint->planningExpectedMask = 0u;
    endpoint->planningPublishedValid = 0u;
    endpoint->planningPublishedTickMs = 0u;
    endpoint->planningTransportAgeMs = 0u;
}

static uint8_t kvmEligible(const endpointPrivate *endpoint)
{
    const uint32_t required = OBSERVER_LINK_CAP_KVM |
                              OBSERVER_LINK_CAP_MENU_STATUS;
    return (uint8_t) ((endpoint->status.online != 0u) &&
                      (endpoint->status.protocolCompatible != 0u) &&
                       ((endpoint->status.peerCapabilities & required) == required));
}

static uint8_t paramSyncEligible(const endpointPrivate *endpoint)
{
    return (uint8_t) ((endpoint->status.online != 0u) &&
        (endpoint->status.protocolCompatible != 0u) &&
        ((endpoint->status.peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) != 0u));
}

static void clearParamPeerState(endpointPrivate *endpoint)
{
    memset(endpoint->paramRequest, 0, sizeof(endpoint->paramRequest));
    memset(endpoint->paramResponse, 0, sizeof(endpoint->paramResponse));
    memset(&endpoint->paramGlobalRequest, 0,
        sizeof(endpoint->paramGlobalRequest));
    endpoint->paramRequestLength = 0u;
    endpoint->paramResponseLength = 0u;
    endpoint->paramRequestPending = 0u;
    endpoint->paramResponseReady = 0u;
    endpoint->paramGlobalRequestReady = 0u;
}

static void clearKvmState(endpointPrivate *endpoint)
{
    memset(&endpoint->kvmControl, 0, sizeof(endpoint->kvmControl));
    memset(&endpoint->kvmEvent, 0, sizeof(endpoint->kvmEvent));
    memset(&endpoint->kvmAck, 0, sizeof(endpoint->kvmAck));
    memset(&endpoint->kvmMenuStatus, 0, sizeof(endpoint->kvmMenuStatus));
    endpoint->kvmControlPending = 0u;
    endpoint->kvmEventPending = 0u;
    endpoint->kvmAckReady = 0u;
    endpoint->kvmMenuValid = 0u;
    endpoint->kvmControlArmed = 0u;
    endpoint->kvmMenuTickMs = 0u;
}

static void clearPeerState(endpointPrivate *endpoint)
{
    endpoint->status.protocolCompatible = 0u;
    endpoint->status.planningCompatible = 0u;
    endpoint->status.algorithmsReady = 0u;
    endpoint->status.configCompatible = 0u;
    endpoint->status.configAckStatus = OBSERVER_LINK_CONFIG_NONE;
    endpoint->status.configAckReason = OBSERVER_LINK_REJECT_NONE;
    endpoint->status.configAckDesiredMode = 0xFFu;
    endpoint->status.configAckRevision = 0u;
    endpoint->status.configAckHash = 0u;
    endpoint->status.configAckTickMs = 0u;
    endpoint->status.appliedMode = 0xFFu;
    endpoint->status.peerCapabilities = 0u;
    memset(&endpoint->status.peerDiagnostics, 0,
        sizeof(endpoint->status.peerDiagnostics));
    endpoint->status.peerDiagnosticsTickMs = 0u;
    endpoint->status.healthValid = 0u;
    memset(&endpoint->status.health, 0, sizeof(endpoint->status.health));
    endpoint->status.healthTickMs = 0u;
    clearKvmState(endpoint);
    memset(&endpoint->viewOverlay, 0, sizeof(endpoint->viewOverlay));
    endpoint->viewOverlayTickMs = 0u;
    endpoint->viewOverlayPending = 0u;
    clearParamPeerState(endpoint);
    clearPlanningState(endpoint);
}

static void invalidateConfig(endpointPrivate *endpoint)
{
    endpoint->status.configProviderValid = 0u;
    endpoint->status.configCompatible = 0u;
    endpoint->status.configAckStatus = OBSERVER_LINK_CONFIG_NONE;
    endpoint->status.configAckReason = OBSERVER_LINK_REJECT_NONE;
    endpoint->status.configAckDesiredMode = 0xFFu;
    endpoint->status.configAckRevision = 0u;
    endpoint->status.configAckHash = 0u;
    endpoint->status.configAckTickMs = 0u;
    clearPlanningState(endpoint);
}

static uint8_t syncConfig(endpointPrivate *endpoint)
{
    observerLinkSharedConfig next;
    uint8_t identityChanged;

    memset(&next, 0, sizeof(next));
    if ((endpoint->descriptor.configProvider(
             endpoint->descriptor.configProviderContext,
             endpoint->descriptor.sourceId,
             &next) == 0u) ||
        (next.sourceId != endpoint->descriptor.sourceId) ||
        (next.revision == 0u) ||
        (next.hash != observerLinkSharedConfigHash(&next)) ||
        (observerLinkSharedConfigIsValid(&next) == 0u))
    {
        invalidateConfig(endpoint);
        return 0u;
    }

    identityChanged = (uint8_t) ((endpoint->status.configProviderValid == 0u) ||
                                 (next.revision != endpoint->desired.revision) ||
                                 (next.hash != endpoint->desired.hash) ||
                                 (next.detectMode != endpoint->desired.detectMode) ||
                                 (next.sourceId != endpoint->desired.sourceId));
    endpoint->desired = next;
    endpoint->status.configProviderValid = 1u;
    endpoint->status.desiredRevision = next.revision;
    endpoint->status.desiredHash = next.hash;
    endpoint->status.desiredMode = next.detectMode;
    if (identityChanged != 0u)
    {
        endpoint->status.configCompatible = 0u;
        endpoint->status.configAckStatus = OBSERVER_LINK_CONFIG_NONE;
        endpoint->status.configAckReason = OBSERVER_LINK_REJECT_NONE;
        endpoint->status.configAckDesiredMode = 0xFFu;
        endpoint->status.configAckRevision = 0u;
        endpoint->status.configAckHash = 0u;
        endpoint->status.configAckTickMs = 0u;
        clearPlanningState(endpoint);
    }
    return 1u;
}

static uint8_t sendMessageBudgeted(endpointPrivate *endpoint,
    uint8_t type,
    const uint8_t *payload,
    uint16_t payloadLength,
    uint32_t tickMs,
    uint8_t controlLane)
{
    observerLinkFrame frame;
    uint8_t wire[OBSERVER_LINK_MAX_FRAME_BYTES];
    uint16_t wireLength;
    uint8_t *credits = (controlLane != 0u) ? &endpoint->txControlCredits : &endpoint->txDataCredits;

    if ((payloadLength > OBSERVER_LINK_MAX_PAYLOAD_BYTES) ||
        ((payloadLength != 0u) && (payload == NULL)) || (*credits == 0u))
    {
        return 0u;
    }
    memset(&frame, 0, sizeof(frame));
    frame.major = OBSERVER_LINK_PROTOCOL_MAJOR;
    frame.minor = OBSERVER_LINK_PROTOCOL_MINOR;
    frame.type = type;
    frame.payloadLength = payloadLength;
    frame.bootSession = endpoint->status.localSession;
    endpoint->packetSeq++;
    if (endpoint->packetSeq == 0u) endpoint->packetSeq = 1u;
    frame.packetSeq = endpoint->packetSeq;
    frame.tickMs = tickMs;
    if (payloadLength != 0u)
    {
        memcpy(frame.payload, payload, payloadLength);
    }
    wireLength = observerLinkEncodeFrame(&frame, wire, (uint16_t) sizeof(wire));
    if (wireLength == 0u)
    {
        endpoint->status.txFailures++;
        return 0u;
    }
    uart_write_buffer(ENDPOINT_UART(endpoint->descriptor.uart), wire, wireLength);
    (*credits)--;
    endpoint->status.txFrames++;
    return 1u;
}

static uint8_t sendMessage(endpointPrivate *endpoint, uint8_t type,
    const uint8_t *payload, uint16_t length, uint32_t tickMs)
{
    return sendMessageBudgeted(endpoint, type, payload, length, tickMs, 0u);
}

static uint8_t sendControlMessage(endpointPrivate *endpoint, uint8_t type,
    const uint8_t *payload, uint16_t length, uint32_t tickMs)
{
    return sendMessageBudgeted(endpoint, type, payload, length, tickMs, 1u);
}

static void handleHello(endpointPrivate *endpoint,
    const observerLinkFrame *frame)
{
    uint8_t role;
    uint32_t capabilities;
    uint32_t requiredAlgorithms = OBSERVER_LINK_CAP_BINARY_CC |
                                  OBSERVER_LINK_CAP_LEGACY_CANNY |
                                  OBSERVER_LINK_CAP_CONFIG_APPLY;
    uint32_t configRelevantCapabilities = requiredAlgorithms |
                                          OBSERVER_LINK_CAP_CONFIG_STAGING |
                                          OBSERVER_LINK_CAP_PLANNING_TRACKS |
                                          OBSERVER_LINK_CAP_CAMERA_CONTROL |
                                          OBSERVER_LINK_CAP_CONTROL_STATUS;
    uint8_t protocolCompatible;
    uint8_t planningCompatible;
    uint8_t algorithmsReady;

    if ((observerLinkDecodeHello(frame->payload, frame->payloadLength,
             &role, &capabilities) == 0u) ||
        (role != endpoint->descriptor.expectedRole))
    {
        clearPeerState(endpoint);
        return;
    }
    protocolCompatible = (uint8_t) ((frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                    (frame->payload[2] == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                    ((capabilities & OBSERVER_LINK_CAP_CONFIG_STAGING) != 0u));
    algorithmsReady = (uint8_t) ((capabilities & requiredAlgorithms) == requiredAlgorithms);
    planningCompatible = (uint8_t) ((protocolCompatible != 0u) &&
                                    ((capabilities & OBSERVER_LINK_CAP_PLANNING_TRACKS) != 0u) &&
                                    ((capabilities & OBSERVER_LINK_CAP_CAMERA_CONTROL) != 0u) &&
                                    ((capabilities & OBSERVER_LINK_CAP_CONTROL_STATUS) != 0u));
    if ((((capabilities ^ endpoint->status.peerCapabilities) &
             configRelevantCapabilities) != 0u) ||
        (protocolCompatible == 0u) || (algorithmsReady == 0u))
    {
        endpoint->status.configCompatible = 0u;
    }
    endpoint->status.peerCapabilities = capabilities;
    endpoint->status.protocolCompatible = protocolCompatible;
    endpoint->status.planningCompatible = planningCompatible;
    endpoint->status.algorithmsReady = algorithmsReady;
    if (planningCompatible == 0u) clearPlanningState(endpoint);
    if (kvmEligible(endpoint) == 0u) clearKvmState(endpoint);
    if (paramSyncEligible(endpoint) == 0u) clearParamPeerState(endpoint);
}

static void handleAck(endpointPrivate *endpoint,
    const observerLinkFrame *frame,
    uint32_t tickMs)
{
    observerLinkConfigAck ack;

    if ((observerLinkDecodeConfigAck(frame->payload, frame->payloadLength,
             &ack) == 0u) ||
        (ack.ownerSession != endpoint->status.localSession))
    {
        return;
    }
    endpoint->status.configAckStatus = ack.status;
    endpoint->status.configAckReason = ack.reason;
    endpoint->status.configAckDesiredMode = ack.desiredMode;
    endpoint->status.configAckRevision = ack.revision;
    endpoint->status.configAckHash = ack.hash;
    endpoint->status.appliedMode = ack.appliedMode;
    endpoint->status.configAckTickMs = tickMs;
    endpoint->status.configCompatible = (uint8_t) ((endpoint->status.configProviderValid != 0u) &&
                                                   (endpoint->status.online != 0u) &&
                                                   (endpoint->status.protocolCompatible != 0u) &&
                                                   (endpoint->status.algorithmsReady != 0u) &&
                                                   (ack.status == OBSERVER_LINK_CONFIG_APPLIED) &&
                                                   (ack.reason == OBSERVER_LINK_REJECT_NONE) &&
                                                   (ack.revision == endpoint->desired.revision) &&
                                                   (ack.hash == endpoint->desired.hash) &&
                                                   (ack.desiredMode == endpoint->desired.detectMode) &&
                                                   (ack.appliedMode == endpoint->desired.detectMode));
    if (endpoint->status.configCompatible == 0u) clearPlanningState(endpoint);
}

static uint8_t planningFragmentMatches(endpointPrivate *endpoint,
    const observerLinkPlanningTrackFragment *fragment)
{
    const observerLinkPlanningTrackSnapshot *build = &endpoint->planningBuild;
    return (uint8_t) ((build->valid != 0u) &&
                      (fragment->sourceId == build->sourceId) &&
                      (fragment->detectMode == build->detectMode) &&
                      (fragment->truncated == build->truncated) &&
                      (fragment->ownerSession == build->ownerSession) &&
                      (fragment->revision == build->revision) &&
                      (fragment->hash == build->hash) &&
                      (fragment->appFrameSeq == build->appFrameSeq) &&
                      (fragment->captureTickMs == build->captureTickMs) &&
                      (fragment->trackerFrameSeq == build->trackerFrameSeq) &&
                      (fragment->confirmedTotal == build->confirmedTotal) &&
                      (fragment->freshTotal == build->freshTotal) &&
                      (fragment->freshLeft == build->freshLeft) &&
                      (fragment->freshRight == build->freshRight) &&
                      (fragment->retainedCount == build->retainedCount));
}

static void startPlanningBuild(endpointPrivate *endpoint,
    const observerLinkPlanningTrackFragment *fragment)
{
    observerLinkPlanningTrackSnapshot *build = &endpoint->planningBuild;
    memset(build, 0, sizeof(*build));
    build->valid = 1u;
    build->sourceId = fragment->sourceId;
    build->detectMode = fragment->detectMode;
    build->truncated = fragment->truncated;
    build->ownerSession = fragment->ownerSession;
    build->revision = fragment->revision;
    build->hash = fragment->hash;
    build->appFrameSeq = fragment->appFrameSeq;
    build->captureTickMs = fragment->captureTickMs;
    build->trackerFrameSeq = fragment->trackerFrameSeq;
    build->confirmedTotal = fragment->confirmedTotal;
    build->freshTotal = fragment->freshTotal;
    build->freshLeft = fragment->freshLeft;
    build->freshRight = fragment->freshRight;
    build->retainedCount = fragment->retainedCount;
    endpoint->planningBuildMask = 0u;
    endpoint->planningExpectedMask =
        (uint8_t) ((1u << fragment->fragmentCount) - 1u);
}

static uint8_t planningBuildIsValid(const endpointPrivate *endpoint)
{
    const observerLinkPlanningTrackSnapshot *build = &endpoint->planningBuild;
    uint8_t ordinaryRetained = 0u;
    uint8_t i;
    for (i = 0u; i < build->retainedCount; i++)
    {
        uint8_t j;
        if ((build->tracks[i].flags &
                OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED) == 0u)
            ordinaryRetained++;
        for (j = 0u; j < i; j++)
        {
            if (build->tracks[j].trackId == build->tracks[i].trackId)
                return 0u;
        }
    }
    return (uint8_t) ((ordinaryRetained <= endpoint->desired.maxBeacons) &&
                      (ordinaryRetained <= build->confirmedTotal));
}

static void handlePlanningFragment(endpointPrivate *endpoint,
    const observerLinkFrame *frame,
    uint32_t tickMs)
{
    observerLinkPlanningTrackFragment fragment;
    uint8_t bit;
    uint8_t i;
    uint8_t j;

    if ((frame->minor != OBSERVER_LINK_PROTOCOL_MINOR) ||
        (endpoint->status.planningCompatible == 0u) ||
        (endpoint->status.configCompatible == 0u) ||
        ((endpoint->status.peerCapabilities &
             OBSERVER_LINK_CAP_PLANNING_TRACKS) == 0u) ||
        (observerLinkDecodePlanningTrackFragment(frame->payload,
             frame->payloadLength, &fragment) == 0u) ||
        (fragment.sourceId != endpoint->descriptor.sourceId) ||
        (fragment.ownerSession != endpoint->status.localSession) ||
        (fragment.revision != endpoint->desired.revision) ||
        (fragment.hash != endpoint->desired.hash) ||
        (fragment.detectMode != endpoint->desired.detectMode))
    {
        endpoint->status.planningReassemblyDrops++;
        return;
    }
    if ((endpoint->planningPublishedValid != 0u) &&
        (observerLinkSequenceIsNewer(fragment.trackerFrameSeq,
             endpoint->planningPublished.trackerFrameSeq) == 0u)) return;
    if (endpoint->planningBuild.valid == 0u)
    {
        startPlanningBuild(endpoint, &fragment);
    }
    else if (observerLinkSequenceIsNewer(fragment.trackerFrameSeq,
                 endpoint->planningBuild.trackerFrameSeq) != 0u)
    {
        startPlanningBuild(endpoint, &fragment);
    }
    else if (fragment.trackerFrameSeq !=
             endpoint->planningBuild.trackerFrameSeq)
    {
        return;
    }
    else if (planningFragmentMatches(endpoint, &fragment) == 0u)
    {
        endpoint->status.planningReassemblyDrops++;
        memset(&endpoint->planningBuild, 0, sizeof(endpoint->planningBuild));
        endpoint->planningBuildMask = 0u;
        return;
    }
    bit = (uint8_t) (1u << fragment.fragmentIndex);
    if ((endpoint->planningBuildMask & bit) != 0u)
    {
        for (i = 0u; i < fragment.trackCount; i++)
        {
            if (memcmp(
                    &endpoint->planningBuild.tracks[fragment.firstTrack + i],
                    &fragment.tracks[i], sizeof(fragment.tracks[i])) != 0)
            {
                endpoint->status.planningReassemblyDrops++;
                memset(&endpoint->planningBuild, 0,
                    sizeof(endpoint->planningBuild));
                endpoint->planningBuildMask = 0u;
                return;
            }
        }
        return;
    }
    for (i = 0u; i < fragment.trackCount; i++)
    {
        for (j = 0u; j < endpoint->planningBuild.retainedCount; j++)
        {
            uint8_t ownerFragment = (uint8_t) (j / OBSERVER_LINK_PLANNING_TRACKS_PER_FRAGMENT);
            if (((endpoint->planningBuildMask &
                     (uint8_t) (1u << ownerFragment)) != 0u) &&
                (endpoint->planningBuild.tracks[j].trackId ==
                    fragment.tracks[i].trackId))
            {
                endpoint->status.planningReassemblyDrops++;
                memset(&endpoint->planningBuild, 0,
                    sizeof(endpoint->planningBuild));
                endpoint->planningBuildMask = 0u;
                return;
            }
        }
        endpoint->planningBuild.tracks[fragment.firstTrack + i] =
            fragment.tracks[i];
    }
    endpoint->planningBuildMask |= bit;
    if (endpoint->planningBuildMask == endpoint->planningExpectedMask)
    {
        if (planningBuildIsValid(endpoint) == 0u)
        {
            endpoint->status.planningReassemblyDrops++;
            memset(&endpoint->planningBuild, 0,
                sizeof(endpoint->planningBuild));
            endpoint->planningBuildMask = 0u;
            return;
        }
        endpoint->planningPublished = endpoint->planningBuild;
        endpoint->planningPublishedValid = 1u;
        endpoint->planningPublishedTickMs = tickMs;
        endpoint->planningTransportAgeMs =
            frame->tickMs - fragment.captureTickMs;
        endpoint->status.planningSnapshots++;
        memset(&endpoint->planningBuild, 0,
            sizeof(endpoint->planningBuild));
        endpoint->planningBuildMask = 0u;
    }
}

static void handleFrame(endpointPrivate *endpoint,
    const observerLinkFrame *frame,
    uint32_t tickMs)
{
    uint8_t qualifiedHello = (uint8_t) ((frame->type == OBSERVER_LINK_MSG_HELLO) &&
                                        (frame->major == OBSERVER_LINK_PROTOCOL_MAJOR) &&
                                        (frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                        (helloIdentifiesPeer(endpoint, frame) != 0u));
    uint8_t sessionDecision = observerLinkRxSessionClassify(
        endpoint->status.online, endpoint->status.peerSession,
        endpoint->rxPacketSeq, endpoint->rxPacketSeqPrimed,
        frame->bootSession, frame->packetSeq, qualifiedHello);
    if (sessionDecision == OBSERVER_LINK_RX_SESSION_REJECT) return;
    if (sessionDecision == OBSERVER_LINK_RX_SESSION_REBIND)
    {
        endpoint->status.peerSession = frame->bootSession;
        endpoint->rxPacketSeqPrimed = 0u;
        clearPeerState(endpoint);
    }
    endpoint->rxPacketSeq = frame->packetSeq;
    endpoint->rxPacketSeqPrimed = 1u;
    endpoint->status.lastValidRxTickMs = tickMs;
    endpoint->status.online = 1u;
    endpoint->status.rxFrames++;

    if ((frame->major != OBSERVER_LINK_PROTOCOL_MAJOR) ||
        (frame->minor != OBSERVER_LINK_PROTOCOL_MINOR))
    {
        clearPeerState(endpoint);
        return;
    }
    if (frame->type == OBSERVER_LINK_MSG_HELLO)
    {
        handleHello(endpoint, frame);
    }
    else if (frame->type == OBSERVER_LINK_MSG_CONFIG_ACK)
    {
        handleAck(endpoint, frame, tickMs);
    }
    else if (frame->type == OBSERVER_LINK_MSG_DIAGNOSTICS)
    {
        if (observerLinkDecodeDiagnostics(frame->payload, frame->payloadLength,
                &endpoint->status.peerDiagnostics) != 0u)
        {
            endpoint->status.peerDiagnosticsTickMs = tickMs;
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_HEALTH)
    {
        observerLinkHealth health;
        if ((observerLinkDecodeHealth(frame->payload, frame->payloadLength,
                 &health) != 0u) &&
            (health.sourceId == endpoint->descriptor.sourceId) &&
            (health.ownerSession == endpoint->status.localSession))
        {
            endpoint->status.health = health;
            endpoint->status.healthValid = 1u;
            endpoint->status.healthTickMs = tickMs;
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_KVM_ACK)
    {
        observerLinkKvmAck ack;
        if ((kvmEligible(endpoint) != 0u) &&
            (endpoint->kvmControlArmed != 0u) &&
            (observerLinkDecodeKvmAck(frame->payload, frame->payloadLength,
                 &ack) != 0u) &&
            (ack.target == endpoint->descriptor.kvmTarget) &&
            (ack.targetSession == endpoint->status.peerSession))
        {
            endpoint->kvmAck = ack;
            endpoint->kvmAckReady = 1u;
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_KVM_MENU_STATUS)
    {
        observerLinkKvmMenuStatus status;
        if ((kvmEligible(endpoint) != 0u) &&
            (endpoint->kvmControlArmed != 0u) &&
            (observerLinkDecodeKvmMenuStatus(frame->payload,
                 frame->payloadLength, &status) != 0u) &&
            (status.target == endpoint->descriptor.kvmTarget) &&
            (status.targetSession == endpoint->status.peerSession))
        {
            endpoint->kvmMenuStatus = status;
            endpoint->kvmMenuTickMs = tickMs;
            endpoint->kvmMenuValid = 1u;
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_PLANNING_TRACK_FRAGMENT)
    {
        handlePlanningFragment(endpoint, frame, tickMs);
    }
    else if ((frame->type == OBSERVER_LINK_MSG_PARAM_RESPONSE) &&
             (paramSyncEligible(endpoint) != 0u) &&
             (frame->payloadLength <= OBSERVER_LINK_MAX_PAYLOAD_BYTES))
    {
        memcpy(endpoint->paramResponse, frame->payload, frame->payloadLength);
        endpoint->paramResponseLength = frame->payloadLength;
        endpoint->paramResponseReady = 1u;
    }
    else if ((frame->type == OBSERVER_LINK_MSG_PARAM_GLOBAL_REQUEST) &&
             (paramSyncEligible(endpoint) != 0u) &&
             (observerParamGlobalRequestDecode(frame->payload,
                  frame->payloadLength, &endpoint->paramGlobalRequest) != 0u) &&
             (endpoint->paramGlobalRequest.origin == endpoint->descriptor.sourceId))
    {
        endpoint->paramGlobalRequestReady = 1u;
    }
}

static void pollHardwareRxErrors(endpointPrivate *endpoint)
{
#if defined(__ICCARM__)
    volatile stc_SCB_t *base = (volatile stc_SCB_t *) endpoint->descriptor.scb;
    uint32_t status;
    uint32_t errors;
    if (base == NULL) return;
    status = Cy_SCB_UART_GetRxFifoStatus(base);
    errors = status & CY_SCB_UART_RECEIVE_ERR;
    if (errors == 0u) return;
    if ((errors & CY_SCB_RX_INTR_UART_FRAME_ERROR) != 0u)
    {
        endpoint->status.localDiagnostics.rxFrameErrors++;
    }
    if ((errors & CY_SCB_RX_INTR_UART_PARITY_ERROR) != 0u)
    {
        endpoint->status.localDiagnostics.rxParityErrors++;
    }
    Cy_SCB_UART_ClearRxFifoStatus(base, errors);
#else
    (void) endpoint;
#endif
}

static void receiveFrames(endpointPrivate *endpoint, uint32_t tickMs)
{
    observerLinkFrame frame;
    uint16_t budget = OBSERVER_LINK_RX_BYTE_BUDGET;

    pollHardwareRxErrors(endpoint);
    while ((endpoint->rxTail != endpoint->rxHead) && (budget != 0u))
    {
        uint8_t byte = endpoint->rxRing[endpoint->rxTail];
        endpoint->rxTail =
            (uint16_t) ((endpoint->rxTail + 1u) & ENDPOINT_RX_RING_MASK);
        budget--;
        if (observerLinkParserFeed(&endpoint->parser, byte, &frame) != 0u)
        {
            handleFrame(endpoint, &frame, tickMs);
        }
    }
}

static uint8_t sendHello(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint8_t payload[8u];
    uint16_t length;
    uint32_t capabilities = OBSERVER_LINK_CAP_BINARY_CC |
                            OBSERVER_LINK_CAP_LEGACY_CANNY |
                            OBSERVER_LINK_CAP_CONFIG_STAGING |
                            OBSERVER_LINK_CAP_CONFIG_APPLY |
                            OBSERVER_LINK_CAP_KVM |
                            OBSERVER_LINK_CAP_MENU_STATUS |
                            OBSERVER_LINK_CAP_PLANNING_TRACKS |
                            OBSERVER_LINK_CAP_CAMERA_CONTROL |
                            OBSERVER_LINK_CAP_CONTROL_STATUS |
                            OBSERVER_LINK_CAP_VIEW_OVERLAY |
                            OBSERVER_LINK_CAP_PARAM_SYNC;
    if (observerLinkEncodeHello(OBSERVER_LINK_ROLE_CORE1,
            capabilities, payload, &length) == 0u) return 0u;
    return sendMessage(endpoint, OBSERVER_LINK_MSG_HELLO,
        payload, length, tickMs);
}

static void makeFailClosedControlStatus(observerLinkControlStatus *status)
{
    memset(status, 0, sizeof(*status));
    status->cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_RUN;
    status->flags = OBSERVER_LINK_CONTROL_FLAG_STATUS_VALID |
        OBSERVER_LINK_CONTROL_FLAG_REQUIRED_VISION;
    status->desiredTarget = OBSERVER_LINK_KVM_TARGET_NONE;
    status->ownerTarget = OBSERVER_LINK_KVM_TARGET_NONE;
}

static uint8_t sendHeartbeat(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_CORE1_HEARTBEAT_BYTES];
    uint16_t length;
    observerLinkControlStatus status = endpoint->controlStatus;

    status.detectMode = endpoint->desired.detectMode;
    status.protocolCompatible = endpoint->status.protocolCompatible;
    status.algorithmsReady = endpoint->status.algorithmsReady;
    status.configCompatible = endpoint->status.configCompatible;
    if (observerLinkEncodeControlStatus(&status, payload, &length) == 0u)
    {
        makeFailClosedControlStatus(&status);
        status.detectMode = endpoint->desired.detectMode;
        status.protocolCompatible = endpoint->status.protocolCompatible;
        status.algorithmsReady = endpoint->status.algorithmsReady;
        status.configCompatible = endpoint->status.configCompatible;
        if (observerLinkEncodeControlStatus(&status, payload, &length) == 0u)
        {
            endpoint->status.txFailures++;
            return 0u;
        }
    }
    endpoint->status.controlStatus = status;
    endpoint->status.cameraControlState = status.cameraControlState;
    return sendMessage(endpoint, OBSERVER_LINK_MSG_HEARTBEAT,
        payload, length, tickMs);
}

static uint8_t sendConfig(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_SHARED_CONFIG_BYTES];
    uint16_t length;
    if ((endpoint->status.configProviderValid == 0u) ||
        (observerLinkEncodeSharedConfig(&endpoint->desired,
             payload, &length) == 0u)) return 0u;
    return sendMessage(endpoint, OBSERVER_LINK_MSG_CONFIG_SNAPSHOT,
        payload, length, tickMs);
}

static uint8_t sendDiagnostics(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_DIAGNOSTICS_BYTES];
    uint16_t length;
    observerLinkDiagnostics diagnostics;
    endpoint->status.localDiagnostics.validFrames = endpoint->parser.validFrames;
    endpoint->status.localDiagnostics.crcErrors = endpoint->parser.crcErrors;
    endpoint->status.localDiagnostics.lengthErrors = endpoint->parser.lengthErrors;
    endpoint->status.localDiagnostics.versionErrors = endpoint->parser.versionErrors;
    endpoint->status.localDiagnostics.txDeferred = endpoint->status.txDeferred;
    diagnostics = endpoint->status.localDiagnostics;
    diagnostics.rxOverflowErrors += endpoint->rxRingOverflow;
    if (observerLinkEncodeDiagnostics(&diagnostics, payload, &length) == 0u)
    {
        return 0u;
    }
    return sendMessage(endpoint, OBSERVER_LINK_MSG_DIAGNOSTICS,
        payload, length, tickMs);
}

static uint8_t sendViewOverlay(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_VIEW_OVERLAY_BYTES];
    uint16_t length;
    if (observerLinkEncodeViewOverlay(&endpoint->viewOverlay,
            payload, &length) == 0u) return 0u;
    return sendMessage(endpoint, OBSERVER_LINK_MSG_VIEW_OVERLAY,
        payload, length, tickMs);
}

static uint8_t sendKvmControl(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_KVM_CONTROL_BYTES];
    uint16_t length;
    if (observerLinkEncodeKvmControl(&endpoint->kvmControl,
            payload, &length) == 0u) return 0u;
    return sendControlMessage(endpoint, OBSERVER_LINK_MSG_KVM_CONTROL,
        payload, length, tickMs);
}

static uint8_t sendKvmEvent(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_KVM_EVENT_BYTES];
    uint16_t length;
    if (observerLinkEncodeKvmEvent(&endpoint->kvmEvent,
            payload, &length) == 0u) return 0u;
    return sendControlMessage(endpoint, OBSERVER_LINK_MSG_KVM_EVENT,
        payload, length, tickMs);
}

static void refreshTxEpoch(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint32_t elapsedEpochs =
        (uint32_t) (tickMs - endpoint->txEpochTickMs) /
        OBSERVER_LINK_TX_EPOCH_MS;
    uint32_t credits;
    if (elapsedEpochs == 0u) return;
    endpoint->txEpochTickMs += elapsedEpochs * OBSERVER_LINK_TX_EPOCH_MS;
    credits = (uint32_t) endpoint->txDataCredits +
              elapsedEpochs * OBSERVER_LINK_TX_FRAMES_PER_EPOCH;
    endpoint->txDataCredits = (uint8_t) ((credits > OBSERVER_LINK_TX_DATA_CREDIT_CAP) ? OBSERVER_LINK_TX_DATA_CREDIT_CAP : credits);
    credits = (uint32_t) endpoint->txControlCredits +
              elapsedEpochs * OBSERVER_LINK_TX_CONTROL_FRAMES_PER_EPOCH;
    endpoint->txControlCredits = (uint8_t) ((credits > OBSERVER_LINK_TX_CONTROL_CREDIT_CAP) ? OBSERVER_LINK_TX_CONTROL_CREDIT_CAP : credits);
}

static void serviceControlTransmit(endpointPrivate *endpoint, uint32_t tickMs)
{
    if (kvmEligible(endpoint) == 0u)
    {
        clearKvmState(endpoint);
        return;
    }
    refreshTxEpoch(endpoint, tickMs);
    while (endpoint->txControlCredits != 0u)
    {
        if ((endpoint->kvmControlPending != 0u) &&
            (sendKvmControl(endpoint, tickMs) != 0u))
        {
            endpoint->kvmControlPending = 0u;
            continue;
        }
        if ((endpoint->kvmEventPending != 0u) &&
            (sendKvmEvent(endpoint, tickMs) != 0u))
        {
            endpoint->kvmEventPending = 0u;
            continue;
        }
        break;
    }
}

static uint8_t transmitOne(endpointPrivate *endpoint,
    uint32_t tickMs,
    uint32_t configPeriod)
{
    if (((endpoint->status.online == 0u) ||
            (endpoint->status.protocolCompatible == 0u)) &&
        ((uint32_t) (tickMs - endpoint->lastHelloTickMs) >=
            ENDPOINT_HELLO_PERIOD_MS) &&
        (sendHello(endpoint, tickMs) != 0u))
    {
        endpoint->lastHelloTickMs = tickMs;
        return 1u;
    }
    if (((uint32_t) (tickMs - endpoint->lastHeartbeatTickMs) >=
            ENDPOINT_HEARTBEAT_PERIOD_MS) &&
        (sendHeartbeat(endpoint, tickMs) != 0u))
    {
        endpoint->lastHeartbeatTickMs = tickMs;
        return 1u;
    }
    if ((endpoint->status.protocolCompatible != 0u) &&
        (endpoint->status.configProviderValid != 0u) &&
        ((uint32_t) (tickMs - endpoint->lastConfigTickMs) >= configPeriod) &&
        (sendConfig(endpoint, tickMs) != 0u))
    {
        endpoint->lastConfigTickMs = tickMs;
        return 1u;
    }
    if (((uint32_t) (tickMs - endpoint->lastHelloTickMs) >=
            ENDPOINT_HELLO_PERIOD_MS) &&
        (sendHello(endpoint, tickMs) != 0u))
    {
        endpoint->lastHelloTickMs = tickMs;
        return 1u;
    }
    if (((uint32_t) (tickMs - endpoint->lastDiagTickMs) >=
            ENDPOINT_DIAG_PERIOD_MS) &&
        (sendDiagnostics(endpoint, tickMs) != 0u))
    {
        endpoint->lastDiagTickMs = tickMs;
        return 1u;
    }
    if ((endpoint->viewOverlayPending != 0u) &&
        ((endpoint->status.peerCapabilities &
             OBSERVER_LINK_CAP_VIEW_OVERLAY) != 0u) &&
        (sendViewOverlay(endpoint, tickMs) != 0u))
    {
        endpoint->viewOverlayPending = 0u;
        return 1u;
    }
    /* 参数同步严格位于心跳、配置、诊断和业务数据之后。 */
    if ((endpoint->paramRequestPending != 0u) &&
        (paramSyncEligible(endpoint) != 0u) &&
        (sendMessage(endpoint, OBSERVER_LINK_MSG_PARAM_REQUEST,
             endpoint->paramRequest, endpoint->paramRequestLength, tickMs) != 0u))
    {
        endpoint->paramRequestPending = 0u;
        return 1u;
    }
    if ((endpoint->paramGlobalStatePending != 0u) &&
        (paramSyncEligible(endpoint) != 0u))
    {
        uint8_t payload[OBSERVER_PARAM_GLOBAL_STATE_BYTES];
        uint16_t length;
        if ((observerParamGlobalStateEncode(&endpoint->paramGlobalState,
                  payload, &length) != 0u) &&
            (sendMessage(endpoint, OBSERVER_LINK_MSG_PARAM_GLOBAL_STATE,
                  payload, length, tickMs) != 0u))
        {
            endpoint->paramGlobalStatePending = 0u;
            return 1u;
        }
    }
    return 0u;
}

static uint8_t transmitWorkPending(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint32_t configPeriod = (endpoint->status.configCompatible != 0u) ? ENDPOINT_CONFIG_REFRESH_MS : ENDPOINT_CONFIG_PERIOD_MS;
    return (uint8_t) ((endpoint->viewOverlayPending != 0u) ||
                      (endpoint->paramRequestPending != 0u) ||
                      (endpoint->paramGlobalStatePending != 0u) ||
                      ((uint32_t) (tickMs - endpoint->lastHeartbeatTickMs) >=
                          ENDPOINT_HEARTBEAT_PERIOD_MS) ||
                      ((uint32_t) (tickMs - endpoint->lastHelloTickMs) >=
                          ENDPOINT_HELLO_PERIOD_MS) ||
                      ((endpoint->status.protocolCompatible != 0u) &&
                          (endpoint->status.configProviderValid != 0u) &&
                          ((uint32_t) (tickMs - endpoint->lastConfigTickMs) >= configPeriod)) ||
                      ((uint32_t) (tickMs - endpoint->lastDiagTickMs) >=
                          ENDPOINT_DIAG_PERIOD_MS));
}

uint8_t observerLinkCore1EndpointQueueParamRequest(
    observerLinkCore1EndpointContext *context, const uint8_t *payload,
    uint16_t length)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint == NULL) || (payload == NULL) || (length == 0u) ||
        (length > OBSERVER_LINK_MAX_PAYLOAD_BYTES) || (endpoint->paramRequestPending != 0u) ||
        (paramSyncEligible(endpoint) == 0u)) return 0u;
    memcpy(endpoint->paramRequest, payload, length);
    endpoint->paramRequestLength = length;
    endpoint->paramRequestPending = 1u;
    return 1u;
}

uint8_t observerLinkCore1EndpointQueueParamGlobalState(
    observerLinkCore1EndpointContext *context,
    const paramSyncGlobalState *state)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint == NULL) || (state == NULL) ||
        (paramSyncGlobalStateIsValid(state) == 0u) ||
        (paramSyncEligible(endpoint) == 0u)) return 0u;
    endpoint->paramGlobalState = *state;
    endpoint->paramGlobalStatePending = 1u;
    return 1u;
}

uint8_t observerLinkCore1EndpointTakeParamGlobalRequest(
    observerLinkCore1EndpointContext *context,
    paramSyncGlobalRequest *request)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint == NULL) || (request == NULL) ||
        (endpoint->paramGlobalRequestReady == 0u)) return 0u;
    if ((paramSyncEligible(endpoint) == 0u) ||
        (paramSyncGlobalRequestIsValid(&endpoint->paramGlobalRequest) == 0u))
    {
        memset(&endpoint->paramGlobalRequest, 0,
            sizeof(endpoint->paramGlobalRequest));
        endpoint->paramGlobalRequestReady = 0u;
        return 0u;
    }
    *request = endpoint->paramGlobalRequest;
    endpoint->paramGlobalRequestReady = 0u;
    return 1u;
}

uint8_t observerLinkCore1EndpointTakeParamResponse(
    observerLinkCore1EndpointContext *context, uint8_t *payload,
    uint16_t capacity, uint16_t *length)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint == NULL) || (payload == NULL) || (length == NULL) ||
        (endpoint->paramResponseReady == 0u) ||
        (paramSyncEligible(endpoint) == 0u) ||
        (capacity < endpoint->paramResponseLength))
    {
        if (endpoint != NULL && paramSyncEligible(endpoint) == 0u)
        {
            memset(endpoint->paramResponse, 0, sizeof(endpoint->paramResponse));
            endpoint->paramResponseLength = 0u;
            endpoint->paramResponseReady = 0u;
        }
        return 0u;
    }
    memcpy(payload, endpoint->paramResponse, endpoint->paramResponseLength);
    *length = endpoint->paramResponseLength;
    endpoint->paramResponseReady = 0u;
    return 1u;
}

static void serviceTransmit(endpointPrivate *endpoint, uint32_t tickMs)
{
    uint32_t configPeriod = (endpoint->status.configCompatible != 0u) ? ENDPOINT_CONFIG_REFRESH_MS : ENDPOINT_CONFIG_PERIOD_MS;
    refreshTxEpoch(endpoint, tickMs);
    while ((endpoint->txDataCredits != 0u) &&
           (transmitOne(endpoint, tickMs, configPeriod) != 0u))
    {
    }
    if ((transmitWorkPending(endpoint, tickMs) != 0u) &&
        (endpoint->txDataCredits == 0u) &&
        (endpoint->lastDeferredTickMs != tickMs))
    {
        endpoint->lastDeferredTickMs = tickMs;
        endpoint->status.txDeferred++;
    }
}

uint8_t observerLinkCore1EndpointInit(observerLinkCore1EndpointContext *context,
    const observerLinkCore1EndpointDescriptor *descriptor,
    uint32_t tickMs)
{
    endpointPrivate *endpoint;
    if ((context == NULL) || (descriptorIsValid(descriptor) == 0u)) return 0u;
    memset(context, 0, sizeof(*context));
    endpoint = privateFromContext(context);
    endpoint->magic = ENDPOINT_MAGIC;
    endpoint->descriptor = *descriptor;
    endpoint->status.sourceId = descriptor->sourceId;
    endpoint->status.localSession = makeBootSession(tickMs);
    endpoint->status.appliedMode = 0xFFu;
    endpoint->status.configAckDesiredMode = 0xFFu;
    endpoint->status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_RUN;
    observerLinkParserInit(&endpoint->parser);
    endpoint->lastHelloTickMs = tickMs - ENDPOINT_HELLO_PERIOD_MS;
    endpoint->lastHeartbeatTickMs = tickMs - ENDPOINT_HEARTBEAT_PERIOD_MS;
    endpoint->lastConfigTickMs = tickMs - ENDPOINT_CONFIG_PERIOD_MS;
    endpoint->lastDiagTickMs = tickMs - ENDPOINT_DIAG_PERIOD_MS;
    endpoint->lastDeferredTickMs = tickMs - 1u;
    endpoint->txEpochTickMs = tickMs;
    endpoint->txDataCredits = OBSERVER_LINK_TX_FRAMES_PER_EPOCH;
    endpoint->txControlCredits = OBSERVER_LINK_TX_CONTROL_FRAMES_PER_EPOCH;
    makeFailClosedControlStatus(&endpoint->controlStatus);
    endpoint->status.controlStatus = endpoint->controlStatus;
    (void) syncConfig(endpoint);
    uart_init(ENDPOINT_UART(descriptor->uart), OBSERVER_LINK_UART_BAUDRATE,
        ENDPOINT_TX_PIN(descriptor->txPin), ENDPOINT_RX_PIN(descriptor->rxPin));
    uart_rx_interrupt(ENDPOINT_UART(descriptor->uart), 1u);
    return 1u;
}

void observerLinkCore1EndpointRxIsr(observerLinkCore1EndpointContext *context)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    uint8_t byte;
    if (endpoint == NULL) return;
    while (uart_query_byte(ENDPOINT_UART(endpoint->descriptor.uart),
               &byte) != 0u)
    {
        uint16_t next =
            (uint16_t) ((endpoint->rxHead + 1u) & ENDPOINT_RX_RING_MASK);
        if (next == endpoint->rxTail)
        {
            endpoint->rxRingOverflow++;
            continue;
        }
        endpoint->rxRing[endpoint->rxHead] = byte;
        publishBarrier();
        endpoint->rxHead = next;
    }
}

void observerLinkCore1EndpointPoll(observerLinkCore1EndpointContext *context,
    uint32_t tickMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if (endpoint == NULL) return;
    (void) syncConfig(endpoint);
    receiveFrames(endpoint, tickMs);
    if ((endpoint->status.online != 0u) &&
        ((uint32_t) (tickMs - endpoint->status.lastValidRxTickMs) >=
            ENDPOINT_TIMEOUT_MS))
    {
        endpoint->status.online = 0u;
        endpoint->rxPacketSeqPrimed = 0u;
        clearPeerState(endpoint);
    }
    if ((endpoint->viewOverlayPending != 0u) &&
        (((uint32_t) (tickMs - endpoint->viewOverlayTickMs) >
             ENDPOINT_OVERLAY_MAX_AGE_MS) ||
            ((endpoint->status.online != 0u) &&
                (endpoint->status.protocolCompatible != 0u) &&
                ((endpoint->status.peerCapabilities &
                     OBSERVER_LINK_CAP_VIEW_OVERLAY) == 0u))))
    {
        endpoint->viewOverlayPending = 0u;
    }
    serviceControlTransmit(endpoint, tickMs);
    serviceTransmit(endpoint, tickMs);
}

void observerLinkCore1EndpointDrainRx(observerLinkCore1EndpointContext *context,
    uint32_t tickMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if (endpoint != NULL) receiveFrames(endpoint, tickMs);
}

void observerLinkCore1EndpointFlushControl(
    observerLinkCore1EndpointContext *context,
    uint32_t tickMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if (endpoint != NULL) serviceControlTransmit(endpoint, tickMs);
}

void observerLinkCore1EndpointFlushTx(observerLinkCore1EndpointContext *context,
    uint32_t tickMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if (endpoint != NULL) serviceTransmit(endpoint, tickMs);
}

void observerLinkCore1EndpointGetStatus(
    observerLinkCore1EndpointContext *context,
    observerLinkCore1EndpointStatus *status)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if (status == NULL) return;
    memset(status, 0, sizeof(*status));
    if (endpoint == NULL) return;
    endpoint->status.localDiagnostics.validFrames = endpoint->parser.validFrames;
    endpoint->status.localDiagnostics.crcErrors = endpoint->parser.crcErrors;
    endpoint->status.localDiagnostics.lengthErrors = endpoint->parser.lengthErrors;
    endpoint->status.localDiagnostics.versionErrors = endpoint->parser.versionErrors;
    endpoint->status.localDiagnostics.txDeferred = endpoint->status.txDeferred;
    *status = endpoint->status;
    status->localDiagnostics.rxOverflowErrors += endpoint->rxRingOverflow;
}

void observerLinkCore1EndpointFencePlanningFacts(
    observerLinkCore1EndpointContext *context)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if (endpoint == NULL) return;
    clearPlanningState(endpoint);
    memset(&endpoint->viewOverlay, 0, sizeof(endpoint->viewOverlay));
    endpoint->viewOverlayTickMs = 0u;
    endpoint->viewOverlayPending = 0u;
}

uint8_t observerLinkCore1EndpointSyncConfig(
    observerLinkCore1EndpointContext *context)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    return (endpoint != NULL) ? syncConfig(endpoint) : 0u;
}

void observerLinkCore1EndpointPublishControlStatus(
    observerLinkCore1EndpointContext *context,
    const observerLinkControlStatus *status,
    uint32_t tickMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    uint8_t payload[OBSERVER_LINK_CORE1_HEARTBEAT_BYTES];
    uint16_t length;
    if ((endpoint == NULL) || (status == NULL) ||
        (observerLinkEncodeControlStatus(status, payload, &length) == 0u))
    {
        if (endpoint != NULL)
        {
            makeFailClosedControlStatus(&endpoint->controlStatus);
            endpoint->status.controlStatus = endpoint->controlStatus;
            endpoint->status.cameraControlState =
                OBSERVER_LINK_CAMERA_CONTROL_RUN;
            endpoint->status.controlStatusTickMs = tickMs;
        }
        return;
    }
    endpoint->controlStatus = *status;
    endpoint->status.controlStatus = *status;
    endpoint->status.cameraControlState = status->cameraControlState;
    endpoint->status.controlStatusTickMs = tickMs;
}

uint8_t observerLinkCore1EndpointQueueViewOverlay(
    observerLinkCore1EndpointContext *context,
    const observerLinkViewOverlay *overlay,
    uint32_t tickMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    uint8_t payload[OBSERVER_LINK_VIEW_OVERLAY_BYTES];
    uint16_t length;
    if ((endpoint == NULL) || (overlay == NULL) ||
        (observerLinkEncodeViewOverlay(overlay, payload, &length) == 0u))
    {
        return 0u;
    }
    endpoint->viewOverlay = *overlay;
    endpoint->viewOverlayTickMs = tickMs;
    endpoint->viewOverlayPending = 1u;
    return 1u;
}

uint8_t observerLinkCore1EndpointQueueKvmControl(
    observerLinkCore1EndpointContext *context,
    const observerLinkKvmControl *control)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint == NULL) || (control == NULL) ||
        (kvmEligible(endpoint) == 0u) ||
        (control->target != endpoint->descriptor.kvmTarget) ||
        (control->targetSession != endpoint->status.peerSession)) return 0u;
    endpoint->kvmControl = *control;
    endpoint->kvmControlArmed = 1u;
    endpoint->kvmControlPending = 1u;
    return 1u;
}

uint8_t observerLinkCore1EndpointQueueKvmEvent(
    observerLinkCore1EndpointContext *context,
    const observerLinkKvmEvent *event)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint == NULL) || (event == NULL) ||
        (kvmEligible(endpoint) == 0u) ||
        (endpoint->kvmControlArmed == 0u) ||
        (event->target != endpoint->descriptor.kvmTarget) ||
        (event->targetSession != endpoint->status.peerSession)) return 0u;
    endpoint->kvmEvent = *event;
    endpoint->kvmEventPending = 1u;
    return 1u;
}

uint8_t observerLinkCore1EndpointTakeKvmAck(
    observerLinkCore1EndpointContext *context,
    observerLinkKvmAck *ack)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint != NULL) && (kvmEligible(endpoint) == 0u))
    {
        clearKvmState(endpoint);
        return 0u;
    }
    if ((endpoint == NULL) || (ack == NULL) ||
        (endpoint->kvmControlArmed == 0u) ||
        (endpoint->kvmAckReady == 0u) ||
        (endpoint->kvmAck.targetSession != endpoint->status.peerSession))
    {
        return 0u;
    }
    *ack = endpoint->kvmAck;
    endpoint->kvmAckReady = 0u;
    return 1u;
}

uint8_t observerLinkCore1EndpointGetKvmMenuStatus(
    observerLinkCore1EndpointContext *context,
    observerLinkKvmMenuStatus *status,
    uint32_t tickMs,
    uint32_t *ageMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    if ((endpoint != NULL) && (kvmEligible(endpoint) == 0u))
    {
        clearKvmState(endpoint);
        return 0u;
    }
    if ((endpoint == NULL) || (status == NULL) ||
        (endpoint->kvmControlArmed == 0u) ||
        (endpoint->kvmMenuValid == 0u) ||
        (endpoint->kvmMenuStatus.targetSession !=
            endpoint->status.peerSession)) return 0u;
    *status = endpoint->kvmMenuStatus;
    if (ageMs != NULL) *ageMs = tickMs - endpoint->kvmMenuTickMs;
    return 1u;
}

uint8_t observerLinkCore1EndpointGetPlanningTrackSnapshot(
    observerLinkCore1EndpointContext *context,
    observerLinkPlanningTrackSnapshot *snapshot,
    uint32_t tickMs,
    uint32_t timeoutMs,
    uint32_t *ageMs)
{
    endpointPrivate *endpoint = initializedPrivate(context);
    uint32_t age;
    if ((endpoint == NULL) || (snapshot == NULL) || (timeoutMs == 0u) ||
        (endpoint->planningPublishedValid == 0u) ||
        (endpoint->status.online == 0u) ||
        (endpoint->status.protocolCompatible == 0u) ||
        (endpoint->status.planningCompatible == 0u) ||
        (endpoint->status.configCompatible == 0u) ||
        ((endpoint->status.peerCapabilities &
             OBSERVER_LINK_CAP_PLANNING_TRACKS) == 0u) ||
        (endpoint->planningPublished.sourceId !=
            endpoint->descriptor.sourceId) ||
        (endpoint->planningPublished.ownerSession !=
            endpoint->status.localSession) ||
        (endpoint->planningPublished.revision != endpoint->desired.revision) ||
        (endpoint->planningPublished.hash != endpoint->desired.hash) ||
        (endpoint->planningPublished.detectMode !=
            endpoint->desired.detectMode)) return 0u;
    age = endpoint->planningTransportAgeMs +
          (tickMs - endpoint->planningPublishedTickMs);
    *snapshot = endpoint->planningPublished;
    if (ageMs != NULL) *ageMs = age;
    return (uint8_t) (age < timeoutMs);
}
