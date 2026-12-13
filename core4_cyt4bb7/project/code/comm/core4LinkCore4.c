#include "core4LinkCore4.h"

#include <string.h>

#include "core4CoreDataTransfer.h"
#include "paramSyncMailbox.h"
#include "cy_device_headers.h"
#include "pinMap.h"
#include "zf_driver_uart.h"
#if defined(__ICCARM__)
#include "scb/cy_scb_uart.h"

#if (CORE4_CORE1_UART_NUM != UART_5) ||            \
    (CORE4_CORE1_UART_RX_PIN != UART5_RX_P02_0) || \
    (CORE4_CORE1_UART_TX_PIN != UART5_TX_P02_1)
#error "Core4-Core1 link must use UART5 P02_0/P02_1"
#endif
#endif

#define OBSERVER_LINK_BAUDRATE (OBSERVER_LINK_UART_BAUDRATE)
#if OBSERVER_LINK_UART_BAUDRATE != 4000000u
#error "Core1-Core4 link baud contract requires 4 Mbps"
#endif
#define OBSERVER_LINK_RX_BUDGET     (OBSERVER_LINK_RX_BYTE_BUDGET)
#define OBSERVER_LINK_RX_RING_BYTES (2048u)
#define OBSERVER_LINK_RX_RING_MASK  (OBSERVER_LINK_RX_RING_BYTES - 1u)
#if (OBSERVER_LINK_RX_RING_BYTES & OBSERVER_LINK_RX_RING_MASK) != 0u
#error "Core1-Core4 RX ring must be a power of two"
#endif
#define OBSERVER_LINK_HELLO_PERIOD_MS     (500u)
#define OBSERVER_LINK_HEARTBEAT_PERIOD_MS (200u)
#define OBSERVER_LINK_DIAG_PERIOD_MS      (1000u)
#define OBSERVER_LINK_TIMEOUT_MS          (600u)
#define OBSERVER_LINK_PLANNING_BURST_MAX  (7u)
#define OBSERVER_LINK_PARAM_GLOBAL_RETRY_MS (50u)

static observerLinkParser g_parser;
static core4LinkCore4Status g_status;
static observerLinkSharedConfig g_staged;
static observerLinkConfigAck g_pendingAck;
static uint8_t g_stagedValid;
static uint8_t g_ackPending;
static uint32_t g_packetSeq;
static uint32_t g_rxPacketSeq;
static uint8_t g_rxPacketSeqPrimed;
static uint8_t g_uartInitialized;
static uint32_t g_lastHelloTickMs;
static uint32_t g_lastHeartbeatTickMs;
static uint32_t g_lastDiagTickMs;
static uint32_t g_lastDeferredTickMs;
static uint32_t g_txEpochTickMs;
static uint8_t g_txDataCredits;
static uint8_t g_txControlCredits;
static uint8_t g_planningBurstCount;
static observerLinkKvmControl g_kvmControl;
static observerLinkKvmEvent g_kvmEvent;
static observerLinkKvmAck g_kvmAck;
static observerLinkKvmMenuStatus g_kvmMenuStatus;
static uint8_t g_kvmControlReady;
static uint8_t g_kvmEventReady;
static uint8_t g_kvmAckPending;
static uint8_t g_kvmMenuPending;
static uint8_t g_visionReady;
static observerLinkPlanningTrackSnapshot g_planningActive;
static observerLinkPlanningTrackSnapshot g_planningLatest;
static uint8_t g_planningActiveValid;
static uint8_t g_planningLatestValid;
static uint8_t g_planningFragmentIndex;
static observerLinkHealth g_health;
static uint8_t g_healthPending;
static volatile uint16_t g_rxHead;
static volatile uint16_t g_rxTail;
static uint8_t g_rxRing[OBSERVER_LINK_RX_RING_BYTES];
static volatile uint32_t g_rxRingOverflow;
static paramSyncMailboxRequest g_paramAssembly;
static paramSyncMailboxResponse g_paramResponse;
static observerParamFrame g_paramReply;
static uint32_t g_paramRequestSequence;
static uint16_t g_paramExpectedBytes, g_paramReceivedBytes;
static uint8_t g_paramAssemblyActive, g_paramResponseValid, g_paramReplyPending;
static uint32_t g_paramOwnerBoot, g_paramOwnerResponseSequence;
static uint32_t g_paramOwnerDeadlineMs, g_paramLastTickMs;
static uint8_t g_paramOwnerBootPrimed, g_paramWaitingOwner;
static paramSyncGlobalState g_paramGlobalState;
static paramSyncGlobalState g_paramGlobalRouteFailure;
static paramSyncGlobalRequest g_paramGlobalRequest;
static uint32_t g_paramGlobalRequestLastSendMs, g_paramGlobalStateLastRxMs;
static uint8_t g_paramGlobalStateReady, g_paramGlobalStateValid;
static uint8_t g_paramGlobalRouteFailureReady, g_paramGlobalRequestPending;

static void failPendingParamGlobalRequest(uint8_t error)
{
    paramSyncGlobalState failure;
    uint32_t sequence;
    if (g_paramGlobalRequestPending == 0u) return;
    memset(&failure, 0, sizeof(failure));
    failure.coordinatorBootGeneration =
        (g_paramGlobalState.coordinatorBootGeneration != 0u) ?
            g_paramGlobalState.coordinatorBootGeneration :
            g_paramGlobalRequest.producerBootGeneration;
    sequence = g_paramGlobalState.sequence + 1u;
    if (sequence == 0u) sequence = 1u;
    failure.sequence = sequence;
    failure.requestBootGeneration =
        g_paramGlobalRequest.producerBootGeneration;
    failure.requestSequence = g_paramGlobalRequest.sequence;
    failure.origin = g_paramGlobalRequest.origin;
    failure.action = g_paramGlobalRequest.action;
    failure.slot = g_paramGlobalRequest.slot;
    failure.phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
    failure.target = OBSERVER_LINK_SOURCE_CORE4;
    failure.error = error;
    failure.flags = PARAM_SYNC_GLOBAL_FLAG_TERMINAL;
    if (paramSyncGlobalStateIsValid(&failure) != 0u)
    {
        g_paramGlobalRouteFailure = failure;
        g_paramGlobalRouteFailureReady = 1u;
    }
    g_paramGlobalRequestPending = 0u;
}

static void invalidateParamGlobalRoute(void)
{
    failPendingParamGlobalRequest(PARAM_SYNC_GLOBAL_ERROR_ROUTE);
    g_paramGlobalStateValid = 0u;
    g_paramGlobalStateReady = 0u;
}

static uint8_t paramGlobalRouteReady(uint32_t tickMs)
{
    return (uint8_t) (g_status.online != 0u &&
        g_status.protocolCompatible != 0u &&
        (g_status.peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) != 0u &&
        g_paramGlobalStateValid != 0u &&
        (uint32_t) (tickMs - g_paramGlobalStateLastRxMs) <
            CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS);
}

static uint8_t paramGlobalBusyError(const paramSyncGlobalState *state)
{
    if ((state->flags & PARAM_SYNC_GLOBAL_FLAG_RECOVERY) != 0u)
        return PARAM_SYNC_GLOBAL_ERROR_RECOVERY;
    if (state->readyMask != PARAM_SYNC_GLOBAL_TARGET_MASK)
        return PARAM_SYNC_GLOBAL_ERROR_INCOMPLETE;
    if ((state->flags & (PARAM_SYNC_GLOBAL_FLAG_BUSY |
                         PARAM_SYNC_GLOBAL_FLAG_TERMINAL)) != 0u)
        return PARAM_SYNC_GLOBAL_ERROR_BUSY;
    return PARAM_SYNC_GLOBAL_ERROR_ROUTE;
}

static void clearControlStatus(void)
{
    memset(&g_status.controlStatus, 0, sizeof(g_status.controlStatus));
    g_status.controlStatus.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_SAFE;
    g_status.cameraControlState = OBSERVER_LINK_CAMERA_CONTROL_SAFE;
    g_status.cameraControlValid = 0u;
    g_status.controlStatusValid = 0u;
    g_status.cameraControlTickMs = 0u;
}

static uint8_t helloIdentifiesCore1(const observerLinkFrame *frame)
{
    uint8_t role;
    uint32_t capabilities;
    const uint32_t required = OBSERVER_LINK_CAP_BINARY_CC |
                              OBSERVER_LINK_CAP_LEGACY_CANNY |
                              OBSERVER_LINK_CAP_CONFIG_STAGING |
                              OBSERVER_LINK_CAP_PLANNING_TRACKS |
                              OBSERVER_LINK_CAP_CAMERA_CONTROL |
                              OBSERVER_LINK_CAP_CONTROL_STATUS;
    return (uint8_t) ((frame->major == OBSERVER_LINK_PROTOCOL_MAJOR) &&
                      (frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
                      (observerLinkDecodeHello(frame->payload, frame->payloadLength,
                           &role, &capabilities) != 0u) &&
                      (role == OBSERVER_LINK_ROLE_CORE1) &&
                      ((capabilities & required) == required));
}

static void clearViewOverlay(void)
{
    memset(&g_status.viewOverlay, 0, sizeof(g_status.viewOverlay));
    g_status.viewOverlayValid = 0u;
    g_status.viewOverlayTickMs = 0u;
}

#if defined(__ICCARM__)
__no_init uint32_t core4LinkCore4BootCounter;
__no_init uint32_t core4LinkCore4BootCounterInverse;
#define g_bootCounter        core4LinkCore4BootCounter
#define g_bootCounterInverse core4LinkCore4BootCounterInverse
#else
static uint32_t g_bootCounter;
static uint32_t g_bootCounterInverse;
#endif

static uint32_t makeBootSession(uint32_t tickMs)
{
    uint32_t session;
    (void) tickMs;
    if (g_bootCounterInverse != ~g_bootCounter)
    {
        g_bootCounter = 0u;
    }
    g_bootCounter++;
    if (g_bootCounter == 0u) g_bootCounter = 1u;
    g_bootCounterInverse = ~g_bootCounter;
    session = g_bootCounter;
    return session;
}

static void clearOwnerState(uint32_t ownerSession)
{
    invalidateParamGlobalRoute();
    memset(&g_staged, 0, sizeof(g_staged));
    memset(&g_pendingAck, 0, sizeof(g_pendingAck));
    g_stagedValid = 0u;
    g_ackPending = 0u;
    g_status.ownerSession = ownerSession;
    g_status.configStatus = OBSERVER_LINK_CONFIG_NONE;
    g_status.configReason = OBSERVER_LINK_REJECT_NONE;
    g_status.stagedMode = 0xFFu;
    g_status.appliedMode = 0xFFu;
    g_status.stagedRevision = 0u;
    g_status.stagedHash = 0u;
    g_status.appliedRevision = 0u;
    g_status.appliedHash = 0u;
    clearControlStatus();
    clearViewOverlay();
    memset(&g_status.peerDiagnostics, 0, sizeof(g_status.peerDiagnostics));
    g_status.peerDiagnosticsTickMs = 0u;
    g_kvmControlReady = 0u;
    g_kvmEventReady = 0u;
    g_kvmAckPending = 0u;
    g_kvmMenuPending = 0u;
    g_planningActiveValid = 0u;
    g_planningLatestValid = 0u;
    g_planningFragmentIndex = 0u;
    memset(&g_health, 0, sizeof(g_health));
    g_healthPending = 0u;
    g_paramAssemblyActive = 0u;
    g_paramResponseValid = 0u;
    g_paramReplyPending = 0u;
    g_paramWaitingOwner = 0u;
}

static uint8_t sendMessageBudgeted(uint8_t type,
    const uint8_t *payload,
    uint16_t payloadLength,
    uint32_t tickMs,
    uint8_t controlLane)
{
    observerLinkFrame frame;
    uint8_t wire[OBSERVER_LINK_MAX_FRAME_BYTES];
    uint16_t wireLength;

    if (controlLane != 0u)
    {
        if (g_txControlCredits == 0u) return 0u;
    }
    else if (g_txDataCredits == 0u)
    {
        return 0u;
    }

    if ((payloadLength > OBSERVER_LINK_MAX_PAYLOAD_BYTES) ||
        ((payloadLength != 0u) && (payload == NULL)))
    {
        g_status.txFailures++;
        return 0u;
    }
    memset(&frame, 0, sizeof(frame));
    frame.major = OBSERVER_LINK_PROTOCOL_MAJOR;
    frame.minor = OBSERVER_LINK_PROTOCOL_MINOR;
    frame.type = type;
    frame.payloadLength = payloadLength;
    frame.bootSession = g_status.localSession;
    g_packetSeq++;
    if (g_packetSeq == 0u) g_packetSeq = 1u;
    frame.packetSeq = g_packetSeq;
    frame.tickMs = tickMs;
    if (payloadLength != 0u)
    {
        memcpy(frame.payload, payload, payloadLength);
    }
    wireLength = observerLinkEncodeFrame(&frame, wire, (uint16_t) sizeof(wire));
    if (wireLength == 0u)
    {
        g_status.txFailures++;
        return 0u;
    }
    uart_write_buffer(CORE4_CORE1_UART_NUM, wire, wireLength);
    if (controlLane != 0u) g_txControlCredits--;
    else g_txDataCredits--;
    g_status.txFrames++;
    return 1u;
}

static uint8_t sendMessage(uint8_t type,
    const uint8_t *payload,
    uint16_t payloadLength,
    uint32_t tickMs)
{
    return sendMessageBudgeted(type, payload, payloadLength, tickMs, 0u);
}

static uint8_t sendControlMessage(uint8_t type,
    const uint8_t *payload,
    uint16_t payloadLength,
    uint32_t tickMs)
{
    return sendMessageBudgeted(type, payload, payloadLength, tickMs, 1u);
}

static void publishParamAssembly(void)
{
    g_paramAssemblyActive = 0u;
    g_paramAssembly.dataLength = g_paramExpectedBytes;
    g_paramRequestSequence++;
    if (g_paramRequestSequence == 0u) g_paramRequestSequence = 1u;
    g_paramAssembly.producerBootGeneration = g_status.localSession;
    g_paramAssembly.sequence = g_paramRequestSequence;
    g_paramAssembly.offset = g_paramRequestSequence;
    if (!paramSyncMailboxPublishRequest(&g_paramAssembly))
        g_paramReply.status = PARAM_SYNC_STATUS_FAILED;
    else
    {
        g_paramWaitingOwner = 1u;
        g_paramOwnerDeadlineMs = g_paramLastTickMs + 500u;
    }
}

static void handleParamRequest(const observerLinkFrame *frame, uint32_t tickMs)
{
    observerParamFrame wire;
    paramSyncMailboxResponse response;
    uint16_t remaining;
    g_paramLastTickMs = tickMs;
    if (!observerParamDecode(frame->payload, frame->payloadLength, &wire)) return;
    g_paramReply = wire;
    g_paramReply.payloadCrc32 = 0u;
    g_paramReply.status = PARAM_SYNC_STATUS_PENDING;
    g_paramReply.length = 0u;
    if (wire.op == OBSERVER_PARAM_OP_POLL)
    {
        if (!g_paramResponseValid && paramSyncMailboxTryReadResponse(&response) &&
            response.transactionId == wire.transactionId &&
            response.offset == g_paramAssembly.offset &&
            response.op == g_paramAssembly.op && response.slot == g_paramAssembly.slot &&
            response.target == g_paramAssembly.target)
        {
            if (g_paramOwnerBootPrimed && response.producerBootGeneration != g_paramOwnerBoot)
            {
                g_paramReply.status = PARAM_SYNC_STATUS_FAILED;
                g_paramAssemblyActive = 0u;
                g_paramResponseValid = 0u;
                g_paramWaitingOwner = 0u;
                g_paramOwnerBoot = response.producerBootGeneration;
                g_paramOwnerResponseSequence = response.sequence;
                g_paramOwnerBootPrimed = 1u;
            }
            else if (g_paramOwnerBootPrimed &&
                observerLinkSequenceIsNewer(response.sequence,
                    g_paramOwnerResponseSequence) == 0u)
            {
                /* 保留邮箱旧应答只作基线，不能完成新的线端事务。 */
            }
            else
            {
                g_paramOwnerBoot = response.producerBootGeneration;
                g_paramOwnerResponseSequence = response.sequence;
                g_paramOwnerBootPrimed = 1u;
                g_paramResponse = response;
                g_paramResponseValid = 1u;
                g_paramWaitingOwner = 0u;
            }
        }
        if (g_paramWaitingOwner &&
            (int32_t) (tickMs - g_paramOwnerDeadlineMs) >= 0)
        {
            g_paramWaitingOwner = 0u;
            g_paramReply.status = PARAM_SYNC_STATUS_FAILED;
        }
        if (g_paramResponseValid && g_paramResponse.transactionId == wire.transactionId)
        {
            g_paramReply.op = g_paramResponse.op;
            g_paramReply.slot = g_paramResponse.slot;
            g_paramReply.target = g_paramResponse.target;
            g_paramReply.status = (uint8_t) (g_paramResponse.status & OBSERVER_PARAM_STATUS_MASK);
            g_paramReply.payloadCrc32 = g_paramResponse.payloadCrc32;
            g_paramReply.offset = wire.offset;
            g_paramReply.totalLength = g_paramResponse.dataLength;
            if (wire.offset > g_paramResponse.dataLength)
                g_paramReply.status = PARAM_SYNC_STATUS_INVALID;
            else
            {
                remaining = (uint16_t) (g_paramResponse.dataLength - wire.offset);
                g_paramReply.length = (remaining > OBSERVER_PARAM_DATA_BYTES) ? OBSERVER_PARAM_DATA_BYTES : (uint8_t) remaining;
                memcpy(g_paramReply.data, &g_paramResponse.data[wire.offset], g_paramReply.length);
                if (remaining > g_paramReply.length)
                    g_paramReply.status |= OBSERVER_PARAM_TRANSPORT_MORE;
            }
        }
    }
    else if ((wire.status & OBSERVER_PARAM_TRANSPORT_BEGIN) != 0u)
    {
        if (wire.target != 4u || wire.totalLength > PARAM_SYNC_MAILBOX_DATA_MAX)
        {
            g_paramAssemblyActive = 0u;
            g_paramResponseValid = 0u;
            g_paramWaitingOwner = 0u;
            g_paramReply.status = PARAM_SYNC_STATUS_INVALID;
            memset(&g_paramAssembly, 0, sizeof(g_paramAssembly));
        }
        else if (wire.transactionId == g_paramAssembly.transactionId &&
                 wire.op == g_paramAssembly.op && wire.slot == g_paramAssembly.slot &&
                 wire.target == g_paramAssembly.target &&
                 wire.payloadCrc32 == g_paramAssembly.payloadCrc32 &&
                 wire.totalLength == g_paramExpectedBytes)
        {
            /* 丢失应答后的 BEGIN 重传保留分片进度及 owner 应答。 */
        }
        else
        {
            g_paramAssemblyActive = 0u;
            g_paramResponseValid = 0u;
            g_paramWaitingOwner = 0u;
            memset(&g_paramAssembly, 0, sizeof(g_paramAssembly));
            g_paramExpectedBytes = wire.totalLength;
            g_paramReceivedBytes = 0u;
            g_paramAssembly.op = wire.op;
            g_paramAssembly.slot = wire.slot;
            g_paramAssembly.target = wire.target;
            g_paramAssembly.transactionId = wire.transactionId;
            g_paramAssembly.payloadCrc32 = wire.payloadCrc32;
            g_paramAssemblyActive = 1u;
            if (g_paramExpectedBytes == 0u) publishParamAssembly();
        }
    }
    else if (wire.transactionId == g_paramAssembly.transactionId &&
             wire.op == g_paramAssembly.op && wire.slot == g_paramAssembly.slot &&
             wire.target == g_paramAssembly.target &&
             wire.payloadCrc32 == g_paramAssembly.payloadCrc32 &&
             ((uint32_t) wire.offset + wire.length <= g_paramExpectedBytes))
    {
        if (wire.offset < g_paramReceivedBytes)
        {
            if (((uint32_t) wire.offset + wire.length > g_paramReceivedBytes) ||
                memcmp(&g_paramAssembly.data[wire.offset], wire.data,
                    wire.length) != 0)
            {
                g_paramAssemblyActive = 0u;
                g_paramReply.status = PARAM_SYNC_STATUS_INVALID;
            }
        }
        else if (g_paramAssemblyActive && wire.offset == g_paramReceivedBytes)
        {
            memcpy(&g_paramAssembly.data[g_paramReceivedBytes], wire.data, wire.length);
            g_paramReceivedBytes = (uint16_t) (g_paramReceivedBytes + wire.length);
            if (g_paramReceivedBytes == g_paramExpectedBytes) publishParamAssembly();
        }
        else
        {
            g_paramAssemblyActive = 0u;
            g_paramReply.status = PARAM_SYNC_STATUS_INVALID;
        }
    }
    else
    {
        g_paramAssemblyActive = 0u;
        g_paramReply.status = PARAM_SYNC_STATUS_INVALID;
    }
    g_paramReplyPending = 1u;
}

static uint8_t sendParamReply(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length;
    if (!g_paramReplyPending || !observerParamEncode(&g_paramReply, payload, &length)) return 0u;
    if (!sendMessage(OBSERVER_LINK_MSG_PARAM_RESPONSE, payload, length, tickMs)) return 0u;
    g_paramReplyPending = 0u;
    return 1u;
}

static uint8_t sendParamGlobalRequest(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_PARAM_GLOBAL_REQUEST_BYTES];
    uint16_t length;
    if (g_paramGlobalRequestPending != 0u &&
        paramGlobalRouteReady(tickMs) == 0u)
        failPendingParamGlobalRequest(PARAM_SYNC_GLOBAL_ERROR_ROUTE);
    if ((g_paramGlobalRequestPending == 0u) ||
        ((uint32_t) (tickMs - g_paramGlobalRequestLastSendMs) <
            OBSERVER_LINK_PARAM_GLOBAL_RETRY_MS) ||
        (observerParamGlobalRequestEncode(&g_paramGlobalRequest,
             payload, &length) == 0u) ||
        (sendMessage(OBSERVER_LINK_MSG_PARAM_GLOBAL_REQUEST,
             payload, length, tickMs) == 0u)) return 0u;
    g_paramGlobalRequestLastSendMs = tickMs;
    return 1u;
}

static void queueAck(uint32_t ownerSession,
    const observerLinkSharedConfig *config,
    uint8_t status,
    uint8_t reason)
{
    if ((g_ackPending != 0u) &&
        (g_pendingAck.status == OBSERVER_LINK_CONFIG_REJECTED) &&
        (status != OBSERVER_LINK_CONFIG_REJECTED))
    {
        return;
    }
    memset(&g_pendingAck, 0, sizeof(g_pendingAck));
    g_pendingAck.ownerSession = ownerSession;
    if (config != NULL)
    {
        g_pendingAck.revision = config->revision;
        g_pendingAck.hash = config->hash;
        g_pendingAck.desiredMode = config->detectMode;
    }
    g_pendingAck.appliedMode = g_status.appliedMode;
    g_pendingAck.status = status;
    g_pendingAck.reason = reason;
    g_ackPending = 1u;
}

static void handleHello(const observerLinkFrame *frame)
{
    uint8_t role;
    uint32_t capabilities;

    g_status.peerCapabilities = 0u;
    g_status.protocolCompatible = 0u;
    g_status.planningCompatible = 0u;

    if (observerLinkDecodeHello(frame->payload,
            frame->payloadLength,
            &role,
            &capabilities) == 0u ||
        (role != OBSERVER_LINK_ROLE_CORE1))
    {
        g_status.protocolCompatible = 0u;
        return;
    }
    g_status.peerCapabilities = capabilities;
    g_status.protocolCompatible = (uint8_t) ((frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                             (frame->payload[2] == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                             ((capabilities & OBSERVER_LINK_CAP_BINARY_CC) != 0u) &&
                                             ((capabilities & OBSERVER_LINK_CAP_LEGACY_CANNY) != 0u) &&
                                             ((capabilities & OBSERVER_LINK_CAP_CONFIG_STAGING) != 0u));
    g_status.planningCompatible = (uint8_t) ((frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                             (frame->payload[2] == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                             ((capabilities & OBSERVER_LINK_CAP_PLANNING_TRACKS) != 0u) &&
                                             ((capabilities & OBSERVER_LINK_CAP_CAMERA_CONTROL) != 0u) &&
                                             ((capabilities & OBSERVER_LINK_CAP_CONTROL_STATUS) != 0u));
    if (g_status.planningCompatible == 0u)
    {
        clearControlStatus();
        g_planningActiveValid = 0u;
        g_planningLatestValid = 0u;
        g_planningFragmentIndex = 0u;
    }
}

static void handleConfig(const observerLinkFrame *frame)
{
    observerLinkSharedConfig incoming;

    if ((frame->minor != OBSERVER_LINK_PROTOCOL_MINOR) ||
        (g_status.planningCompatible == 0u))
    {
        queueAck(frame->bootSession,
            NULL,
            OBSERVER_LINK_CONFIG_REJECTED,
            OBSERVER_LINK_REJECT_UNSUPPORTED);
        return;
    }

    if (observerLinkDecodeSharedConfig(frame->payload,
            frame->payloadLength,
            &incoming) == 0u)
    {
        queueAck(frame->bootSession,
            NULL,
            OBSERVER_LINK_CONFIG_REJECTED,
            OBSERVER_LINK_REJECT_BAD_PAYLOAD);
        return;
    }
    if (incoming.hash != observerLinkSharedConfigHash(&incoming))
    {
        queueAck(frame->bootSession,
            &incoming,
            OBSERVER_LINK_CONFIG_REJECTED,
            OBSERVER_LINK_REJECT_BAD_HASH);
        return;
    }
    if ((incoming.sourceId != OBSERVER_LINK_SOURCE_CORE4) ||
        (incoming.profileVersion != 1u) ||
        (g_status.protocolCompatible == 0u) ||
        (observerLinkSharedConfigIsValid(&incoming) == 0u))
    {
        queueAck(frame->bootSession,
            &incoming,
            OBSERVER_LINK_CONFIG_REJECTED,
            (g_status.protocolCompatible == 0u)
                ? OBSERVER_LINK_REJECT_UNSUPPORTED
                : OBSERVER_LINK_REJECT_BAD_PAYLOAD);
        return;
    }

    if ((g_stagedValid != 0u) && (incoming.revision != g_staged.revision) &&
        (observerLinkSequenceIsNewer(incoming.revision,
             g_staged.revision) == 0u))
    {
        queueAck(frame->bootSession,
            &g_staged,
            OBSERVER_LINK_CONFIG_REJECTED,
            OBSERVER_LINK_REJECT_OLD_REVISION);
        return;
    }
    if ((g_stagedValid != 0u) && (incoming.revision == g_staged.revision))
    {
        if (incoming.hash != g_staged.hash)
        {
            queueAck(frame->bootSession,
                &g_staged,
                OBSERVER_LINK_CONFIG_REJECTED,
                OBSERVER_LINK_REJECT_REVISION_CONFLICT);
        }
        else
        {
            queueAck(frame->bootSession,
                &g_staged,
                g_status.configStatus,
                g_status.configReason);
        }
        return;
    }

    g_staged = incoming;
    g_stagedValid = 1u;
    g_status.stagedRevision = incoming.revision;
    g_status.stagedHash = incoming.hash;
    g_status.stagedMode = incoming.detectMode;
    g_status.configStatus = OBSERVER_LINK_CONFIG_STAGED;
    g_status.configReason = OBSERVER_LINK_REJECT_NONE;
    queueAck(frame->bootSession,
        &g_staged,
        OBSERVER_LINK_CONFIG_STAGED,
        OBSERVER_LINK_REJECT_NONE);
}

static void handleFrame(const observerLinkFrame *frame, uint32_t tickMs)
{
    uint8_t qualifiedHello = (uint8_t) ((frame->type == OBSERVER_LINK_MSG_HELLO) &&
                                        (frame->major == OBSERVER_LINK_PROTOCOL_MAJOR) &&
                                        (frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
                                        (helloIdentifiesCore1(frame) != 0u));
    uint8_t sessionDecision = observerLinkRxSessionClassify(
        g_status.online, g_status.ownerSession, g_rxPacketSeq,
        g_rxPacketSeqPrimed, frame->bootSession, frame->packetSeq,
        qualifiedHello);
    if (sessionDecision == OBSERVER_LINK_RX_SESSION_REJECT) return;
    if (sessionDecision == OBSERVER_LINK_RX_SESSION_REBIND)
    {
        g_status.bindingEpoch++;
        if (g_status.bindingEpoch == 0u) g_status.bindingEpoch = 1u;
        clearOwnerState(frame->bootSession);
        g_rxPacketSeqPrimed = 0u;
        g_status.protocolCompatible = 0u;
        g_status.peerCapabilities = 0u;
    }
    g_rxPacketSeq = frame->packetSeq;
    g_rxPacketSeqPrimed = 1u;
    g_status.lastValidRxTickMs = tickMs;
    g_status.online = 1u;
    g_status.rxFrames++;

    if ((frame->major != OBSERVER_LINK_PROTOCOL_MAJOR) ||
        (frame->minor != OBSERVER_LINK_PROTOCOL_MINOR))
    {
        invalidateParamGlobalRoute();
        g_status.protocolCompatible = 0u;
        g_status.planningCompatible = 0u;
        g_planningActiveValid = 0u;
        g_planningLatestValid = 0u;
        g_planningFragmentIndex = 0u;
        return;
    }
    if (frame->type == OBSERVER_LINK_MSG_HELLO)
    {
        handleHello(frame);
        if (g_status.protocolCompatible == 0u ||
            (g_status.peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) == 0u)
            invalidateParamGlobalRoute();
    }
    else if (frame->type == OBSERVER_LINK_MSG_CONFIG_SNAPSHOT)
    {
        handleConfig(frame);
    }
    else if (frame->type == OBSERVER_LINK_MSG_HEARTBEAT)
    {
        observerLinkControlStatus controlStatus;
        if ((frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
            ((g_status.peerCapabilities & OBSERVER_LINK_CAP_CAMERA_CONTROL) != 0u) &&
            ((g_status.peerCapabilities & OBSERVER_LINK_CAP_CONTROL_STATUS) != 0u) &&
            (observerLinkDecodeControlStatus(frame->payload,
                 frame->payloadLength, &controlStatus) != 0u))
        {
            g_status.controlStatus = controlStatus;
            g_status.controlStatusValid = 1u;
            g_status.cameraControlState = controlStatus.cameraControlState;
            g_status.cameraControlValid = (uint8_t) ((controlStatus.flags & OBSERVER_LINK_CONTROL_FLAG_STATUS_VALID) != 0u);
            if (controlStatus.cameraControlState == OBSERVER_LINK_CAMERA_CONTROL_RUN)
            {
                g_status.lastKnownCameraControlState =
                    controlStatus.cameraControlState;
            }
            g_status.cameraControlTickMs = tickMs;
        }
        else
        {
            clearControlStatus();
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_DIAGNOSTICS)
    {
        if (observerLinkDecodeDiagnostics(frame->payload,
                frame->payloadLength,
                &g_status.peerDiagnostics) != 0u)
        {
            g_status.peerDiagnosticsTickMs = tickMs;
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_VIEW_OVERLAY)
    {
        observerLinkViewOverlay overlay;
        uint8_t sameIdentity;
        sameIdentity = 0u;
        if ((frame->minor == OBSERVER_LINK_PROTOCOL_MINOR) &&
            ((g_status.peerCapabilities & OBSERVER_LINK_CAP_VIEW_OVERLAY) != 0u) &&
            (observerLinkDecodeViewOverlay(frame->payload,
                 frame->payloadLength, &overlay) != 0u) &&
            (overlay.ownerSession == frame->bootSession) &&
            (overlay.ownerSession == g_status.ownerSession) &&
            (overlay.configRevision == g_status.appliedRevision) &&
            (overlay.configHash == g_status.appliedHash) &&
            (overlay.detectMode == g_status.appliedMode))
        {
            sameIdentity = (uint8_t) ((g_status.viewOverlayValid != 0u) &&
                                      (g_status.viewOverlay.ownerSession == overlay.ownerSession) &&
                                      (g_status.viewOverlay.configRevision == overlay.configRevision) &&
                                      (g_status.viewOverlay.configHash == overlay.configHash) &&
                                      (g_status.viewOverlay.detectMode == overlay.detectMode));
            if ((sameIdentity == 0u) ||
                (observerLinkSequenceIsNewer(overlay.overlaySeq,
                     g_status.viewOverlay.overlaySeq) != 0u))
            {
                g_status.viewOverlay = overlay;
                g_status.viewOverlayValid = 1u;
                g_status.viewOverlayTickMs = tickMs;
            }
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_KVM_CONTROL)
    {
        if (observerLinkDecodeKvmControl(frame->payload,
                frame->payloadLength, &g_kvmControl) != 0u)
        {
            g_kvmControlReady = 1u;
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_KVM_EVENT)
    {
        if (observerLinkDecodeKvmEvent(frame->payload,
                frame->payloadLength, &g_kvmEvent) != 0u)
        {
            g_kvmEventReady = 1u;
        }
    }
    else if (frame->type == OBSERVER_LINK_MSG_PARAM_REQUEST &&
             (g_status.peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) != 0u)
    {
        handleParamRequest(frame, tickMs);
    }
    else if ((frame->type == OBSERVER_LINK_MSG_PARAM_GLOBAL_STATE) &&
             ((g_status.peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) != 0u))
    {
        paramSyncGlobalState next;
        if (observerParamGlobalStateDecode(frame->payload,
                frame->payloadLength, &next) == 0u)
        {
            invalidateParamGlobalRoute();
        }
        else
        {
            if (g_paramGlobalRequestPending != 0u &&
                g_paramGlobalStateValid != 0u &&
                next.coordinatorBootGeneration !=
                    g_paramGlobalState.coordinatorBootGeneration)
                failPendingParamGlobalRequest(
                    PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART);
            else if (g_paramGlobalRequestPending != 0u &&
                paramSyncGlobalStateMatchesRequest(&next,
                    &g_paramGlobalRequest) == 0u &&
                paramSyncGlobalStateReady(&next) == 0u)
                failPendingParamGlobalRequest(paramGlobalBusyError(&next));
            g_paramGlobalState = next;
            g_paramGlobalStateReady = 1u;
            g_paramGlobalStateValid = 1u;
            g_paramGlobalStateLastRxMs = tickMs;
            if (((next.flags & PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u) &&
                (next.requestBootGeneration ==
                    g_paramGlobalRequest.producerBootGeneration) &&
                (next.requestSequence == g_paramGlobalRequest.sequence))
                g_paramGlobalRequestPending = 0u;
        }
    }
}

static void pollHardwareRxErrors(void)
{
#if defined(__ICCARM__)
    uint32_t status = Cy_SCB_UART_GetRxFifoStatus(CORE4_CORE1_UART_SCB);
    uint32_t errors = status & CY_SCB_UART_RECEIVE_ERR;

    if ((errors & CY_SCB_RX_INTR_OVERFLOW) != 0u)
    {
        g_status.localDiagnostics.rxOverflowErrors++;
    }
    if ((errors & CY_SCB_RX_INTR_UART_FRAME_ERROR) != 0u)
    {
        g_status.localDiagnostics.rxFrameErrors++;
    }
    if ((errors & CY_SCB_RX_INTR_UART_PARITY_ERROR) != 0u)
    {
        g_status.localDiagnostics.rxParityErrors++;
    }
    if (errors != 0u)
    {
        Cy_SCB_UART_ClearRxFifoStatus(CORE4_CORE1_UART_SCB, errors);
    }
#endif
}

static void receiveFrames(uint32_t tickMs)
{
    observerLinkFrame frame;
    uint8_t byte;
    uint16_t budget = OBSERVER_LINK_RX_BUDGET;

    pollHardwareRxErrors();
    while ((budget != 0u) && (g_rxTail != g_rxHead))
    {
        __DMB();
        byte = g_rxRing[g_rxTail];
        g_rxTail = (uint16_t) ((g_rxTail + 1u) & OBSERVER_LINK_RX_RING_MASK);
        budget--;
        if (observerLinkParserFeed(&g_parser, byte, &frame) != 0u)
        {
            handleFrame(&frame, tickMs);
        }
    }
}

static uint8_t sendHello(uint32_t tickMs)
{
    uint8_t payload[8u];
    uint16_t length;
    uint32_t capabilities = OBSERVER_LINK_CAP_CONFIG_STAGING |
                            OBSERVER_LINK_CAP_KVM |
                            OBSERVER_LINK_CAP_MENU_STATUS |
                            OBSERVER_LINK_CAP_PLANNING_TRACKS |
                            OBSERVER_LINK_CAP_CAMERA_CONTROL |
                            OBSERVER_LINK_CAP_CONTROL_STATUS |
                            OBSERVER_LINK_CAP_VIEW_OVERLAY |
                            OBSERVER_LINK_CAP_PARAM_SYNC;

    if (g_visionReady != 0u)
    {
        capabilities |= OBSERVER_LINK_CAP_BINARY_CC |
                        OBSERVER_LINK_CAP_LEGACY_CANNY |
                        OBSERVER_LINK_CAP_CONFIG_APPLY;
    }
    if (observerLinkEncodeHello(OBSERVER_LINK_ROLE_CORE4,
            capabilities,
            payload,
            &length) != 0u)
    {
        return sendMessage(OBSERVER_LINK_MSG_HELLO, payload, length, tickMs);
    }
    return 0u;
}

static uint8_t sendHeartbeat(uint32_t tickMs)
{
    uint8_t payload[4u];
    payload[0] = g_status.protocolCompatible;
    payload[1] = g_status.configStatus;
    payload[2] = g_status.stagedMode;
    payload[3] = g_status.appliedMode;
    return sendMessage(OBSERVER_LINK_MSG_HEARTBEAT,
        payload,
        (uint16_t) sizeof(payload),
        tickMs);
}

static uint8_t sendDiagnostics(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_DIAGNOSTICS_BYTES];
    uint16_t length;
    observerLinkDiagnostics diagnostics;

    g_status.localDiagnostics.validFrames = g_parser.validFrames;
    g_status.localDiagnostics.crcErrors = g_parser.crcErrors;
    g_status.localDiagnostics.lengthErrors = g_parser.lengthErrors;
    g_status.localDiagnostics.versionErrors = g_parser.versionErrors;
    g_status.localDiagnostics.txDeferred = g_status.txDeferred;
    diagnostics = g_status.localDiagnostics;
    diagnostics.rxOverflowErrors += g_rxRingOverflow;
    if (observerLinkEncodeDiagnostics(&diagnostics,
            payload,
            &length) == 0u)
    {
        return 0u;
    }
    return sendMessage(OBSERVER_LINK_MSG_DIAGNOSTICS,
        payload,
        length,
        tickMs);
}

static uint8_t sendHealth(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_HEALTH_BYTES];
    uint16_t length;
    observerLinkHealth health;

    if (g_healthPending == 0u) return 0u;
    health = g_health;
    health.flags |= OBSERVER_LINK_HEALTH_FLAG_BRIDGE_FRESH;
    health.bridgeAgeMs = 0u;
    if ((observerLinkEncodeHealth(&health, payload, &length) != 0u) &&
        (sendMessage(OBSERVER_LINK_MSG_HEALTH, payload, length, tickMs) != 0u))
    {
        g_healthPending = 0u;
        return 1u;
    }
    return 0u;
}

static uint8_t sendPendingAck(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_CONFIG_ACK_BYTES];
    uint16_t length;

    if ((g_ackPending != 0u) &&
        (observerLinkEncodeConfigAck(&g_pendingAck, payload, &length) != 0u) &&
        (sendMessage(OBSERVER_LINK_MSG_CONFIG_ACK, payload, length, tickMs) != 0u))
    {
        g_ackPending = 0u;
        return 1u;
    }
    return 0u;
}

static uint8_t sendKvmAck(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_KVM_ACK_BYTES];
    uint16_t length;
    if ((g_kvmAckPending != 0u) &&
        (observerLinkEncodeKvmAck(&g_kvmAck, payload, &length) != 0u) &&
        (sendControlMessage(OBSERVER_LINK_MSG_KVM_ACK, payload, length, tickMs) != 0u))
    {
        g_kvmAckPending = 0u;
        return 1u;
    }
    return 0u;
}

static uint8_t sendKvmMenuStatus(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_KVM_MENU_STATUS_BYTES];
    uint16_t length;
    if ((g_kvmMenuPending != 0u) &&
        (observerLinkEncodeKvmMenuStatus(&g_kvmMenuStatus, payload, &length) != 0u) &&
        (sendControlMessage(OBSERVER_LINK_MSG_KVM_MENU_STATUS, payload, length, tickMs) != 0u))
    {
        g_kvmMenuPending = 0u;
        return 1u;
    }
    return 0u;
}

static uint8_t sendPlanningTrackFragment(uint32_t tickMs)
{
    uint8_t payload[OBSERVER_LINK_PLANNING_TRACK_FRAGMENT_MAX_BYTES];
    uint16_t length;
    uint8_t fragmentCount;

    if (g_planningActiveValid == 0u)
    {
        if (g_planningLatestValid == 0u)
        {
            return 0u;
        }
        g_planningActive = g_planningLatest;
        g_planningActiveValid = 1u;
        g_planningLatestValid = 0u;
        g_planningFragmentIndex = 0u;
    }
    if ((g_status.online == 0u) || (g_status.protocolCompatible == 0u) ||
        (g_status.planningCompatible == 0u) ||
        (g_status.configStatus != OBSERVER_LINK_CONFIG_APPLIED) ||
        ((g_status.peerCapabilities & OBSERVER_LINK_CAP_PLANNING_TRACKS) == 0u) ||
        (g_planningActive.ownerSession != g_status.ownerSession) ||
        (g_planningActive.revision != g_status.appliedRevision) ||
        (g_planningActive.hash != g_status.appliedHash) ||
        (g_planningActive.detectMode != g_status.appliedMode))
    {
        g_planningActiveValid = 0u;
        return 0u;
    }
    fragmentCount = observerLinkPlanningTrackFragmentCount(
        g_planningActive.retainedCount);
    if (observerLinkEncodePlanningTrackFragment(&g_planningActive,
            g_planningFragmentIndex, payload, &length) == 0u)
    {
        g_status.txFailures++;
        g_planningActiveValid = 0u;
        g_planningFragmentIndex = 0u;
        return 0u;
    }
    if (sendMessage(OBSERVER_LINK_MSG_PLANNING_TRACK_FRAGMENT,
            payload, length, tickMs) == 0u)
    {
        return 0u;
    }
    g_planningFragmentIndex++;
    if (g_planningFragmentIndex >= fragmentCount)
    {
        g_planningActiveValid = 0u;
        g_planningFragmentIndex = 0u;
    }
    return 1u;
}

void core4LinkCore4Init(uint32_t tickMs)
{
    paramSyncMailboxRequest retainedRequest;
    paramSyncMailboxResponse retainedResponse;
    if (g_uartInitialized != 0u) uart_rx_interrupt(CORE4_CORE1_UART_NUM, 0u);
    memset(&g_status, 0, sizeof(g_status));
    observerLinkParserInit(&g_parser);
    clearOwnerState(0u);
    g_packetSeq = 0u;
    g_status.localSession = makeBootSession(tickMs);
    g_lastHelloTickMs = tickMs - OBSERVER_LINK_HELLO_PERIOD_MS;
    g_lastHeartbeatTickMs = tickMs - OBSERVER_LINK_HEARTBEAT_PERIOD_MS;
    g_lastDiagTickMs = tickMs - OBSERVER_LINK_DIAG_PERIOD_MS;
    g_lastDeferredTickMs = tickMs - 1u;
    g_txEpochTickMs = tickMs;
    g_txDataCredits = OBSERVER_LINK_TX_FRAMES_PER_EPOCH;
    g_txControlCredits = OBSERVER_LINK_TX_CONTROL_FRAMES_PER_EPOCH;
    g_planningBurstCount = 0u;
    memset(&g_kvmControl, 0, sizeof(g_kvmControl));
    memset(&g_kvmEvent, 0, sizeof(g_kvmEvent));
    memset(&g_kvmAck, 0, sizeof(g_kvmAck));
    memset(&g_kvmMenuStatus, 0, sizeof(g_kvmMenuStatus));
    g_kvmControlReady = 0u;
    g_kvmEventReady = 0u;
    g_kvmAckPending = 0u;
    g_kvmMenuPending = 0u;
    memset(&g_planningActive, 0, sizeof(g_planningActive));
    memset(&g_planningLatest, 0, sizeof(g_planningLatest));
    g_planningActiveValid = 0u;
    g_planningLatestValid = 0u;
    g_planningFragmentIndex = 0u;
    g_rxHead = 0u;
    g_rxTail = 0u;
    g_rxRingOverflow = 0u;
    g_paramAssemblyActive = 0u;
    g_paramResponseValid = 0u;
    g_paramReplyPending = 0u;
    g_paramRequestSequence = 0u;
    if (paramSyncMailboxTryReadRequest(&retainedRequest) != 0u)
        g_paramRequestSequence = retainedRequest.sequence;
    g_paramOwnerBoot = 0u;
    g_paramOwnerResponseSequence = 0u;
    g_paramOwnerBootPrimed = 0u;
    if (paramSyncMailboxTryReadResponse(&retainedResponse) != 0u)
    {
        g_paramOwnerBoot = retainedResponse.producerBootGeneration;
        g_paramOwnerResponseSequence = retainedResponse.sequence;
        g_paramOwnerBootPrimed = 1u;
    }
    g_paramWaitingOwner = 0u;
    memset(&g_paramGlobalState, 0, sizeof(g_paramGlobalState));
    memset(&g_paramGlobalRouteFailure, 0,
        sizeof(g_paramGlobalRouteFailure));
    memset(&g_paramGlobalRequest, 0, sizeof(g_paramGlobalRequest));
    g_paramGlobalStateReady = 0u;
    g_paramGlobalStateValid = 0u;
    g_paramGlobalRouteFailureReady = 0u;
    g_paramGlobalStateLastRxMs = tickMs;
    g_paramGlobalRequestPending = 0u;
    g_paramGlobalRequestLastSendMs = tickMs - OBSERVER_LINK_PARAM_GLOBAL_RETRY_MS;
    g_visionReady = 0u;
    uart_init(CORE4_CORE1_UART_NUM,
        OBSERVER_LINK_BAUDRATE,
        CORE4_CORE1_UART_TX_PIN,
        CORE4_CORE1_UART_RX_PIN);
    uart_rx_interrupt(CORE4_CORE1_UART_NUM, 1u);
    g_uartInitialized = 1u;
}

void core4LinkCore4RxIsr(void)
{
    uint8_t byte;
    while (uart_query_byte(CORE4_CORE1_UART_NUM, &byte) != 0u)
    {
        uint16_t next = (uint16_t) ((g_rxHead + 1u) & OBSERVER_LINK_RX_RING_MASK);
        if (next == g_rxTail)
        {
            g_rxRingOverflow++;
            continue;
        }
        g_rxRing[g_rxHead] = byte;
        __DMB();
        g_rxHead = next;
    }
}

void core4LinkCore4SetVisionReady(uint8_t ready)
{
    g_visionReady = (ready != 0u) ? 1u : 0u;
}

static uint8_t transmitWorkPending(uint32_t tickMs)
{
    const observerLinkPlanningTrackSnapshot *planning =
        (g_planningActiveValid != 0u) ? &g_planningActive : ((g_planningLatestValid != 0u) ? &g_planningLatest : NULL);
    uint8_t planningSendable = (uint8_t) ((planning != NULL) &&
                                          (g_status.online != 0u) && (g_status.protocolCompatible != 0u) &&
                                          (g_status.planningCompatible != 0u) &&
                                          (g_status.configStatus == OBSERVER_LINK_CONFIG_APPLIED) &&
                                          ((g_status.peerCapabilities & OBSERVER_LINK_CAP_PLANNING_TRACKS) != 0u) &&
                                          (planning->ownerSession == g_status.ownerSession) &&
                                          (planning->revision == g_status.appliedRevision) &&
                                          (planning->hash == g_status.appliedHash) &&
                                          (planning->detectMode == g_status.appliedMode));

    return (uint8_t) ((g_ackPending != 0u) ||
                      (g_paramReplyPending != 0u) ||
                      ((g_paramGlobalRequestPending != 0u) &&
                       ((uint32_t) (tickMs - g_paramGlobalRequestLastSendMs) >=
                        OBSERVER_LINK_PARAM_GLOBAL_RETRY_MS)) ||
                      (planningSendable != 0u) ||
                      (g_healthPending != 0u) ||
                      ((uint32_t) (tickMs - g_lastHeartbeatTickMs) >=
                          OBSERVER_LINK_HEARTBEAT_PERIOD_MS) ||
                      ((uint32_t) (tickMs - g_lastHelloTickMs) >=
                          OBSERVER_LINK_HELLO_PERIOD_MS) ||
                      ((uint32_t) (tickMs - g_lastDiagTickMs) >=
                          OBSERVER_LINK_DIAG_PERIOD_MS));
}

static uint8_t transmitOne(uint32_t tickMs)
{
    if (sendPendingAck(tickMs) != 0u) return 1u;
    if (((g_status.online == 0u) || (g_status.protocolCompatible == 0u)) &&
        ((uint32_t) (tickMs - g_lastHelloTickMs) >= OBSERVER_LINK_HELLO_PERIOD_MS) &&
        (sendHello(tickMs) != 0u))
    {
        g_lastHelloTickMs = tickMs;
        return 1u;
    }
    if (((uint32_t) (tickMs - g_lastHeartbeatTickMs) >= OBSERVER_LINK_HEARTBEAT_PERIOD_MS) &&
        (sendHeartbeat(tickMs) != 0u))
    {
        g_lastHeartbeatTickMs = tickMs;
        return 1u;
    }
    if (sendHealth(tickMs) != 0u) return 1u;
    if ((g_planningBurstCount >= OBSERVER_LINK_PLANNING_BURST_MAX) &&
        ((uint32_t) (tickMs - g_lastHelloTickMs) >= OBSERVER_LINK_HELLO_PERIOD_MS) &&
        (sendHello(tickMs) != 0u))
    {
        g_lastHelloTickMs = tickMs;
        g_planningBurstCount = 0u;
        return 1u;
    }
    if ((g_planningBurstCount >= OBSERVER_LINK_PLANNING_BURST_MAX) &&
        ((uint32_t) (tickMs - g_lastDiagTickMs) >= OBSERVER_LINK_DIAG_PERIOD_MS) &&
        (sendDiagnostics(tickMs) != 0u))
    {
        g_lastDiagTickMs = tickMs;
        g_planningBurstCount = 0u;
        return 1u;
    }
    if (sendPlanningTrackFragment(tickMs) != 0u)
    {
        if (g_planningBurstCount < 0xFFu) g_planningBurstCount++;
        return 1u;
    }
    g_planningBurstCount = 0u;
    if (((uint32_t) (tickMs - g_lastHelloTickMs) >= OBSERVER_LINK_HELLO_PERIOD_MS) &&
        (sendHello(tickMs) != 0u))
    {
        g_lastHelloTickMs = tickMs;
        return 1u;
    }
    if (((uint32_t) (tickMs - g_lastDiagTickMs) >= OBSERVER_LINK_DIAG_PERIOD_MS) &&
        (sendDiagnostics(tickMs) != 0u))
    {
        g_lastDiagTickMs = tickMs;
        return 1u;
    }
    if (sendParamReply(tickMs) != 0u) return 1u;
    if (sendParamGlobalRequest(tickMs) != 0u) return 1u;
    return 0u;
}

uint8_t core4LinkCore4QueueParamGlobalRequest(
    const paramSyncGlobalRequest *request)
{
    if ((request == NULL) || (paramSyncGlobalRequestIsValid(request) == 0u) ||
        (request->origin != OBSERVER_LINK_SOURCE_CORE4)) return 0u;
    if ((g_paramGlobalRequestPending != 0u) &&
        ((g_paramGlobalRequest.producerBootGeneration !=
             request->producerBootGeneration) ||
         (g_paramGlobalRequest.sequence != request->sequence))) return 0u;
    g_paramGlobalRequest = *request;
    g_paramGlobalRequestPending = 1u;
    if (paramGlobalRouteReady(g_paramLastTickMs) == 0u)
    {
        failPendingParamGlobalRequest(PARAM_SYNC_GLOBAL_ERROR_ROUTE);
        return 1u;
    }
    g_paramGlobalRequestLastSendMs -= OBSERVER_LINK_PARAM_GLOBAL_RETRY_MS;
    return 1u;
}

uint8_t core4LinkCore4TakeParamGlobalState(paramSyncGlobalState *state)
{
    if (state != NULL && g_paramGlobalRouteFailureReady != 0u)
    {
        *state = g_paramGlobalRouteFailure;
        g_paramGlobalRouteFailureReady = 0u;
        return 1u;
    }
    if ((state == NULL) || (g_paramGlobalStateReady == 0u)) return 0u;
    if (paramSyncGlobalStateIsValid(&g_paramGlobalState) == 0u)
    {
        g_paramGlobalStateReady = 0u;
        return 0u;
    }
    *state = g_paramGlobalState;
    g_paramGlobalStateReady = 0u;
    return 1u;
}

uint8_t core4LinkCore4IsParamGlobalStateValid(void)
{
    return paramGlobalRouteReady(g_paramLastTickMs);
}

static void refreshTxEpoch(uint32_t tickMs)
{
    uint32_t elapsedEpochs;
    uint32_t credits;

    elapsedEpochs = (uint32_t) (tickMs - g_txEpochTickMs) /
                    OBSERVER_LINK_TX_EPOCH_MS;
    if (elapsedEpochs != 0u)
    {
        g_txEpochTickMs += elapsedEpochs * OBSERVER_LINK_TX_EPOCH_MS;
        credits = (uint32_t) g_txDataCredits +
                  elapsedEpochs * OBSERVER_LINK_TX_FRAMES_PER_EPOCH;
        g_txDataCredits = (uint8_t) ((credits > OBSERVER_LINK_TX_DATA_CREDIT_CAP) ? OBSERVER_LINK_TX_DATA_CREDIT_CAP : credits);
        credits = (uint32_t) g_txControlCredits +
                  elapsedEpochs * OBSERVER_LINK_TX_CONTROL_FRAMES_PER_EPOCH;
        g_txControlCredits = (uint8_t) ((credits > OBSERVER_LINK_TX_CONTROL_CREDIT_CAP) ? OBSERVER_LINK_TX_CONTROL_CREDIT_CAP : credits);
    }
}

static void serviceControlTransmit(uint32_t tickMs)
{
    refreshTxEpoch(tickMs);
    while (g_txControlCredits != 0u)
    {
        if (sendKvmAck(tickMs) != 0u) continue;
        if (sendKvmMenuStatus(tickMs) != 0u) continue;
        break;
    }
}

static void serviceTransmit(uint32_t tickMs)
{
    refreshTxEpoch(tickMs);
    while ((g_txDataCredits != 0u) &&
           (transmitOne(tickMs) != 0u))
    {
        /* 有界串行发送；完整快照的active分片在latest之前保持冻结。 */
    }
    if ((transmitWorkPending(tickMs) != 0u) &&
        (g_txDataCredits == 0u) &&
        (g_lastDeferredTickMs != tickMs))
    {
        g_lastDeferredTickMs = tickMs;
        g_status.txDeferred++;
    }
}

void core4LinkCore4Poll(uint32_t tickMs)
{
    g_paramLastTickMs = tickMs;
    receiveFrames(tickMs);
    if (g_paramGlobalStateValid != 0u &&
        (uint32_t) (tickMs - g_paramGlobalStateLastRxMs) >=
            CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS)
        invalidateParamGlobalRoute();
    if ((g_status.online != 0u) &&
        ((uint32_t) (tickMs - g_status.lastValidRxTickMs) >= OBSERVER_LINK_TIMEOUT_MS))
    {
        uint32_t ownerSession = g_status.ownerSession;
        g_status.online = 0u;
        g_rxPacketSeqPrimed = 0u;
        g_status.protocolCompatible = 0u;
        g_status.peerCapabilities = 0u;
        clearOwnerState(ownerSession);
    }
    if ((g_status.controlStatusValid != 0u) &&
        ((uint32_t) (tickMs - g_status.cameraControlTickMs) >= OBSERVER_LINK_TIMEOUT_MS))
    {
        clearControlStatus();
    }
    serviceControlTransmit(tickMs);
    serviceTransmit(tickMs);
}

void core4LinkCore4FlushControl(uint32_t tickMs)
{
    serviceControlTransmit(tickMs);
}

void core4LinkCore4FlushTx(uint32_t tickMs)
{
    serviceTransmit(tickMs);
}

void core4LinkCore4GetStatus(core4LinkCore4Status *status)
{
    if (status != NULL)
    {
        g_status.localDiagnostics.validFrames = g_parser.validFrames;
        g_status.localDiagnostics.crcErrors = g_parser.crcErrors;
        g_status.localDiagnostics.lengthErrors = g_parser.lengthErrors;
        g_status.localDiagnostics.versionErrors = g_parser.versionErrors;
        g_status.localDiagnostics.txDeferred = g_status.txDeferred;
        *status = g_status;
        status->localDiagnostics.rxOverflowErrors += g_rxRingOverflow;
    }
}

uint32_t core4LinkCore4GetLocalBootGeneration(void)
{
    return g_status.localSession;
}

uint8_t core4LinkCore4GetStagedConfig(observerLinkSharedConfig *config)
{
    if ((config == NULL) || (g_stagedValid == 0u))
    {
        return 0u;
    }
    *config = g_staged;
    return 1u;
}

uint8_t core4LinkCore4MarkConfigApplied(uint32_t ownerSession,
    uint32_t revision,
    uint32_t hash,
    uint8_t appliedMode)
{
    if ((g_stagedValid == 0u) ||
        (g_status.online == 0u) ||
        (g_status.protocolCompatible == 0u) ||
        (ownerSession != g_status.ownerSession) ||
        (revision != g_staged.revision) ||
        (hash != g_staged.hash) ||
        (appliedMode != g_staged.detectMode))
    {
        return 0u;
    }
    if ((g_status.appliedRevision != revision) ||
        (g_status.appliedHash != hash) ||
        (g_status.appliedMode != appliedMode))
    {
        clearViewOverlay();
    }
    g_status.appliedRevision = revision;
    g_status.appliedHash = hash;
    g_status.appliedMode = appliedMode;
    g_status.configStatus = OBSERVER_LINK_CONFIG_APPLIED;
    g_status.configReason = OBSERVER_LINK_REJECT_NONE;
    queueAck(ownerSession,
        &g_staged,
        OBSERVER_LINK_CONFIG_APPLIED,
        OBSERVER_LINK_REJECT_NONE);
    return 1u;
}

uint8_t core4LinkCore4TakeKvmControl(observerLinkKvmControl *control)
{
    if ((control == NULL) || (g_kvmControlReady == 0u)) return 0u;
    *control = g_kvmControl;
    g_kvmControlReady = 0u;
    return 1u;
}

uint8_t core4LinkCore4TakeKvmEvent(observerLinkKvmEvent *event)
{
    if ((event == NULL) || (g_kvmEventReady == 0u)) return 0u;
    *event = g_kvmEvent;
    g_kvmEventReady = 0u;
    return 1u;
}

uint8_t core4LinkCore4QueueKvmAck(const observerLinkKvmAck *ack)
{
    if (ack == NULL) return 0u;
    g_kvmAck = *ack;
    g_kvmAckPending = 1u;
    return 1u;
}

uint8_t core4LinkCore4QueueKvmMenuStatus(const observerLinkKvmMenuStatus *status)
{
    if (status == NULL) return 0u;
    g_kvmMenuStatus = *status;
    g_kvmMenuPending = 1u;
    return 1u;
}

uint8_t core4LinkCore4QueuePlanningTrackSnapshot(
    const observerLinkPlanningTrackSnapshot *snapshot)
{
    if ((snapshot == NULL) || (snapshot->valid == 0u) ||
        (snapshot->sourceId != OBSERVER_LINK_SOURCE_CORE4) ||
        (snapshot->retainedCount > OBSERVER_LINK_MAX_TRACKS))
    {
        return 0u;
    }
    if (g_planningActiveValid == 0u)
    {
        g_planningActive = *snapshot;
        g_planningActiveValid = 1u;
        g_planningFragmentIndex = 0u;
    }
    else
    {
        observerLinkPlanningTrackSnapshot next = *snapshot;
        if ((g_planningLatestValid != 0u) &&
            (core4CorePlanningPreserveRejections(&next,
                 &g_planningLatest) == 0u)) return 0u;
        g_planningLatest = next;
        g_planningLatestValid = 1u;
    }
    return 1u;
}

uint8_t core4LinkCore4PublishHealth(const observerLinkHealth *health)
{
    uint32_t bridgeSeq;
    if ((health == NULL) ||
        (health->sourceId != OBSERVER_LINK_SOURCE_CORE4)) return 0u;
    bridgeSeq = g_health.bridgeSeq + 1u;
    if (bridgeSeq == 0u) bridgeSeq = 1u;
    g_health = *health;
    g_health.bridgeSeq = bridgeSeq;
    g_health.bridgeAgeMs = 0u;
    g_health.flags |= OBSERVER_LINK_HEALTH_FLAG_BRIDGE_FRESH;
    g_healthPending = 1u;
    return 1u;
}

uint8_t core4LinkCore4GetViewOverlay(observerLinkViewOverlay *overlay,
    uint32_t tickMs, uint32_t timeoutMs, uint32_t *ageMs)
{
    uint32_t age;

    if ((overlay == NULL) || (g_status.viewOverlayValid == 0u)) return 0u;
    age = tickMs - g_status.viewOverlayTickMs;
    if (ageMs != NULL) *ageMs = age;
    if ((age > timeoutMs) || (g_status.online == 0u) ||
        (g_status.protocolCompatible == 0u) ||
        ((g_status.peerCapabilities & OBSERVER_LINK_CAP_VIEW_OVERLAY) == 0u) ||
        (g_status.viewOverlay.ownerSession != g_status.ownerSession) ||
        (g_status.viewOverlay.configRevision != g_status.appliedRevision) ||
        (g_status.viewOverlay.configHash != g_status.appliedHash) ||
        (g_status.viewOverlay.detectMode != g_status.appliedMode)) return 0u;
    *overlay = g_status.viewOverlay;
    return 1u;
}
