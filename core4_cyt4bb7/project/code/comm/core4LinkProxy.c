#include "core4LinkCore4.h"

#include <string.h>

#include "core4CoreDataTransfer.h"
#include "configCore4Runtime.h"

#define CORE4_CORE_LOCAL_KVM_DEPTH   (4u)
#define CORE4_CORE_REJECTION_BACKLOG_MAX (1024u)

typedef struct
{
    uint32_t ownerSession;
    uint32_t revision;
    uint32_t hash;
    uint32_t trackerFrameSeq;
    uint16_t count;
    uint16_t trackIds[CORE4_CORE_REJECTION_BACKLOG_MAX];
} core4LocalBorderRejectionBacklog;

static core4CoreLinkSnapshot g_link;
static core4CoreVisionSnapshot g_vision;
static uint32_t g_tickMs;
static uint32_t g_lastLinkPublishSeq;
static uint32_t g_lastLinkPublishTickMs;
static uint32_t g_lastLinkProbeTickMs;
static uint32_t g_lastParamGlobalStateSeq;
static uint32_t g_lastParamGlobalStateTickMs;
static uint32_t g_lastVisionPublishTickMs;
static uint32_t g_lastRemoteRxTick;
static uint32_t g_lastRemoteControlTick;
static uint32_t g_lastRemoteDiagTick;
static uint32_t g_lastRemoteOverlaySeq;
static uint32_t g_localRxTick;
static uint32_t g_localControlTick;
static uint32_t g_localDiagTick;
static uint32_t g_localOverlayTick;
static observerLinkKvmControl g_controlQueue[CORE4_CORE_LOCAL_KVM_DEPTH];
static observerLinkKvmEvent g_eventQueue[CORE4_CORE_LOCAL_KVM_DEPTH];
static uint8_t g_controlHead;
static uint8_t g_controlTail;
static uint8_t g_controlCount;
static uint8_t g_eventHead;
static uint8_t g_eventTail;
static uint8_t g_eventCount;
static uint8_t g_linkWasFresh;
static uint8_t g_linkBaselinePending;
static uint8_t g_visionDirty;
static core4LocalBorderRejectionBacklog g_pendingBorderRejection;
static uint8_t g_pendingBorderRejectionValid;

static void clearKvmQueues(void)
{
    g_controlHead = 0u;
    g_controlTail = 0u;
    g_controlCount = 0u;
    g_eventHead = 0u;
    g_eventTail = 0u;
    g_eventCount = 0u;
}

static void publishVision(void)
{
    g_vision.publishSeq++;
    g_vision.beginGeneration += 2u;
    if (g_vision.beginGeneration == 0u) g_vision.beginGeneration = 2u;
    g_vision.endGeneration = g_vision.beginGeneration;
    core4CoreDataWriteVision(&g_vision);
    g_lastVisionPublishTickMs = g_tickMs;
    g_visionDirty = 0u;
}

static void markVisionDirty(void)
{
    g_visionDirty = 1u;
}

static void clearPendingBorderRejections(void)
{
    memset(&g_pendingBorderRejection, 0, sizeof(g_pendingBorderRejection));
    g_pendingBorderRejectionValid = 0u;
}

static void flushPendingBorderRejections(void)
{
    while ((g_pendingBorderRejectionValid != 0u) &&
        (g_pendingBorderRejection.count != 0u))
    {
        core4CoreEgressEvent event;
        core4CoreBorderRejection *payload;
        uint16_t sent;
        memset(&event, 0, sizeof(event));
        event.kind = CORE4_CORE_EGRESS_BORDER_REJECTION;
        payload = &event.payload.borderRejection;
        payload->ownerSession = g_pendingBorderRejection.ownerSession;
        payload->revision = g_pendingBorderRejection.revision;
        payload->hash = g_pendingBorderRejection.hash;
        payload->trackerFrameSeq = g_pendingBorderRejection.trackerFrameSeq;
        sent = g_pendingBorderRejection.count;
        if (sent > CORE4_CORE_REJECTION_TRACK_MAX)
            sent = CORE4_CORE_REJECTION_TRACK_MAX;
        payload->rejectedCount = (uint8_t) sent;
        memcpy(payload->rejectedTrackIds, g_pendingBorderRejection.trackIds,
            (size_t) sent * sizeof(uint16_t));
        if (core4CoreDataPushEgress(&event) == 0u) break;
        g_pendingBorderRejection.count = (uint16_t)
            (g_pendingBorderRejection.count - sent);
        if (g_pendingBorderRejection.count != 0u)
            memmove(g_pendingBorderRejection.trackIds,
                &g_pendingBorderRejection.trackIds[sent],
                (size_t) g_pendingBorderRejection.count * sizeof(uint16_t));
    }
    if ((g_pendingBorderRejectionValid != 0u) &&
        (g_pendingBorderRejection.count == 0u))
        clearPendingBorderRejections();
}

static void flushVision(uint32_t tickMs)
{
    g_tickMs = tickMs;
    if ((g_visionDirty != 0u) ||
        ((uint32_t) (tickMs - g_lastVisionPublishTickMs) >=
            CORE4_CORE_SHARED_HEARTBEAT_MS))
    {
        publishVision();
    }
}

static void refreshLink(uint32_t tickMs)
{
    core4CoreLinkSnapshot incoming;
    uint32_t bootGeneration;
    uint32_t publishSeq;
    uint8_t bindingChanged;
    uint8_t rebaseline;

    if (g_lastLinkProbeTickMs == tickMs) return;
    g_lastLinkProbeTickMs = tickMs;
    if (core4CoreDataProbeLink(&bootGeneration, &publishSeq) == 0u) return;
    if ((bootGeneration == g_link.bootGeneration) &&
        (publishSeq == g_lastLinkPublishSeq)) return;
    if (core4CoreDataTryReadLink(&incoming) == 0u) return;
    rebaseline = (uint8_t) ((g_linkBaselinePending != 0u) ||
        ((g_link.magic == CORE4_CORE_LINK_MAGIC) &&
         (incoming.bootGeneration != g_link.bootGeneration)));
    bindingChanged = (uint8_t) (
        (g_link.magic == CORE4_CORE_LINK_MAGIC) &&
        ((incoming.status.ownerSession != g_link.status.ownerSession) ||
         (incoming.status.bindingEpoch != g_link.status.bindingEpoch)));
    if ((g_link.magic != CORE4_CORE_LINK_MAGIC) ||
        (incoming.bootGeneration != g_link.bootGeneration))
    {
        if (g_link.magic == CORE4_CORE_LINK_MAGIC)
        {
            core4CoreDataNoteSessionReset();
        }
        core4CoreDataSyncIngressConsumer(incoming.bootGeneration);
        if (g_vision.appliedSeq != 0u)
        {
            g_vision.appliedSeq++;
            if (g_vision.appliedSeq == 0u) g_vision.appliedSeq = 1u;
            markVisionDirty();
        }
        clearKvmQueues();
        clearPendingBorderRejections();
        g_linkWasFresh = 0u;
        g_lastRemoteRxTick = 0u;
        g_lastRemoteControlTick = 0u;
        g_lastRemoteDiagTick = 0u;
        g_lastRemoteOverlaySeq = 0u;
    }
    else if (bindingChanged != 0u)
    {
        core4CoreDataSyncIngressConsumer(incoming.bootGeneration);
        g_vision.appliedOwnerSession = 0u;
        clearKvmQueues();
        clearPendingBorderRejections();
        g_lastRemoteRxTick = 0u;
        g_lastRemoteControlTick = 0u;
        g_lastRemoteDiagTick = 0u;
        g_lastRemoteOverlaySeq = 0u;
        g_lastParamGlobalStateSeq = incoming.paramGlobalStateSeq;
        g_lastParamGlobalStateTickMs =
            tickMs - CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS;
    }
    if (rebaseline != 0u)
    {
        /* Shared RAM is __no_init.  The first coherent sample establishes only
         * producer identity and sequence; an advancing outer publication must
         * follow before it can become fresh.  READY additionally requires an
         * advancing parameter-state sequence. */
        g_lastLinkPublishSeq = incoming.publishSeq;
        g_lastLinkPublishTickMs = tickMs - CORE4_CORE_SHARED_STALE_MS;
        g_lastParamGlobalStateSeq = incoming.paramGlobalStateSeq;
        g_lastParamGlobalStateTickMs =
            tickMs - CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS;
        g_lastRemoteRxTick = incoming.status.lastValidRxTickMs;
        g_lastRemoteControlTick = incoming.status.cameraControlTickMs;
        g_lastRemoteDiagTick = incoming.status.peerDiagnosticsTickMs;
        g_lastRemoteOverlaySeq = (incoming.status.viewOverlayValid != 0u) ?
            incoming.status.viewOverlay.overlaySeq : 0u;
        g_localRxTick = tickMs;
        g_localControlTick = tickMs;
        g_localDiagTick = tickMs;
        g_localOverlayTick = tickMs;
        incoming.status.lastValidRxTickMs = g_localRxTick;
        incoming.status.cameraControlTickMs = g_localControlTick;
        incoming.status.peerDiagnosticsTickMs = g_localDiagTick;
        incoming.status.viewOverlayTickMs = g_localOverlayTick;
        g_link = incoming;
        g_linkBaselinePending = 0u;
        return;
    }
    if (incoming.publishSeq != g_lastLinkPublishSeq)
    {
        g_lastLinkPublishSeq = incoming.publishSeq;
        g_lastLinkPublishTickMs = tickMs;
        if (incoming.paramGlobalStateSeq == 0u)
        {
            g_lastParamGlobalStateSeq = 0u;
            g_lastParamGlobalStateTickMs =
                tickMs - CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS;
        }
        else if ((incoming.paramGlobalStateSeq !=
                     g_lastParamGlobalStateSeq) ||
                 ((g_linkWasFresh == 0u) &&
                  (paramSyncGlobalStateIsValid(
                       &incoming.paramGlobalState) != 0u) &&
                  ((incoming.paramGlobalState.flags &
                       PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u)))
        {
            g_lastParamGlobalStateSeq = incoming.paramGlobalStateSeq;
            g_lastParamGlobalStateTickMs = tickMs;
        }
    }
    if (incoming.status.lastValidRxTickMs != g_lastRemoteRxTick)
    {
        g_lastRemoteRxTick = incoming.status.lastValidRxTickMs;
        g_localRxTick = tickMs;
    }
    if (incoming.status.cameraControlTickMs != g_lastRemoteControlTick)
    {
        g_lastRemoteControlTick = incoming.status.cameraControlTickMs;
        g_localControlTick = tickMs;
    }
    if (incoming.status.peerDiagnosticsTickMs != g_lastRemoteDiagTick)
    {
        g_lastRemoteDiagTick = incoming.status.peerDiagnosticsTickMs;
        g_localDiagTick = tickMs;
    }
    if ((incoming.status.viewOverlayValid != 0u) &&
        (incoming.status.viewOverlay.overlaySeq != g_lastRemoteOverlaySeq))
    {
        g_lastRemoteOverlaySeq = incoming.status.viewOverlay.overlaySeq;
        g_localOverlayTick = tickMs;
    }
    incoming.status.lastValidRxTickMs = g_localRxTick;
    incoming.status.cameraControlTickMs = g_localControlTick;
    incoming.status.peerDiagnosticsTickMs = g_localDiagTick;
    incoming.status.viewOverlayTickMs = g_localOverlayTick;
    g_link = incoming;
}

static uint8_t linkFresh(void)
{
    return (uint8_t) ((g_link.magic == CORE4_CORE_LINK_MAGIC) &&
        ((uint32_t) (g_tickMs - g_lastLinkPublishTickMs) <
            CORE4_CORE_SHARED_STALE_MS));
}

static uint8_t paramGlobalStateFresh(void)
{
    return (uint8_t) ((linkFresh() != 0u) &&
        (g_link.paramGlobalStateSeq != 0u) &&
        (g_link.paramGlobalStateSeq == g_lastParamGlobalStateSeq) &&
        ((uint32_t) (g_tickMs - g_lastParamGlobalStateTickMs) <
            CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS) &&
        (paramSyncGlobalStateIsValid(&g_link.paramGlobalState) != 0u));
}

void core4LinkCore4Init(uint32_t tickMs)
{
    core4CoreDataTimingInit();
    memset(&g_link, 0, sizeof(g_link));
    memset(&g_vision, 0, sizeof(g_vision));
    g_tickMs = tickMs;
    g_lastLinkProbeTickMs = UINT32_MAX;
    g_lastVisionPublishTickMs = tickMs;
    g_lastParamGlobalStateSeq = 0u;
    g_lastParamGlobalStateTickMs =
        tickMs - CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS;
    g_visionDirty = 0u;
    clearPendingBorderRejections();
    g_linkWasFresh = 0u;
    g_linkBaselinePending = 1u;
    clearKvmQueues();
    g_vision.magic = CORE4_CORE_VISION_MAGIC;
    g_vision.abiVersion = CORE4_CORE_ABI_VERSION;
    g_vision.payloadBytes = sizeof(g_vision);
    g_vision.bootGeneration = core4CoreDataMakeBootGeneration(0xC4710001u);
    core4CoreDataResetEgress(g_vision.bootGeneration);
    g_vision.beginGeneration = 2u;
    g_vision.endGeneration = 2u;
    publishVision();
    refreshLink(tickMs);
}

void core4LinkCore4SetVisionReady(uint8_t ready)
{
    ready = (uint8_t) (ready != 0u);
    if ((g_vision.visionReadySeq == 0u) || (g_vision.visionReady != ready))
    {
        g_vision.visionReady = ready;
        g_vision.visionReadySeq++;
        markVisionDirty();
    }
}

void core4LinkCore4Poll(uint32_t tickMs)
{
    core4CoreIngressEvent event;
    g_tickMs = tickMs;
    refreshLink(tickMs);
    if (linkFresh() == 0u)
    {
        if (g_linkWasFresh != 0u)
        {
            core4CoreDataNoteSharedStale();
            core4CoreDataSyncIngressConsumer(g_link.bootGeneration);
            clearKvmQueues();
            clearPendingBorderRejections();
        }
        g_linkWasFresh = 0u;
        return;
    }
    g_linkWasFresh = 1u;
    flushPendingBorderRejections();
    while ((g_controlCount < CORE4_CORE_LOCAL_KVM_DEPTH) &&
        (g_eventCount < CORE4_CORE_LOCAL_KVM_DEPTH) &&
        (core4CoreDataPopIngress(&event, g_link.bootGeneration) != 0u))
    {
        if (event.kind == CORE4_CORE_INGRESS_KVM_CONTROL)
        {
            g_controlQueue[g_controlHead] = event.payload.control;
            g_controlHead = (uint8_t) ((g_controlHead + 1u) %
                CORE4_CORE_LOCAL_KVM_DEPTH);
            g_controlCount++;
        }
        else if (event.kind == CORE4_CORE_INGRESS_KVM_EVENT)
        {
            g_eventQueue[g_eventHead] = event.payload.event;
            g_eventHead = (uint8_t) ((g_eventHead + 1u) %
                CORE4_CORE_LOCAL_KVM_DEPTH);
            g_eventCount++;
        }
    }
}

void core4LinkCore4FlushControl(uint32_t tickMs)
{
    flushVision(tickMs);
}

void core4LinkCore4FlushTx(uint32_t tickMs)
{
    flushVision(tickMs);
}

void core4LinkCore4RxIsr(void)
{
}

void core4LinkCore4GetStatus(core4LinkCore4Status *status)
{
    if (status == NULL) return;
    if (linkFresh() != 0u)
    {
        *status = g_link.status;
    }
    else
    {
        memset(status, 0, sizeof(*status));
        status->stagedMode = 0xFFu;
        status->appliedMode = 0xFFu;
    }
}

uint32_t core4LinkCore4GetLocalBootGeneration(void)
{
    return g_vision.bootGeneration;
}

uint8_t core4LinkCore4GetStagedConfig(observerLinkSharedConfig *config)
{
    if ((config == NULL) || (linkFresh() == 0u) ||
        (g_link.stagedConfigSeq == 0u)) return 0u;
    *config = g_link.stagedConfig;
    return 1u;
}

uint8_t core4LinkCore4MarkConfigApplied(uint32_t ownerSession,
    uint32_t revision, uint32_t hash, uint8_t appliedMode)
{
    if ((linkFresh() == 0u) ||
        ((g_vision.appliedSeq != 0u) &&
         (g_link.appliedConsumedSeq != g_vision.appliedSeq) &&
         (g_vision.appliedOwnerSession == ownerSession))) return 0u;
    g_vision.appliedOwnerSession = ownerSession;
    g_vision.appliedRevision = revision;
    g_vision.appliedHash = hash;
    g_vision.appliedMode = appliedMode;
    g_vision.appliedSeq++;
    if (g_vision.appliedSeq == 0u) g_vision.appliedSeq = 1u;
    markVisionDirty();
    return 1u;
}

uint8_t core4LinkCore4TakeKvmControl(observerLinkKvmControl *control)
{
    if ((control == NULL) || (linkFresh() == 0u) ||
        (g_controlCount == 0u)) return 0u;
    *control = g_controlQueue[g_controlTail];
    g_controlTail = (uint8_t) ((g_controlTail + 1u) %
        CORE4_CORE_LOCAL_KVM_DEPTH);
    g_controlCount--;
    return 1u;
}

uint8_t core4LinkCore4TakeKvmEvent(observerLinkKvmEvent *event)
{
    if ((event == NULL) || (linkFresh() == 0u) ||
        (g_eventCount == 0u)) return 0u;
    *event = g_eventQueue[g_eventTail];
    g_eventTail = (uint8_t) ((g_eventTail + 1u) %
        CORE4_CORE_LOCAL_KVM_DEPTH);
    g_eventCount--;
    return 1u;
}

uint8_t core4LinkCore4QueueKvmAck(const observerLinkKvmAck *ack)
{
    core4CoreEgressEvent event;
    if (ack == NULL) return 0u;
    memset(&event, 0, sizeof(event));
    event.kind = CORE4_CORE_EGRESS_KVM_ACK;
    event.payload.ack = *ack;
    return core4CoreDataPushEgress(&event);
}

uint8_t core4LinkCore4QueueKvmMenuStatus(const observerLinkKvmMenuStatus *status)
{
    core4CoreEgressEvent event;
    if (status == NULL) return 0u;
    memset(&event, 0, sizeof(event));
    event.kind = CORE4_CORE_EGRESS_KVM_MENU;
    event.payload.menuStatus = *status;
    return core4CoreDataPushEgress(&event);
}

uint8_t core4LinkCore4QueuePlanningTrackSnapshot(
    const observerLinkPlanningTrackSnapshot *snapshot)
{
    core4CoreEgressEvent rejection;
    core4CoreBorderRejection *event;
    uint8_t i;
    if (snapshot == NULL) return 0u;

    flushPendingBorderRejections();
    if (g_pendingBorderRejectionValid != 0u)
    {
        if ((g_pendingBorderRejection.ownerSession != snapshot->ownerSession) ||
            (g_pendingBorderRejection.revision != snapshot->revision) ||
            (g_pendingBorderRejection.hash != snapshot->hash))
        {
            clearPendingBorderRejections();
        }
    }

    memset(&rejection, 0, sizeof(rejection));
    rejection.kind = CORE4_CORE_EGRESS_BORDER_REJECTION;
    event = &rejection.payload.borderRejection;
    event->ownerSession = snapshot->ownerSession;
    event->revision = snapshot->revision;
    event->hash = snapshot->hash;
    event->trackerFrameSeq = snapshot->trackerFrameSeq;
    for (i = 0u; i < snapshot->retainedCount; i++)
    {
        const observerLinkPlanningTrack *track = &snapshot->tracks[i];
        if ((track->flags &
                OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED) == 0u) continue;
        if ((track->trackId == 0u) ||
            (event->rejectedCount >= CORE4_CORE_REJECTION_TRACK_MAX))
            return 0u;
        event->rejectedTrackIds[event->rejectedCount++] = track->trackId;
    }
    if (event->rejectedCount != 0u)
    {
        uint16_t uniqueAdded = 0u;
        if (g_pendingBorderRejectionValid == 0u)
        {
            g_pendingBorderRejection.ownerSession = event->ownerSession;
            g_pendingBorderRejection.revision = event->revision;
            g_pendingBorderRejection.hash = event->hash;
            g_pendingBorderRejection.trackerFrameSeq = event->trackerFrameSeq;
            g_pendingBorderRejectionValid = 1u;
        }
        for (i = 0u; i < event->rejectedCount; i++)
        {
            uint16_t j;
            for (j = 0u; j < g_pendingBorderRejection.count; j++)
                if (g_pendingBorderRejection.trackIds[j] ==
                    event->rejectedTrackIds[i]) break;
            if (j == g_pendingBorderRejection.count) uniqueAdded++;
        }
        if ((uint32_t) g_pendingBorderRejection.count + uniqueAdded >
            CORE4_CORE_REJECTION_BACKLOG_MAX) return 0u;
        for (i = 0u; i < event->rejectedCount; i++)
        {
            uint16_t j;
            for (j = 0u; j < g_pendingBorderRejection.count; j++)
                if (g_pendingBorderRejection.trackIds[j] ==
                    event->rejectedTrackIds[i]) break;
            if (j == g_pendingBorderRejection.count)
                g_pendingBorderRejection.trackIds[
                    g_pendingBorderRejection.count++] =
                    event->rejectedTrackIds[i];
        }
        if (observerLinkSequenceIsNewer(event->trackerFrameSeq,
                g_pendingBorderRejection.trackerFrameSeq) != 0u)
            g_pendingBorderRejection.trackerFrameSeq = event->trackerFrameSeq;
        flushPendingBorderRejections();
    }
    g_vision.planningSnapshot = *snapshot;
    g_vision.planningSeq++;
    markVisionDirty();
    return 1u;
}

uint8_t core4LinkCore4PublishHealth(const observerLinkHealth *health)
{
    if ((health == NULL) ||
        (health->sourceId != OBSERVER_LINK_SOURCE_CORE4)) return 0u;
    g_vision.health = *health;
    g_vision.healthSeq++;
    if (g_vision.healthSeq == 0u) g_vision.healthSeq++;
    markVisionDirty();
    return 1u;
}

uint8_t core4LinkCore4GetViewOverlay(observerLinkViewOverlay *overlay,
    uint32_t tickMs, uint32_t timeoutMs, uint32_t *ageMs)
{
    uint32_t age;
    if ((overlay == NULL) || (linkFresh() == 0u) ||
        (g_link.status.viewOverlayValid == 0u)) return 0u;
    age = tickMs - g_localOverlayTick;
    if (ageMs != NULL) *ageMs = age;
    if (age > timeoutMs) return 0u;
    *overlay = g_link.status.viewOverlay;
    return 1u;
}

uint8_t core4LinkCore4QueueParamGlobalRequest(
    const paramSyncGlobalRequest *request)
{
    if ((request == NULL) || (paramSyncGlobalRequestIsValid(request) == 0u) ||
        (request->origin != OBSERVER_LINK_SOURCE_CORE4)) return 0u;
    if ((g_vision.paramGlobalRequestSeq != 0u) &&
        (g_vision.paramGlobalRequest.producerBootGeneration ==
            request->producerBootGeneration) &&
        (g_vision.paramGlobalRequest.sequence == request->sequence)) return 1u;
    g_vision.paramGlobalRequest = *request;
    g_vision.paramGlobalRequestSeq++;
    if (g_vision.paramGlobalRequestSeq == 0u)
        g_vision.paramGlobalRequestSeq = 1u;
    markVisionDirty();
    return 1u;
}

uint8_t core4LinkCore4TakeParamGlobalState(paramSyncGlobalState *state)
{
    if ((state == NULL) ||
        (core4LinkCore4IsParamGlobalStateValid() == 0u)) return 0u;
    *state = g_link.paramGlobalState;
    if (g_vision.paramGlobalStateConsumedSeq !=
        g_link.paramGlobalStateSeq)
    {
        g_vision.paramGlobalStateConsumedSeq =
            g_link.paramGlobalStateSeq;
        markVisionDirty();
    }
    return 1u;
}

uint8_t core4LinkCore4IsParamGlobalStateValid(void)
{
    if (paramGlobalStateFresh() == 0u) return 0u;
    if ((g_link.paramGlobalState.flags &
        PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u) return 1u;
    return (uint8_t) (g_link.status.online != 0u);
}
