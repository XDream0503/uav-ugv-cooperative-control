#include "core0Loop.h"

#include <string.h>

#include "core4CoreDataTransfer.h"
#include "core4LinkCore4.h"
#include "configCore4Runtime.h"
#include "zf_driver_pit.h"

static volatile uint32_t g_linkTickMs;
static core4CoreLinkSnapshot g_linkShared;
static uint32_t g_visionGeneration;
static uint32_t g_visionPublishSeq;
static uint32_t g_visionPublishTickMs;
static uint32_t g_lastVisionProbeTickMs;
static uint32_t g_lastLinkPublishTickMs;
static uint8_t g_visionSharedFresh;
static uint8_t g_wirePaused;
static uint8_t g_forceVisionReadyReplay;
static uint32_t g_visionReadySeq;
static uint32_t g_appliedSeq;
static uint32_t g_planningSeq;
static uint32_t g_healthSeq;
static uint32_t g_paramGlobalRequestSeq;
static uint32_t g_paramGlobalStatePublishSeq;
static uint32_t g_paramGlobalStateConsumedSeq;
static core4CoreIngressEvent g_pendingIngress;
static uint8_t g_pendingIngressValid;
static core4CoreEgressEvent g_pendingEgress;
static uint8_t g_pendingEgressValid;
static core4CoreBorderRejection g_pendingBorderRejection;
static uint8_t g_pendingBorderRejectionValid;

static uint8_t paramGlobalTerminalAwaitingConsume(void)
{
    return (uint8_t) ((g_linkShared.paramGlobalStateSeq != 0u) &&
        (g_paramGlobalStateConsumedSeq !=
            g_linkShared.paramGlobalStateSeq) &&
        (paramSyncGlobalStateIsValid(&g_linkShared.paramGlobalState) != 0u) &&
        ((g_linkShared.paramGlobalState.flags &
            PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u));
}

static void clearSharedParamGlobalState(void)
{
    memset(&g_linkShared.paramGlobalState, 0,
        sizeof(g_linkShared.paramGlobalState));
    g_linkShared.paramGlobalStateSeq = 0u;
}

static void clearSessionPending(void)
{
    memset(&g_pendingIngress, 0, sizeof(g_pendingIngress));
    memset(&g_pendingEgress, 0, sizeof(g_pendingEgress));
    memset(&g_pendingBorderRejection, 0,
        sizeof(g_pendingBorderRejection));
    g_pendingIngressValid = 0u;
    g_pendingEgressValid = 0u;
    g_pendingBorderRejectionValid = 0u;
}

static uint8_t mergePendingBorderRejections(
    observerLinkPlanningTrackSnapshot *snapshot)
{
    if ((snapshot == NULL) || (g_pendingBorderRejectionValid == 0u)) return 0u;
    if ((snapshot->ownerSession != g_pendingBorderRejection.ownerSession) ||
        (snapshot->revision != g_pendingBorderRejection.revision) ||
        (snapshot->hash != g_pendingBorderRejection.hash))
        return 0u;
    return core4CoreBorderRejectionMerge(&g_pendingBorderRejection, snapshot);
}

static void commitPendingBorderRejections(uint8_t delivered)
{
    if ((delivered == 0u) ||
        (delivered > g_pendingBorderRejection.rejectedCount)) return;
    g_pendingBorderRejection.rejectedCount = (uint8_t)
        (g_pendingBorderRejection.rejectedCount - delivered);
    if (g_pendingBorderRejection.rejectedCount == 0u)
    {
        memset(&g_pendingBorderRejection, 0,
            sizeof(g_pendingBorderRejection));
        g_pendingBorderRejectionValid = 0u;
        return;
    }
    memmove(g_pendingBorderRejection.rejectedTrackIds,
        &g_pendingBorderRejection.rejectedTrackIds[delivered],
        (size_t) g_pendingBorderRejection.rejectedCount * sizeof(uint16_t));
}

static void publishLinkSnapshot(uint32_t tickMs, uint8_t force)
{
    observerLinkSharedConfig staged;
    core4LinkCore4Status status;

    if ((force == 0u) && (g_lastLinkPublishTickMs == tickMs)) return;
    g_lastLinkPublishTickMs = tickMs;
    core4LinkCore4GetStatus(&status);
    if ((status.ownerSession != g_linkShared.status.ownerSession) ||
        (status.bindingEpoch != g_linkShared.status.bindingEpoch))
    {
        clearSessionPending();
        core4CoreDataResetIngress(g_linkShared.bootGeneration);
        if (g_visionGeneration != 0u)
            core4CoreDataSyncEgressConsumer(g_visionGeneration);
    }
    g_linkShared.status = status;
    if (paramGlobalTerminalAwaitingConsume() == 0u)
    {
        paramSyncGlobalState state;
        if (core4LinkCore4TakeParamGlobalState(&state) != 0u)
        {
            g_linkShared.paramGlobalState = state;
            g_paramGlobalStatePublishSeq++;
            if (g_paramGlobalStatePublishSeq == 0u)
            {
                g_paramGlobalStatePublishSeq = 1u;
                g_paramGlobalStateConsumedSeq = 0u;
            }
            g_linkShared.paramGlobalStateSeq =
                g_paramGlobalStatePublishSeq;
        }
    }
    if (((g_wirePaused != 0u) ||
         (core4LinkCore4IsParamGlobalStateValid() == 0u)) &&
        (paramGlobalTerminalAwaitingConsume() == 0u))
        clearSharedParamGlobalState();
    if (g_wirePaused != 0u)
    {
        uint32_t localSession = g_linkShared.status.localSession;
        memset(&g_linkShared.status, 0, sizeof(g_linkShared.status));
        g_linkShared.status.localSession = localSession;
        g_linkShared.status.stagedMode = 0xFFu;
        g_linkShared.status.appliedMode = 0xFFu;
        memset(&g_linkShared.stagedConfig, 0, sizeof(g_linkShared.stagedConfig));
        g_linkShared.stagedConfigSeq = 0u;
        if (paramGlobalTerminalAwaitingConsume() == 0u)
            clearSharedParamGlobalState();
    }
    else if (core4LinkCore4GetStagedConfig(&staged) != 0u)
    {
        if ((g_linkShared.stagedConfigSeq == 0u) ||
            (memcmp(&staged, &g_linkShared.stagedConfig, sizeof(staged)) != 0))
        {
            g_linkShared.stagedConfig = staged;
            g_linkShared.stagedConfigSeq++;
        }
    }
    else
    {
        memset(&g_linkShared.stagedConfig, 0, sizeof(g_linkShared.stagedConfig));
        g_linkShared.stagedConfigSeq = 0u;
    }
    g_linkShared.publishSeq++;
    g_linkShared.beginGeneration += 2u;
    if (g_linkShared.beginGeneration == 0u) g_linkShared.beginGeneration = 2u;
    g_linkShared.endGeneration = g_linkShared.beginGeneration;
    core4CoreDataWriteLink(&g_linkShared);
}

static void consumeVisionSnapshot(void)
{
    core4CoreVisionSnapshot vision;
    uint32_t bootGeneration;
    uint32_t publishSeq;

    if (g_lastVisionProbeTickMs != g_linkTickMs)
    {
        g_lastVisionProbeTickMs = g_linkTickMs;
        if ((core4CoreDataProbeVision(&bootGeneration, &publishSeq) != 0u) &&
            ((bootGeneration != g_visionGeneration) ||
             (publishSeq != g_visionPublishSeq)) &&
            (core4CoreDataTryReadVision(&vision) != 0u))
        {
            if (vision.bootGeneration != g_visionGeneration)
            {
                uint32_t previousGeneration = g_visionGeneration;
                core4CoreDataSyncEgressConsumer(vision.bootGeneration);
                g_visionGeneration = vision.bootGeneration;
                g_visionPublishSeq = 0u;
                g_visionReadySeq = 0u;
                g_appliedSeq = 0u;
                g_planningSeq = 0u;
                g_healthSeq = 0u;
                g_paramGlobalRequestSeq = 0u;
                g_paramGlobalStateConsumedSeq = 0u;
                clearSessionPending();
                g_forceVisionReadyReplay = 1u;
                g_wirePaused = 0u;
                if (previousGeneration != 0u)
                {
                    core4CoreDataNoteSessionReset();
                    core4LinkCore4Init(g_linkTickMs);
                }
            }
            if (vision.publishSeq != g_visionPublishSeq)
            {
                if (g_visionSharedFresh == 0u)
                {
                    clearSessionPending();
                    g_forceVisionReadyReplay = 1u;
                    g_wirePaused = 0u;
                }
                g_visionPublishSeq = vision.publishSeq;
                g_visionPublishTickMs = g_linkTickMs;
                g_visionSharedFresh = 1u;
            }
            if (g_visionSharedFresh != 0u)
            {
                if ((g_forceVisionReadyReplay != 0u) ||
                    (vision.visionReadySeq != g_visionReadySeq))
                {
                    core4LinkCore4SetVisionReady(vision.visionReady);
                    g_visionReadySeq = vision.visionReadySeq;
                    g_forceVisionReadyReplay = 0u;
                }
                if ((vision.appliedSeq != 0u) &&
                    (vision.appliedSeq != g_appliedSeq) &&
                    (core4LinkCore4MarkConfigApplied(vision.appliedOwnerSession,
                        vision.appliedRevision, vision.appliedHash,
                        vision.appliedMode) != 0u))
                {
                    g_appliedSeq = vision.appliedSeq;
                    g_linkShared.appliedConsumedSeq = g_appliedSeq;
                }
                if ((vision.planningSeq != 0u) &&
                    (vision.planningSeq != g_planningSeq))
                {
                    uint8_t delivered;
                    /* wire时间戳在cm7_0域重锚；相机真实新鲜度由HEALTH seq/age独立证明。 */
                    vision.planningSnapshot.captureTickMs = g_linkTickMs;
                    delivered = mergePendingBorderRejections(
                        &vision.planningSnapshot);
                    if (core4LinkCore4QueuePlanningTrackSnapshot(
                            &vision.planningSnapshot) != 0u)
                    {
                        g_planningSeq = vision.planningSeq;
                        commitPendingBorderRejections(delivered);
                    }
                }
                if ((vision.healthSeq != 0u) &&
                    (vision.healthSeq != g_healthSeq) &&
                    (core4LinkCore4PublishHealth(&vision.health) != 0u))
                {
                    g_healthSeq = vision.healthSeq;
                }
                if ((vision.paramGlobalRequestSeq != 0u) &&
                    (vision.paramGlobalRequestSeq != g_paramGlobalRequestSeq) &&
                    (core4LinkCore4QueueParamGlobalRequest(
                         &vision.paramGlobalRequest) != 0u))
                {
                    g_paramGlobalRequestSeq = vision.paramGlobalRequestSeq;
                }
                if ((vision.paramGlobalStateConsumedSeq != 0u) &&
                    (vision.paramGlobalStateConsumedSeq ==
                        g_linkShared.paramGlobalStateSeq))
                {
                    g_paramGlobalStateConsumedSeq =
                        vision.paramGlobalStateConsumedSeq;
                }
            }
        }
    }
    if ((g_visionSharedFresh != 0u) &&
        ((uint32_t) (g_linkTickMs - g_visionPublishTickMs) >=
            CORE4_CORE_SHARED_STALE_MS))
    {
        g_visionSharedFresh = 0u;
        g_wirePaused = 1u;
        g_forceVisionReadyReplay = 1u;
        clearSessionPending();
        core4LinkCore4SetVisionReady(0u);
        core4CoreDataNoteSharedStale();
    }
}

static void forwardKvmIngress(void)
{
    if ((g_pendingIngressValid != 0u) &&
        (core4CoreDataPushIngress(&g_pendingIngress) != 0u))
    {
        g_pendingIngressValid = 0u;
    }
    if (g_pendingIngressValid != 0u) return;
    memset(&g_pendingIngress, 0, sizeof(g_pendingIngress));
    if (core4LinkCore4TakeKvmControl(
        &g_pendingIngress.payload.control) != 0u)
    {
        g_pendingIngress.kind = CORE4_CORE_INGRESS_KVM_CONTROL;
        g_pendingIngressValid = 1u;
    }
    else if (core4LinkCore4TakeKvmEvent(
        &g_pendingIngress.payload.event) != 0u)
    {
        g_pendingIngress.kind = CORE4_CORE_INGRESS_KVM_EVENT;
        g_pendingIngressValid = 1u;
    }
    if ((g_pendingIngressValid != 0u) &&
        (core4CoreDataPushIngress(&g_pendingIngress) != 0u))
    {
        g_pendingIngressValid = 0u;
    }
}

static uint8_t retainBorderRejection(
    const core4CoreBorderRejection *event)
{
    return core4CoreBorderRejectionAppend(&g_pendingBorderRejection,
        &g_pendingBorderRejectionValid, event);
}

static void consumeKvmEgress(void)
{
    uint8_t accepted = 0u;
    if (g_pendingEgressValid == 0u)
    {
        g_pendingEgressValid = core4CoreDataPopEgress(&g_pendingEgress,
            g_visionGeneration);
    }
    if (g_pendingEgressValid == 0u) return;
    if (g_pendingEgress.kind == CORE4_CORE_EGRESS_KVM_ACK)
    {
        accepted = core4LinkCore4QueueKvmAck(&g_pendingEgress.payload.ack);
    }
    else if (g_pendingEgress.kind == CORE4_CORE_EGRESS_KVM_MENU)
    {
        accepted = core4LinkCore4QueueKvmMenuStatus(
            &g_pendingEgress.payload.menuStatus);
    }
    else if (g_pendingEgress.kind == CORE4_CORE_EGRESS_BORDER_REJECTION)
    {
        accepted = retainBorderRejection(
            &g_pendingEgress.payload.borderRejection);
    }
    else
    {
        accepted = 1u;
    }
    if (accepted != 0u) g_pendingEgressValid = 0u;
}

void processInit(void)
{
    core4CoreDataTimingInit();
    memset(&g_linkShared, 0, sizeof(g_linkShared));
    g_linkShared.magic = CORE4_CORE_LINK_MAGIC;
    g_linkShared.abiVersion = CORE4_CORE_ABI_VERSION;
    g_linkShared.payloadBytes = sizeof(g_linkShared);
    g_linkShared.bootGeneration = core4CoreDataMakeBootGeneration(0xC4700001u);
    g_lastVisionProbeTickMs = UINT32_MAX;
    g_lastLinkPublishTickMs = UINT32_MAX;
    g_wirePaused = 1u;
    g_forceVisionReadyReplay = 1u;
    g_paramGlobalStatePublishSeq = 0u;
    g_paramGlobalStateConsumedSeq = 0u;
    core4CoreDataResetIngress(g_linkShared.bootGeneration);
    g_linkShared.beginGeneration = 2u;
    g_linkShared.endGeneration = 2u;
    core4LinkCore4Init(0u);
    publishLinkSnapshot(0u, 1u);
    pit_ms_init(PIT_CH0, CORE4_RUNTIME_PIT_MS);
}

void pitProcess0(void)
{
    g_linkTickMs += CORE4_RUNTIME_PIT_MS;
}

void whileProcess(void)
{
    uint32_t tickMs = g_linkTickMs;
    if (g_wirePaused == 0u) consumeKvmEgress();
    consumeVisionSnapshot();
    if (g_wirePaused == 0u)
    {
        consumeKvmEgress();
        core4LinkCore4Poll(tickMs);
        forwardKvmIngress();
        core4LinkCore4FlushControl(tickMs);
        core4LinkCore4FlushTx(tickMs);
    }
    publishLinkSnapshot(tickMs, 0u);
}
