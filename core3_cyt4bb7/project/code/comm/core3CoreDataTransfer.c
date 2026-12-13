#include "core3CoreDataTransfer.h"

#include <string.h>

#include "cy_device_headers.h"

/* Core-local live snapshot. It is deliberately not placed in shared RAM and
 * is only exposed to business code through the copy-out getter. */
static core3CoreDataDiagnostics g_core3CoreDataDiagnosticsLive;

static uint8_t core3CoreSequenceIsNewer(uint32_t candidate,
    uint32_t reference)
{
    uint32_t delta = candidate - reference;
    return (uint8_t) ((delta != 0u) && (delta < 0x80000000u));
}

static void saturatingIncrement(uint32_t *value)
{
    if (*value != UINT32_MAX) (*value)++;
}

static void saturatingAdd(uint32_t *value, uint32_t amount)
{
    if ((UINT32_MAX - *value) < amount) *value = UINT32_MAX;
    else *value += amount;
}

static void saturatingAdd64(uint64_t *value, uint32_t amount)
{
    if ((UINT64_MAX - *value) < amount) *value = UINT64_MAX;
    else *value += amount;
}

void core3CoreDataTimingInit(void)
{
    uint32_t before;

    if ((g_core3CoreDataDiagnosticsLive.timingInitialized != 0u) &&
        (g_core3CoreDataDiagnosticsLive.timingValid != 0u)) return;
    g_core3CoreDataDiagnosticsLive.timingInitialized = 1u;
    g_core3CoreDataDiagnosticsLive.timingValid = 0u;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0u) return;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
    {
        DWT->CYCCNT = 0u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    __DSB();
    __ISB();
    before = DWT->CYCCNT;
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    if (((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u) &&
        (DWT->CYCCNT != before))
    {
        g_core3CoreDataDiagnosticsLive.timingValid = 1u;
    }
}

static uint8_t timingBegin(uint32_t *startCycles)
{
    if ((startCycles == NULL) ||
        (g_core3CoreDataDiagnosticsLive.timingValid == 0u)) return 0u;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
    {
        g_core3CoreDataDiagnosticsLive.timingValid = 0u;
        return 0u;
    }
    *startCycles = DWT->CYCCNT;
    return 1u;
}

static void timingEnd(uint8_t valid, uint32_t startCycles)
{
    uint32_t elapsed;

    if (valid == 0u)
    {
        saturatingIncrement(
            &g_core3CoreDataDiagnosticsLive.timingInvalidSampleCount);
        return;
    }
    elapsed = DWT->CYCCNT - startCycles;
    if (((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u) || (elapsed == 0u))
    {
        g_core3CoreDataDiagnosticsLive.timingValid = 0u;
        saturatingIncrement(
            &g_core3CoreDataDiagnosticsLive.timingInvalidSampleCount);
        return;
    }
    saturatingIncrement(&g_core3CoreDataDiagnosticsLive.timingSampleCount);
    saturatingAdd64(&g_core3CoreDataDiagnosticsLive.timingTotalCycles, elapsed);
    if (g_core3CoreDataDiagnosticsLive.timingMaxCycles < elapsed)
    {
        g_core3CoreDataDiagnosticsLive.timingMaxCycles = elapsed;
    }
}

/* Each image owns a cache-line-isolated retained pair in core-local RAM. */
typedef struct
{
    uint32_t counter;
    uint32_t counterInverse;
    uint8_t padding[24];
} core3CoreBootState;

#pragma data_alignment = 32
__no_init static core3CoreBootState core3CoreBootStateRetained;

#pragma location = CORE3_CORE_LINK_REGION_ADDR
__no_init volatile core3CoreLinkSnapshot core3CoreLinkRegion;

#pragma location = CORE3_CORE_VISION_REGION_ADDR
__no_init volatile core3CoreVisionSnapshot core3CoreVisionRegion;

#define CORE3_CORE_QUEUE_DEPTH (4u)
#define CORE3_CORE_QUEUE_MASK  (CORE3_CORE_QUEUE_DEPTH - 1u)

typedef struct
{
    uint32_t producerBootGeneration;
    uint32_t sequence;
    uint32_t payloadBytes;
    uint32_t commit;
    uint8_t payload[112];
} core3CoreCommittedSlot;

typedef struct
{
    volatile uint32_t producerBootGeneration;
    volatile uint32_t head;
    uint8_t producerPadding[24];
    volatile uint32_t consumerBootGeneration;
    volatile uint32_t tail;
    uint8_t consumerPadding[24];
    core3CoreCommittedSlot slots[CORE3_CORE_QUEUE_DEPTH];
} core3CoreQueueRegion;

#define CORE3_CORE_QUEUE_COMMIT (0xC35A0000u)

typedef char core3Core_queue_depth_assert[
    ((CORE3_CORE_QUEUE_DEPTH & CORE3_CORE_QUEUE_MASK) == 0u) ? 1 : -1];
typedef char core3Core_queue_region_size_assert[
    (sizeof(core3CoreQueueRegion) == 0x240u) ? 1 : -1];
typedef char core3Core_queue_slot_size_assert[
    (sizeof(core3CoreCommittedSlot) == 128u) ? 1 : -1];
typedef char core3Core_ingress_slot_size_assert[
    (sizeof(core3CoreIngressEvent) <= 112u) ? 1 : -1];
typedef char core3Core_egress_slot_size_assert[
    (sizeof(core3CoreEgressEvent) <= 112u) ? 1 : -1];

#pragma location = CORE3_CORE_INGRESS_QUEUE_ADDR
__no_init volatile core3CoreQueueRegion core3CoreIngressQueue;

#pragma location = CORE3_CORE_EGRESS_QUEUE_ADDR
__no_init volatile core3CoreQueueRegion core3CoreEgressQueue;

static uint8_t snapshotStable(const void *first, const void *second,
    uint32_t size, uint32_t magic, uint32_t begin, uint32_t end)
{
    const core3CoreLinkSnapshot *header = (const core3CoreLinkSnapshot *) second;
    return (uint8_t) ((memcmp(first, second, size) == 0) &&
        (header->magic == magic) &&
        (header->abiVersion == CORE3_CORE_ABI_VERSION) &&
        (header->payloadBytes == size) &&
        (begin != 0u) && (begin == end));
}

static uint8_t probeSnapshot(volatile core3CoreLinkSnapshot *region,
    uint32_t magic, uint32_t payloadBytes, uint32_t *bootGeneration,
    uint32_t *publishSeq, uint32_t *probeCount)
{
    uint32_t begin;
    uint32_t observedMagic;
    uint32_t abiVersion;
    uint32_t observedBytes;
    uint32_t boot;
    uint32_t seq;

    if ((bootGeneration == NULL) || (publishSeq == NULL)) return 0u;
    saturatingIncrement(probeCount);
    SCB_InvalidateDCache_by_Addr((volatile void *) region, 32u);
    begin = region->beginGeneration;
    observedMagic = region->magic;
    abiVersion = region->abiVersion;
    observedBytes = region->payloadBytes;
    boot = region->bootGeneration;
    seq = region->publishSeq;
    if ((begin == 0u) || (observedMagic != magic) ||
        (abiVersion != CORE3_CORE_ABI_VERSION) ||
        (observedBytes != payloadBytes) || (boot == 0u) || (seq == 0u))
    {
        return 0u;
    }
    *bootGeneration = boot;
    *publishSeq = seq;
    return 1u;
}

uint32_t core3CoreDataMakeBootGeneration(uint32_t salt)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    uint32_t generation;

    SCB_InvalidateDCache_by_Addr(
        (volatile void *) &core3CoreBootStateRetained,
        sizeof(core3CoreBootStateRetained));
    if (core3CoreBootStateRetained.counterInverse !=
        ~core3CoreBootStateRetained.counter)
    {
        core3CoreBootStateRetained.counter =
            DWT->CYCCNT ^ salt ^ 0x6D2B79F5u;
    }
    core3CoreBootStateRetained.counter++;
    if (core3CoreBootStateRetained.counter == 0u)
    {
        core3CoreBootStateRetained.counter = 1u;
    }
    core3CoreBootStateRetained.counterInverse =
        ~core3CoreBootStateRetained.counter;
    SCB_CleanDCache_by_Addr(
        (volatile void *) &core3CoreBootStateRetained,
        sizeof(core3CoreBootStateRetained));
    __DSB();
    generation = core3CoreBootStateRetained.counter;
    timingEnd(timingValid, startCycles);
    return generation;
}

uint8_t core3CoreDataProbeLink(uint32_t *bootGeneration, uint32_t *publishSeq)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    uint8_t result = probeSnapshot(&core3CoreLinkRegion, CORE3_CORE_LINK_MAGIC,
        sizeof(core3CoreLinkRegion), bootGeneration, publishSeq,
        &g_core3CoreDataDiagnosticsLive.linkProbeCount);
    timingEnd(timingValid, startCycles);
    return result;
}

uint8_t core3CoreDataProbeVision(uint32_t *bootGeneration, uint32_t *publishSeq)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    uint8_t result = probeSnapshot(
        (volatile core3CoreLinkSnapshot *) &core3CoreVisionRegion,
        CORE3_CORE_VISION_MAGIC, sizeof(core3CoreVisionRegion), bootGeneration,
        publishSeq, &g_core3CoreDataDiagnosticsLive.visionProbeCount);
    timingEnd(timingValid, startCycles);
    return result;
}

void core3CoreDataWriteLink(const core3CoreLinkSnapshot *snapshot)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    if (snapshot == NULL)
    {
        timingEnd(timingValid, startCycles);
        return;
    }
    memcpy((void *) &core3CoreLinkRegion, snapshot, sizeof(*snapshot));
    __DMB();
    SCB_CleanDCache_by_Addr((volatile void *) &core3CoreLinkRegion,
        sizeof(core3CoreLinkRegion));
    __DSB();
    saturatingIncrement(&g_core3CoreDataDiagnosticsLive.linkPublishCount);
    saturatingAdd(&g_core3CoreDataDiagnosticsLive.linkPublishBytes,
        sizeof(core3CoreLinkRegion));
    timingEnd(timingValid, startCycles);
}

uint8_t core3CoreDataTryReadLink(core3CoreLinkSnapshot *snapshot)
{
    core3CoreLinkSnapshot first;
    core3CoreLinkSnapshot second;
    uint8_t attempt;
    uint8_t result = 0u;
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    if (snapshot == NULL)
    {
        timingEnd(timingValid, startCycles);
        return 0u;
    }
    saturatingIncrement(&g_core3CoreDataDiagnosticsLive.linkReadAttempts);
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void *) &core3CoreLinkRegion,
            sizeof(core3CoreLinkRegion));
        memcpy(&first, (const void *) &core3CoreLinkRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void *) &core3CoreLinkRegion,
            sizeof(core3CoreLinkRegion));
        memcpy(&second, (const void *) &core3CoreLinkRegion, sizeof(second));
        if (snapshotStable(&first, &second, sizeof(second), CORE3_CORE_LINK_MAGIC,
            second.beginGeneration, second.endGeneration))
        {
            *snapshot = second;
            result = 1u;
            break;
        }
        saturatingIncrement(&g_core3CoreDataDiagnosticsLive.linkReadRetries);
    }
    if (result == 0u)
    {
        saturatingIncrement(&g_core3CoreDataDiagnosticsLive.linkReadFailures);
    }
    timingEnd(timingValid, startCycles);
    return result;
}

void core3CoreDataWriteVision(const core3CoreVisionSnapshot *snapshot)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    if (snapshot == NULL)
    {
        timingEnd(timingValid, startCycles);
        return;
    }
    memcpy((void *) &core3CoreVisionRegion, snapshot, sizeof(*snapshot));
    __DMB();
    SCB_CleanDCache_by_Addr((volatile void *) &core3CoreVisionRegion,
        sizeof(core3CoreVisionRegion));
    __DSB();
    saturatingIncrement(&g_core3CoreDataDiagnosticsLive.visionPublishCount);
    saturatingAdd(&g_core3CoreDataDiagnosticsLive.visionPublishBytes,
        sizeof(core3CoreVisionRegion));
    timingEnd(timingValid, startCycles);
}

uint8_t core3CoreDataTryReadVision(core3CoreVisionSnapshot *snapshot)
{
    core3CoreVisionSnapshot first;
    core3CoreVisionSnapshot second;
    uint8_t attempt;
    uint8_t result = 0u;
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    if (snapshot == NULL)
    {
        timingEnd(timingValid, startCycles);
        return 0u;
    }
    saturatingIncrement(&g_core3CoreDataDiagnosticsLive.visionReadAttempts);
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void *) &core3CoreVisionRegion,
            sizeof(core3CoreVisionRegion));
        memcpy(&first, (const void *) &core3CoreVisionRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void *) &core3CoreVisionRegion,
            sizeof(core3CoreVisionRegion));
        memcpy(&second, (const void *) &core3CoreVisionRegion, sizeof(second));
        if (snapshotStable(&first, &second, sizeof(second), CORE3_CORE_VISION_MAGIC,
            second.beginGeneration, second.endGeneration))
        {
            *snapshot = second;
            result = 1u;
            break;
        }
        saturatingIncrement(&g_core3CoreDataDiagnosticsLive.visionReadRetries);
    }
    if (result == 0u)
    {
        saturatingIncrement(&g_core3CoreDataDiagnosticsLive.visionReadFailures);
    }
    timingEnd(timingValid, startCycles);
    return result;
}

static uint8_t queuePush(volatile core3CoreQueueRegion *queue,
    const void *event, uint32_t eventSize, uint32_t *fullCount,
    uint32_t *highWater)
{
    uint32_t head;
    uint32_t tail;
    uint32_t producerBootGeneration;
    volatile core3CoreCommittedSlot *slot;
    SCB_InvalidateDCache_by_Addr(
        (volatile void *) &queue->consumerBootGeneration, 32u);
    producerBootGeneration = queue->producerBootGeneration;
    if (producerBootGeneration == 0u) return 0u;
    head = queue->head;
    tail = (queue->consumerBootGeneration == producerBootGeneration) ?
        queue->tail : head;
    if ((uint32_t) (head - tail) >= CORE3_CORE_QUEUE_DEPTH)
    {
        saturatingIncrement(fullCount);
        return 0u;
    }
    slot = &queue->slots[head & CORE3_CORE_QUEUE_MASK];
    memset((void *) slot, 0, sizeof(*slot));
    slot->producerBootGeneration = producerBootGeneration;
    slot->sequence = head + 1u;
    slot->payloadBytes = eventSize;
    memcpy((void *) slot->payload, event, eventSize);
    SCB_CleanDCache_by_Addr((volatile void *) slot, sizeof(*slot));
    __DSB();
    slot->commit = CORE3_CORE_QUEUE_COMMIT ^ producerBootGeneration ^ (head + 1u);
    SCB_CleanDCache_by_Addr((volatile void *) slot, 32u);
    __DSB();
    queue->head = head + 1u;
    SCB_CleanDCache_by_Addr(
        (volatile void *) &queue->producerBootGeneration, 32u);
    __DSB();
    if (*highWater < ((uint32_t) (head - tail) + 1u))
    {
        *highWater = (uint32_t) (head - tail) + 1u;
    }
    return 1u;
}

static void queueReset(volatile core3CoreQueueRegion *queue,
    uint32_t producerBootGeneration)
{
    queue->head = 0u;
    queue->producerBootGeneration = producerBootGeneration;
    SCB_CleanDCache_by_Addr(
        (volatile void *) &queue->producerBootGeneration, 32u);
    __DSB();
}

static void queueSyncConsumer(volatile core3CoreQueueRegion *queue,
    uint32_t producerBootGeneration)
{
    SCB_InvalidateDCache_by_Addr(
        (volatile void *) &queue->producerBootGeneration, 32u);
    if (queue->producerBootGeneration != producerBootGeneration) return;
    queue->tail = queue->head;
    queue->consumerBootGeneration = producerBootGeneration;
    SCB_CleanDCache_by_Addr(
        (volatile void *) &queue->consumerBootGeneration, 32u);
    __DSB();
}

void core3CoreDataResetIngress(uint32_t producerBootGeneration)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    queueReset(&core3CoreIngressQueue, producerBootGeneration);
    timingEnd(timingValid, startCycles);
}

void core3CoreDataResetEgress(uint32_t producerBootGeneration)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    queueReset(&core3CoreEgressQueue, producerBootGeneration);
    timingEnd(timingValid, startCycles);
}

void core3CoreDataSyncIngressConsumer(uint32_t producerBootGeneration)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    queueSyncConsumer(&core3CoreIngressQueue, producerBootGeneration);
    timingEnd(timingValid, startCycles);
}

void core3CoreDataSyncEgressConsumer(uint32_t producerBootGeneration)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    queueSyncConsumer(&core3CoreEgressQueue, producerBootGeneration);
    timingEnd(timingValid, startCycles);
}

static uint8_t queuePop(volatile core3CoreQueueRegion *queue,
    void *event, uint32_t eventSize, uint32_t producerBootGeneration)
{
    uint32_t head;
    uint32_t tail;
    uint32_t expectedCommit;
    volatile core3CoreCommittedSlot *slot;
    SCB_InvalidateDCache_by_Addr(
        (volatile void *) &queue->producerBootGeneration, 32u);
    if ((queue->producerBootGeneration != producerBootGeneration) ||
        (queue->consumerBootGeneration != producerBootGeneration)) return 0u;
    head = queue->head;
    tail = queue->tail;
    if (tail == head) return 0u;
    if ((uint32_t) (head - tail) > CORE3_CORE_QUEUE_DEPTH) return 0u;
    slot = &queue->slots[tail & CORE3_CORE_QUEUE_MASK];
    SCB_InvalidateDCache_by_Addr((volatile void *) slot, sizeof(*slot));
    expectedCommit = CORE3_CORE_QUEUE_COMMIT ^ producerBootGeneration ^
        (tail + 1u);
    if ((slot->producerBootGeneration != producerBootGeneration) ||
        (slot->sequence != (tail + 1u)) ||
        (slot->payloadBytes != eventSize) ||
        (slot->commit != expectedCommit)) return 0u;
    memcpy(event, (const void *) slot->payload, eventSize);
    __DMB();
    queue->tail = tail + 1u;
    SCB_CleanDCache_by_Addr(
        (volatile void *) &queue->consumerBootGeneration, 32u);
    __DSB();
    return 1u;
}

uint8_t core3CoreDataPushIngress(const core3CoreIngressEvent *event)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    uint8_t result = 0u;
    if (event != NULL)
    {
        result = queuePush(&core3CoreIngressQueue, event, sizeof(*event),
            &g_core3CoreDataDiagnosticsLive.ingressQueueFull,
            &g_core3CoreDataDiagnosticsLive.ingressQueueHighWater);
    }
    timingEnd(timingValid, startCycles);
    return result;
}

uint8_t core3CoreDataPopIngress(core3CoreIngressEvent *event,
    uint32_t producerBootGeneration)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    uint8_t result = 0u;
    if (event != NULL)
    {
        result = queuePop(&core3CoreIngressQueue, event, sizeof(*event),
            producerBootGeneration);
    }
    timingEnd(timingValid, startCycles);
    return result;
}

uint8_t core3CoreDataPushEgress(const core3CoreEgressEvent *event)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    uint8_t result = 0u;
    if (event != NULL)
    {
        result = queuePush(&core3CoreEgressQueue, event, sizeof(*event),
            &g_core3CoreDataDiagnosticsLive.egressQueueFull,
            &g_core3CoreDataDiagnosticsLive.egressQueueHighWater);
    }
    timingEnd(timingValid, startCycles);
    return result;
}

uint8_t core3CoreDataPopEgress(core3CoreEgressEvent *event,
    uint32_t producerBootGeneration)
{
    uint32_t startCycles;
    uint8_t timingValid = timingBegin(&startCycles);
    uint8_t result = 0u;
    if (event != NULL)
    {
        result = queuePop(&core3CoreEgressQueue, event, sizeof(*event),
            producerBootGeneration);
    }
    timingEnd(timingValid, startCycles);
    return result;
}

uint8_t core3CoreBorderRejectionMerge(
    const core3CoreBorderRejection *pending,
    observerLinkPlanningTrackSnapshot *snapshot)
{
    uint8_t delivered = 0u;
    uint8_t i;
    if ((pending == NULL) || (snapshot == NULL) ||
        (pending->rejectedCount == 0u) ||
        (snapshot->ownerSession != pending->ownerSession) ||
        (snapshot->revision != pending->revision) ||
        (snapshot->hash != pending->hash) ||
        ((snapshot->trackerFrameSeq != pending->trackerFrameSeq) &&
         (core3CoreSequenceIsNewer(snapshot->trackerFrameSeq,
            pending->trackerFrameSeq) == 0u))) return 0u;
    for (i = 0u; i < pending->rejectedCount; i++)
    {
        uint16_t rejectedId = pending->rejectedTrackIds[i];
        uint8_t j;
        uint8_t replacement = OBSERVER_LINK_MAX_TRACKS;
        for (j = 0u; j < snapshot->retainedCount; j++)
        {
            if (snapshot->tracks[j].trackId == rejectedId)
            {
                memset(&snapshot->tracks[j], 0,
                    sizeof(snapshot->tracks[j]));
                snapshot->tracks[j].trackId = rejectedId;
                snapshot->tracks[j].flags =
                    OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
                break;
            }
            if ((snapshot->tracks[j].flags &
                    OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED) == 0u)
                replacement = j;
        }
        if (j == snapshot->retainedCount)
        {
            if (snapshot->retainedCount < OBSERVER_LINK_MAX_TRACKS)
            {
                j = snapshot->retainedCount++;
            }
            else if (replacement < OBSERVER_LINK_MAX_TRACKS)
            {
                j = replacement;
                snapshot->truncated = 1u;
            }
            else
            {
                break;
            }
            memset(&snapshot->tracks[j], 0, sizeof(snapshot->tracks[j]));
            snapshot->tracks[j].trackId = rejectedId;
            snapshot->tracks[j].flags =
                OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
        }
        delivered++;
    }
    return delivered;
}

uint8_t core3CoreBorderRejectionAppend(core3CoreBorderRejection *pending,
    uint8_t *pendingValid, const core3CoreBorderRejection *event)
{
    uint8_t uniqueAdded = 0u;
    uint8_t i;
    if ((pending == NULL) || (pendingValid == NULL) || (event == NULL) ||
        (event->ownerSession == 0u) || (event->rejectedCount == 0u) ||
        (event->rejectedCount > CORE3_CORE_REJECTION_TRACK_MAX)) return 0u;
    for (i = 0u; i < event->rejectedCount; i++)
    {
        uint8_t j;
        if (event->rejectedTrackIds[i] == 0u) return 0u;
        for (j = 0u; j < i; j++)
            if (event->rejectedTrackIds[j] ==
                event->rejectedTrackIds[i]) return 0u;
    }
    if ((*pendingValid == 0u) ||
        (pending->ownerSession != event->ownerSession) ||
        (pending->revision != event->revision) ||
        (pending->hash != event->hash))
    {
        *pending = *event;
        *pendingValid = 1u;
        return 1u;
    }
    for (i = 0u; i < event->rejectedCount; i++)
    {
        uint8_t j;
        for (j = 0u; j < pending->rejectedCount; j++)
            if (pending->rejectedTrackIds[j] ==
                event->rejectedTrackIds[i]) break;
        if (j == pending->rejectedCount) uniqueAdded++;
    }
    if ((uint16_t) pending->rejectedCount + uniqueAdded >
        CORE3_CORE_REJECTION_TRACK_MAX) return 0u;
    for (i = 0u; i < event->rejectedCount; i++)
    {
        uint8_t j;
        for (j = 0u; j < pending->rejectedCount; j++)
            if (pending->rejectedTrackIds[j] ==
                event->rejectedTrackIds[i]) break;
        if (j == pending->rejectedCount)
            pending->rejectedTrackIds[pending->rejectedCount++] =
                event->rejectedTrackIds[i];
    }
    if (core3CoreSequenceIsNewer(event->trackerFrameSeq,
            pending->trackerFrameSeq) != 0u)
        pending->trackerFrameSeq = event->trackerFrameSeq;
    return 1u;
}

uint8_t core3CorePlanningPreserveRejections(
    observerLinkPlanningTrackSnapshot *destination,
    const observerLinkPlanningTrackSnapshot *pending)
{
    uint8_t i;
    if ((destination == NULL) || (pending == NULL)) return 0u;
    for (i = 0u; i < pending->retainedCount; i++)
    {
        const observerLinkPlanningTrack *rejected = &pending->tracks[i];
        uint8_t j;
        uint8_t replacement = OBSERVER_LINK_MAX_TRACKS;
        if ((rejected->flags &
                OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED) == 0u) continue;
        for (j = 0u; j < destination->retainedCount; j++)
        {
            if (destination->tracks[j].trackId == rejected->trackId)
            {
                destination->tracks[j] = *rejected;
                replacement = j;
                break;
            }
            if ((destination->tracks[j].flags &
                    OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED) == 0u)
                replacement = j;
        }
        if (j < destination->retainedCount) continue;
        if (destination->retainedCount < OBSERVER_LINK_MAX_TRACKS)
            destination->tracks[destination->retainedCount++] = *rejected;
        else if (replacement < OBSERVER_LINK_MAX_TRACKS)
        {
            destination->tracks[replacement] = *rejected;
            destination->truncated = 1u;
        }
        else return 0u;
    }
    return 1u;
}

void core3CoreDataNoteSharedStale(void)
{
    saturatingIncrement(&g_core3CoreDataDiagnosticsLive.sharedStaleCount);
}

void core3CoreDataNoteSessionReset(void)
{
    saturatingIncrement(&g_core3CoreDataDiagnosticsLive.sessionResetCount);
}
