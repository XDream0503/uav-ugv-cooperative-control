#include <assert.h>
#include <stdio.h>
#include <string.h>

#if defined(TEST_CORE4_SHARED)
#include "core4CoreDataTransfer.h"
#define RESET_EGRESS core4CoreDataResetEgress
#define SYNC_EGRESS core4CoreDataSyncEgressConsumer
#define PUSH_EGRESS core4CoreDataPushEgress
#define POP_EGRESS core4CoreDataPopEgress
#define MERGE_REJECTION core4CoreBorderRejectionMerge
#define APPEND_REJECTION core4CoreBorderRejectionAppend
#define PRESERVE_REJECTIONS core4CorePlanningPreserveRejections
typedef core4CoreEgressEvent sharedEgressEvent;
typedef core4CoreBorderRejection sharedBorderRejection;
#define BORDER_REJECTION_KIND CORE4_CORE_EGRESS_BORDER_REJECTION
#else
#include "core3CoreDataTransfer.h"
#define RESET_EGRESS core3CoreDataResetEgress
#define SYNC_EGRESS core3CoreDataSyncEgressConsumer
#define PUSH_EGRESS core3CoreDataPushEgress
#define POP_EGRESS core3CoreDataPopEgress
#define MERGE_REJECTION core3CoreBorderRejectionMerge
#define APPEND_REJECTION core3CoreBorderRejectionAppend
#define PRESERVE_REJECTIONS core3CorePlanningPreserveRejections
typedef core3CoreEgressEvent sharedEgressEvent;
typedef core3CoreBorderRejection sharedBorderRejection;
#define BORDER_REJECTION_KIND CORE3_CORE_EGRESS_BORDER_REJECTION
#endif

static unsigned cleanCount;
static unsigned invalidateCount;
static unsigned barrierCount;

void coreDataTestClean(volatile void *address, int32_t size)
{
    assert(address != 0 && size > 0);
    cleanCount++;
}

void coreDataTestInvalidate(volatile void *address, int32_t size)
{
    assert(address != 0 && size > 0);
    invalidateCount++;
}

void coreDataTestDsb(void)
{
    barrierCount++;
}

static sharedEgressEvent eventWithSeq(uint32_t seq)
{
    sharedEgressEvent event;
    memset(&event, 0, sizeof(event));
    event.kind = 1u;
    event.payload.ack.eventSeq = seq;
    return event;
}

int main(void)
{
    const uint32_t generation = 0x1234u;
    sharedEgressEvent event;
    sharedEgressEvent output;
    uint32_t i;

    RESET_EGRESS(generation);
    SYNC_EGRESS(generation);
    for (i = 1u; i <= 3u; i++)
    {
        event = eventWithSeq(i);
        assert(PUSH_EGRESS(&event) == 1u);
    }

    /* owner/binding边沿由consumer同步到当前head；producer不得把同代head退回0。 */
    SYNC_EGRESS(generation);
    event = eventWithSeq(4u);
    assert(PUSH_EGRESS(&event) == 1u);
    memset(&output, 0, sizeof(output));
    assert(POP_EGRESS(&output, generation) == 1u);
    assert(output.payload.ack.eventSeq == 4u);
    assert(POP_EGRESS(&output, generation) == 0u);

    /* producer独立代次复位后，consumer同步前的事件属于旧边界并被丢弃。 */
    RESET_EGRESS(generation + 1u);
    event = eventWithSeq(5u);
    assert(PUSH_EGRESS(&event) == 1u);
    assert(POP_EGRESS(&output, generation + 1u) == 0u);
    SYNC_EGRESS(generation + 1u);
    event = eventWithSeq(6u);
    assert(PUSH_EGRESS(&event) == 1u);
    assert(POP_EGRESS(&output, generation + 1u) == 1u);
    assert(output.payload.ack.eventSeq == 6u);

    /* 边界拒绝事件必须完整经过固定112B slot，不能退化回latest快照。 */
    memset(&event, 0, sizeof(event));
    event.kind = BORDER_REJECTION_KIND;
    event.payload.borderRejection.ownerSession = 7u;
    event.payload.borderRejection.trackerFrameSeq = 123u;
    event.payload.borderRejection.rejectedCount = 2u;
    event.payload.borderRejection.rejectedTrackIds[0] = 88u;
    event.payload.borderRejection.rejectedTrackIds[1] = 99u;
    assert(sizeof(event) <= 112u);
    assert(PUSH_EGRESS(&event) == 1u);
    memset(&output, 0, sizeof(output));
    assert(POP_EGRESS(&output, generation + 1u) == 1u);
    assert(output.kind == BORDER_REJECTION_KIND);
    assert(output.payload.borderRejection.rejectedCount == 2u);
    assert(output.payload.borderRejection.rejectedTrackIds[0] == 88u);
    assert(output.payload.borderRejection.rejectedTrackIds[1] == 99u);

    /* 43+2个不同ID必须原子拒绝，不能写出112B event边界。 */
    {
        sharedBorderRejection pending;
        sharedBorderRejection incoming;
        uint8_t valid = 1u;
        unsigned i;
        memset(&pending, 0, sizeof(pending));
        memset(&incoming, 0, sizeof(incoming));
        pending.ownerSession = incoming.ownerSession = 7u;
        pending.rejectedCount = 43u;
        for (i = 0u; i < 43u; i++)
            pending.rejectedTrackIds[i] = (uint16_t) (1u + i);
        incoming.rejectedCount = 2u;
        incoming.rejectedTrackIds[0] = 100u;
        incoming.rejectedTrackIds[1] = 101u;
        assert(APPEND_REJECTION(&pending, &valid, &incoming) == 0u);
        assert(pending.rejectedCount == 43u);
        assert(pending.rejectedTrackIds[43] == 0u);
        pending.rejectedCount = 42u;
        assert(APPEND_REJECTION(&pending, &valid, &incoming) == 1u);
        assert(pending.rejectedCount == 44u);
        assert(pending.rejectedTrackIds[42] == 100u);
        assert(pending.rejectedTrackIds[43] == 101u);
    }

    /* latest已跳过拒绝帧123时，拒绝必须合入前进的124且保留完整fresh候选。 */
    {
        observerLinkPlanningTrackSnapshot snapshot;
        memset(&snapshot, 0, sizeof(snapshot));
        snapshot.ownerSession = 6u;
        snapshot.trackerFrameSeq = 124u;
        assert(MERGE_REJECTION(&output.payload.borderRejection,
            &snapshot) == 0u);
        assert(output.payload.borderRejection.rejectedCount == 2u);

        memset(&snapshot, 0, sizeof(snapshot));
        snapshot.ownerSession = 7u;
        snapshot.trackerFrameSeq = 124u;
        snapshot.retainedCount = 1u;
        snapshot.tracks[0].trackId = 77u;
        snapshot.tracks[0].flags = OBSERVER_LINK_TRACK_FLAG_FRESH;
        assert(MERGE_REJECTION(&output.payload.borderRejection,
            &snapshot) == 2u);
        assert(snapshot.trackerFrameSeq == 124u);
        assert(snapshot.retainedCount == 3u);
        assert(snapshot.tracks[0].trackId == 77u);
        assert(snapshot.tracks[0].flags == OBSERVER_LINK_TRACK_FLAG_FRESH);
        assert(snapshot.tracks[1].trackId == 88u);
        assert(snapshot.tracks[1].flags ==
            OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED);
        assert(snapshot.tracks[2].trackId == 99u);
        assert(snapshot.tracks[2].flags ==
            OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED);

        snapshot.trackerFrameSeq = 122u;
        snapshot.retainedCount = 1u;
        assert(MERGE_REJECTION(&output.payload.borderRejection,
            &snapshot) == 0u);
        assert(snapshot.retainedCount == 1u);
    }

    /* 32条wire满载时拒绝替换普通记录并显式标记截断。 */
    {
        observerLinkPlanningTrackSnapshot snapshot;
        unsigned i;
        memset(&snapshot, 0, sizeof(snapshot));
        snapshot.ownerSession = 7u;
        snapshot.trackerFrameSeq = 124u;
        snapshot.retainedCount = OBSERVER_LINK_MAX_TRACKS;
        for (i = 0u; i < OBSERVER_LINK_MAX_TRACKS; i++)
        {
            snapshot.tracks[i].trackId = (uint16_t) (100u + i);
            snapshot.tracks[i].flags = OBSERVER_LINK_TRACK_FLAG_FRESH;
        }
        assert(MERGE_REJECTION(&output.payload.borderRejection,
            &snapshot) == 2u);
        assert(snapshot.retainedCount == OBSERVER_LINK_MAX_TRACKS);
        assert(snapshot.truncated == 1u);
    }

    /* active占用且latest两批各32个不同拒绝时，不得覆盖旧latest。 */
    {
        observerLinkPlanningTrackSnapshot older;
        observerLinkPlanningTrackSnapshot newer;
        unsigned i;
        memset(&older, 0, sizeof(older));
        memset(&newer, 0, sizeof(newer));
        older.retainedCount = OBSERVER_LINK_MAX_TRACKS;
        newer.retainedCount = OBSERVER_LINK_MAX_TRACKS;
        for (i = 0u; i < OBSERVER_LINK_MAX_TRACKS; i++)
        {
            older.tracks[i].trackId = (uint16_t) (1u + i);
            older.tracks[i].flags =
                OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
            newer.tracks[i].trackId = (uint16_t) (101u + i);
            newer.tracks[i].flags =
                OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED;
        }
        assert(PRESERVE_REJECTIONS(&newer, &older) == 0u);
        assert(newer.tracks[0].trackId == 101u);
        assert(newer.tracks[OBSERVER_LINK_MAX_TRACKS - 1u].trackId ==
            (uint16_t) (100u + OBSERVER_LINK_MAX_TRACKS));
    }

    assert(cleanCount != 0u);
    assert(invalidateCount != 0u);
    assert(barrierCount != 0u);
#if defined(TEST_CORE4_SHARED)
    puts("observer_shared_queue_rebind_test (core4): PASS");
#else
    puts("observer_shared_queue_rebind_test (core3): PASS");
#endif
    return 0;
}
