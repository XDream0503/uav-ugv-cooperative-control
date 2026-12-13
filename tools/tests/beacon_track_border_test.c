#include <assert.h>
#include <string.h>

#include "beaconTrack.h"

static BEACON_DETECTOR_STRUCT detection(uint16_t x, uint16_t y)
{
    BEACON_DETECTOR_STRUCT result;
    memset(&result, 0, sizeof(result));
    result.beaconCount = 1u;
    result.beaconData[0].centerX = x;
    result.beaconData[0].centerY = y;
    result.beaconData[0].contourSize = 100u;
    return result;
}

static uint16_t activeCount(const beaconTrackerStruct *tracker)
{
    uint16_t count = 0u;
    uint16_t i;
    for (i = 0u; i < OM_MAX_OBJECTS; i++)
        if (tracker->tracks[i].active != 0u) count++;
    return count;
}

static void configureTracker(beaconTrackerStruct *tracker)
{
    beaconTrackBorderConfigStruct border;
    beaconTrackEdgePredictionConfigStruct edge;
    memset(&border, 0, sizeof(border));
    memset(&edge, 0, sizeof(edge));
    border.enter.left = 10u;
    border.enter.right = 10u;
    border.enter.top = 10u;
    border.enter.bottom = 10u;
    border.exit.left = 5u;
    border.exit.right = 5u;
    border.exit.top = 5u;
    border.exit.bottom = 5u;
    edge.holdMs = 500u;
    edge.bands.left = 8u;
    beaconTrackInit(tracker);
    beaconTrackSetParams(22.0f, 5.0f, 2u, 4u, 2u,
        1.0f, 1.0f, 0.35f, 1.75f, 0.45f, 0.35f);
    beaconTrackSetBorderMargins(&border);
    beaconTrackSetEdgePredictionConfig(&edge);
}

int main(void)
{
    beaconTrackerStruct tracker;
    BEACON_DETECTOR_STRUCT inside = detection(20u, 60u);
    BEACON_DETECTOR_STRUCT outsideEnter = detection(6u, 60u);
    BEACON_DETECTOR_STRUCT outsideExit = detection(3u, 60u);
    BEACON_DETECTOR_STRUCT empty;
    uint16_t oldId;
    memset(&empty, 0, sizeof(empty));

    configureTracker(&tracker);
    beaconTrackUpdate(&tracker, &outsideEnter);
    beaconTrackUpdate(&tracker, &outsideEnter);
    assert(activeCount(&tracker) == 0u);
    assert(tracker.confirmedCount == 0u);

    beaconTrackUpdate(&tracker, &inside);
    assert(tracker.confirmedCount == 0u);
    beaconTrackUpdate(&tracker, &inside);
    assert(tracker.confirmedCount == 1u);
    oldId = tracker.confirmed[0].trackId;
    beaconTrackMarkPublished(&tracker, oldId);

    beaconTrackUpdate(&tracker, &outsideExit);
    assert(tracker.confirmedCount == 1u);
    assert((tracker.confirmed[0].flags &
        BEACON_CONFIRMED_FLAG_BORDER_REJECTED) == 0u);
    beaconTrackUpdate(&tracker, &outsideExit);
    assert(tracker.confirmedCount == 1u);
    assert(tracker.confirmed[0].trackId == oldId);
    assert(tracker.confirmed[0].flags ==
        BEACON_CONFIRMED_FLAG_BORDER_REJECTED);
    assert(tracker.confirmed[0].centerX == 0u);
    assert(activeCount(&tracker) == 0u);
    beaconTrackUpdate(&tracker, &outsideExit);
    assert(tracker.confirmedCount == 0u);

    beaconTrackUpdate(&tracker, &inside);
    assert(tracker.confirmedCount == 0u);
    beaconTrackUpdate(&tracker, &inside);
    assert(tracker.confirmedCount == 1u);
    assert(tracker.confirmed[0].trackId != oldId);

    configureTracker(&tracker);
    beaconTrackUpdate(&tracker, &inside);
    beaconTrackUpdate(&tracker, &inside);
    assert(tracker.confirmedCount == 1u);
    beaconTrackUpdate(&tracker, &outsideExit);
    beaconTrackUpdate(&tracker, &outsideExit);
    assert(tracker.confirmedCount == 0u);
    assert(activeCount(&tracker) == 0u);

    configureTracker(&tracker);
    beaconTrackUpdate(&tracker, &inside);
    beaconTrackUpdate(&tracker, &inside);
    oldId = tracker.confirmed[0].trackId;
    beaconTrackMarkPublished(&tracker, oldId);
    beaconTrackUpdate(&tracker, &empty);
    assert(tracker.confirmedCount == 1u);
    assert(tracker.confirmed[0].trackId == oldId);
    assert((tracker.confirmed[0].flags & BEACON_CONFIRMED_FLAG_COAST) != 0u);
    assert((tracker.confirmed[0].flags &
        BEACON_CONFIRMED_FLAG_BORDER_REJECTED) == 0u);

    configureTracker(&tracker);
    beaconTrackUpdate(&tracker, &inside);
    beaconTrackUpdate(&tracker, &inside);
    oldId = tracker.confirmed[0].trackId;
    beaconTrackMarkPublished(&tracker, oldId);
    {
        BEACON_DETECTOR_STRUCT edgeInsideExit = detection(7u, 60u);
        uint16_t i;
        beaconTrackUpdate(&tracker, &edgeInsideExit);
        assert(tracker.confirmedCount == 1u);
        for (i = 0u; i < OM_MAX_OBJECTS; i++)
        {
            if ((tracker.tracks[i].active != 0u) &&
                (tracker.tracks[i].trackId == oldId))
            {
                tracker.tracks[i].velX = 0.0f;
                tracker.tracks[i].velY = 0.0f;
                break;
            }
        }
        assert(i < OM_MAX_OBJECTS);
    }
    beaconTrackUpdate(&tracker, &empty);
    assert(tracker.confirmedCount == 1u);
    assert((tracker.confirmed[0].flags &
        BEACON_CONFIRMED_FLAG_EDGE_GRACE) != 0u);
    assert((tracker.confirmed[0].flags &
        BEACON_CONFIRMED_FLAG_BORDER_REJECTED) == 0u);
    return 0;
}
