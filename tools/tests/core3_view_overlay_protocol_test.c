#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "observerLinkProtocol.h"

static observerLinkViewOverlay baseOverlay(void)
{
    observerLinkViewOverlay overlay;
    memset(&overlay, 0, sizeof(overlay));
    overlay.overlaySeq = 1u;
    overlay.sourceFrameSeq = 0u;
    overlay.ownerSession = 3u;
    overlay.configRevision = 4u;
    overlay.configHash = 5u;
    overlay.flags = OBSERVER_LINK_OVERLAY_FLAG_VALID | OBSERVER_LINK_OVERLAY_FLAG_POSE;
    overlay.poseX = 187u;
    overlay.poseY = 119u;
    overlay.poseFlags = OBSERVER_LINK_OVERLAY_POSE_FRESH;
    return overlay;
}

static void testPositionOnlyRoundTrip(void)
{
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;
    observerLinkViewOverlay input = baseOverlay();
    observerLinkViewOverlay output;
    assert(observerLinkEncodeViewOverlay(&input, payload, &length) == 1u);
    assert(length == OBSERVER_LINK_VIEW_OVERLAY_BYTES);
    assert(observerLinkDecodeViewOverlay(payload, length, &output) == 1u);
    assert(output.poseX == 187u && output.poseY == 119u);
    assert(output.poseHeadingQ8 == 0);
    assert(output.poseFlags == OBSERVER_LINK_OVERLAY_POSE_FRESH);
}

static void testHeadingRoundTrip(void)
{
    static const int16_t headings[] = {0, 402, -402, 804, -804};
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;
    size_t index;

    for (index = 0u; index < sizeof(headings) / sizeof(headings[0]); ++index)
    {
        observerLinkViewOverlay input = baseOverlay();
        observerLinkViewOverlay output;
        input.poseHeadingQ8 = headings[index];
        input.poseFlags = OBSERVER_LINK_OVERLAY_POSE_HOLD |
            OBSERVER_LINK_OVERLAY_POSE_HEADING_VALID;
        assert(observerLinkEncodeViewOverlay(&input, payload, &length) == 1u);
        assert(observerLinkDecodeViewOverlay(payload, length, &output) == 1u);
        assert(output.poseHeadingQ8 == headings[index]);
        assert((output.poseFlags & OBSERVER_LINK_OVERLAY_POSE_HEADING_VALID) != 0u);
    }
}

static void testDeadzoneOrdering(void)
{
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;
    observerLinkViewOverlay overlay = baseOverlay();

    overlay.flags |= OBSERVER_LINK_OVERLAY_FLAG_CENTER |
        OBSERVER_LINK_OVERLAY_FLAG_DEADZONE;
    overlay.activeCenterX = 94u;
    overlay.activeCenterY = 60u;
    overlay.deadzoneEnterRadius = 8u;
    overlay.deadzoneExitRadius = 4u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 1u);
    overlay.deadzoneExitRadius = 8u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 1u);
    overlay.deadzoneEnterRadius = 4u;
    overlay.deadzoneExitRadius = 8u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
}

static void testPoseFrameBounds(void)
{
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;
    observerLinkViewOverlay overlay = baseOverlay();

    overlay.poseX = 187u;
    overlay.poseY = 119u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 1u);
    overlay.poseX = 188u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay.poseX = 187u;
    overlay.poseY = 120u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay.poseY = 119u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 1u);
}

static void testInvalidCombinations(void)
{
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
    uint16_t length = 0u;
    observerLinkViewOverlay overlay = baseOverlay();

    overlay.poseHeadingQ8 = 1;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay = baseOverlay();
    overlay.poseFlags = OBSERVER_LINK_OVERLAY_POSE_FRESH | OBSERVER_LINK_OVERLAY_POSE_HOLD;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay = baseOverlay();
    overlay.poseFlags |= OBSERVER_LINK_OVERLAY_POSE_HEADING_VALID;
    overlay.poseHeadingQ8 = 806;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay = baseOverlay();
    overlay.poseX = 188u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay = baseOverlay();
    overlay.poseY = 120u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay = baseOverlay();
    overlay.flags |= OBSERVER_LINK_OVERLAY_FLAG_SELECTED;
    overlay.selectedTrackId = 1u;
    overlay.selectedX = 10u;
    overlay.selectedY = 10u;
    overlay.selectedSize = 20u;
    overlay.selectedFlags = OBSERVER_LINK_OVERLAY_SELECTED_FRESH;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 0u);
    overlay.sourceFrameSeq = 2u;
    assert(observerLinkEncodeViewOverlay(&overlay, payload, &length) == 1u);
}

int main(void)
{
    assert(OBSERVER_LINK_PROTOCOL_MAJOR == 3u);
    assert(OBSERVER_LINK_PROTOCOL_MINOR == 2u);
    testPositionOnlyRoundTrip();
    testHeadingRoundTrip();
    testDeadzoneOrdering();
    testPoseFrameBounds();
    testInvalidCombinations();
    puts("core3 view overlay protocol tests passed");
    return 0;
}
