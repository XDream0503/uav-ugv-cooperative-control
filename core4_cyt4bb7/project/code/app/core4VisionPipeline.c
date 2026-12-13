#include "core4VisionPipeline.h"

#include <string.h>

#include "beaconTrack.h"
#include "core4VisionWorkspace.h"
#include "om_beaconcc.h"
#include "openMorph.h"

#define CORE4_VISION_WIDTH  (188u)
#define CORE4_VISION_HEIGHT (120u)
#define CORE4_VISION_PIXELS (CORE4_VISION_WIDTH * CORE4_VISION_HEIGHT)
#define CORE4_VISION_CANNY_SIGMA (0.75f)

static uint8_t g_preview[CORE4_VISION_PIXELS];
static BEACON_DETECTOR_STRUCT g_detector;
static beaconTrackerStruct g_tracker;
static observerLinkSharedConfig g_activeShared;
static core4VisionObservation g_observation;
static core4VisionPipelineStatus g_status;
static uint32_t g_ownerSession;
static uint32_t g_sourceBootSession;
static uint32_t g_localRevision;
static uint16_t g_selectedTrackId;

_Static_assert(CORE4_VISION_PIXELS == OM_BUFFER_SIZE,
    "Core4 pipeline and OpenMorph image sizes differ");
_Static_assert(CORE4_VISION_MAX_PUBLISHED_TRACKS <= OM_MAX_OBJECTS,
    "Published track capacity exceeds tracker capacity");

static void clearTracking(void)
{
    memset(&g_detector, 0, sizeof(g_detector));
    beaconTrackInit(&g_tracker);
    memset(&g_observation, 0, sizeof(g_observation));
    memset(g_preview, 0, sizeof(g_preview));
}

static void applyDetectorConfig(const core4VisionParamsStruct *localParams,
    const observerLinkSharedConfig *sharedConfig)
{
    BEACONCC_CONFIG_STRUCT binaryConfig;
    beaconTrackBorderConfigStruct border;
    beaconTrackEdgePredictionConfigStruct edge;

    memset(&binaryConfig, 0, sizeof(binaryConfig));
    binaryConfig.thresholdLow = (uint8_t) localParams->binaryLow;
    binaryConfig.thresholdHigh = (uint8_t) localParams->binaryHigh;
    binaryConfig.areaMin = sharedConfig->beaconSizeMin;
    binaryConfig.areaMax = sharedConfig->beaconSizeMax;
    binaryConfig.brightnessMin = sharedConfig->beaconBrightnessMin;
    binaryConfig.eccMax = sharedConfig->beaconEccMax;
    binaryConfig.fillMin = sharedConfig->beaconFillMin;
    binaryConfig.huMax = sharedConfig->beaconHuMax;
    binaryConfig.huAreaMin = sharedConfig->beaconHuAreaMin;
    beaconCcSetConfig(&binaryConfig);
    beaconCcSetTemplate(sharedConfig->beaconHuTemplate,
        sharedConfig->beaconHuMax);
    cannySetThreshold(localParams->legacyCannyLow,
        localParams->legacyCannyHigh);
    beaconDetectInit(sharedConfig->beaconSizeMin,
        sharedConfig->beaconSizeMax,
        sharedConfig->beaconEccMax,
        sharedConfig->beaconBrightnessMin,
        sharedConfig->beaconMaxEndpoints);
    beaconTrackSetParams(sharedConfig->trackMaxAssocDist,
        sharedConfig->trackSizeRatioMax,
        sharedConfig->trackConfirmHits,
        sharedConfig->trackDropMisses,
        sharedConfig->trackCoastMisses,
        sharedConfig->trackPositionAlpha,
        sharedConfig->trackSizeAlpha,
        sharedConfig->trackAreaVelAlpha,
        sharedConfig->trackAssocScoreMax,
        sharedConfig->trackAssocAreaWeight,
        sharedConfig->trackAssocAreaVelWeight);
    border.enter.left = sharedConfig->observerBorderEnterLeft;
    border.enter.right = sharedConfig->observerBorderEnterRight;
    border.enter.top = sharedConfig->observerBorderEnterTop;
    border.enter.bottom = sharedConfig->observerBorderEnterBottom;
    border.exit.left = sharedConfig->observerBorderExitLeft;
    border.exit.right = sharedConfig->observerBorderExitRight;
    border.exit.top = sharedConfig->observerBorderExitTop;
    border.exit.bottom = sharedConfig->observerBorderExitBottom;
    beaconTrackSetBorderMargins(&border);
    edge.holdMs = sharedConfig->edgePredictionHoldMs;
    edge.bands.left = sharedConfig->observerEdgeBandLeft;
    edge.bands.right = sharedConfig->observerEdgeBandRight;
    edge.bands.top = sharedConfig->observerEdgeBandTop;
    edge.bands.bottom = sharedConfig->observerEdgeBandBottom;
    beaconTrackSetEdgePredictionConfig(&edge);
}

static uint8_t trackComesFirst(const beaconConfirmedStruct *left,
    const beaconConfirmedStruct *right)
{
    uint8_t leftRejected = (uint8_t) ((left->flags &
        BEACON_CONFIRMED_FLAG_BORDER_REJECTED) != 0u);
    uint8_t rightRejected = (uint8_t) ((right->flags &
        BEACON_CONFIRMED_FLAG_BORDER_REJECTED) != 0u);
    uint16_t leftSize;
    uint16_t rightSize;

    if (leftRejected != rightRejected) return leftRejected;
    if ((leftRejected != 0u) &&
        ((left->trackId == g_selectedTrackId) !=
         (right->trackId == g_selectedTrackId)))
        return (uint8_t) (left->trackId == g_selectedTrackId);
    if (left->fresh != right->fresh)
    {
        return left->fresh;
    }
    if (left->misses != right->misses)
    {
        return (uint8_t) (left->misses < right->misses);
    }
    leftSize = (left->fresh != 0u) ? left->size : left->predSize;
    rightSize = (right->fresh != 0u) ? right->size : right->predSize;
    if (leftSize != rightSize)
    {
        return (uint8_t) (leftSize > rightSize);
    }
    return (uint8_t) (left->trackId < right->trackId);
}

static void copyTrack(core4VisionTrack *destination,
    const beaconConfirmedStruct *source)
{
    destination->centerX = source->centerX;
    destination->centerY = source->centerY;
    destination->size = source->size;
    destination->trackId = source->trackId;
    destination->predX = source->predX;
    destination->predY = source->predY;
    destination->predSize = source->predSize;
    destination->misses = source->misses;
    destination->fresh = source->fresh;
    destination->flags = source->flags;
    destination->velX = source->velX;
    destination->velY = source->velY;
    destination->areaVel = source->areaVel;
}

static void publishObservation(const core4CameraSnapshot *frame)
{
    uint16_t order[OM_MAX_OBJECTS];
    uint16_t count = g_tracker.confirmedCount;
    uint16_t retained = 0u;
    uint16_t ordinaryRetained = 0u;
    uint16_t i;

    memset(&g_observation, 0, sizeof(g_observation));
    g_observation.detectMode = g_activeShared.detectMode;
    g_observation.sourceId = OBSERVER_LINK_SOURCE_CORE4;
    g_observation.maxBeacons = g_activeShared.maxBeacons;
    g_observation.edgeBands.left = g_activeShared.observerEdgeBandLeft;
    g_observation.edgeBands.right = g_activeShared.observerEdgeBandRight;
    g_observation.edgeBands.top = g_activeShared.observerEdgeBandTop;
    g_observation.edgeBands.bottom = g_activeShared.observerEdgeBandBottom;
    g_observation.border.enter.left = g_activeShared.observerBorderEnterLeft;
    g_observation.border.enter.right = g_activeShared.observerBorderEnterRight;
    g_observation.border.enter.top = g_activeShared.observerBorderEnterTop;
    g_observation.border.enter.bottom = g_activeShared.observerBorderEnterBottom;
    g_observation.border.exit.left = g_activeShared.observerBorderExitLeft;
    g_observation.border.exit.right = g_activeShared.observerBorderExitRight;
    g_observation.border.exit.top = g_activeShared.observerBorderExitTop;
    g_observation.border.exit.bottom = g_activeShared.observerBorderExitBottom;
    g_observation.sourceBootSession = g_sourceBootSession;
    g_observation.ownerSession = g_ownerSession;
    g_observation.configRevision = g_activeShared.revision;
    g_observation.configHash = g_activeShared.hash;
    g_observation.appFrameSeq = frame->appFrameSeq;
    g_observation.trackerFrameSeq = g_tracker.frameSeq;
    g_observation.tickMs = frame->tickMs;
    for (i = 0u; i < count; i++)
    {
        uint16_t position = i;

        order[i] = i;
        if ((g_tracker.confirmed[i].flags &
                BEACON_CONFIRMED_FLAG_BORDER_REJECTED) == 0u)
        {
            g_observation.confirmedTotal++;
            if (g_tracker.confirmed[i].fresh != 0u)
            {
                g_observation.freshTotal++;
                if (g_tracker.confirmed[i].centerX < (CORE4_VISION_WIDTH / 2u))
                    g_observation.freshLeft++;
                else
                    g_observation.freshRight++;
            }
        }
        while ((position > 0u) &&
               (trackComesFirst(&g_tracker.confirmed[order[position]],
                    &g_tracker.confirmed[order[position - 1u]]) != 0u))
        {
            uint16_t swap = order[position - 1u];
            order[position - 1u] = order[position];
            order[position] = swap;
            position--;
        }
    }
    for (i = 0u; i < count; i++)
    {
        const beaconConfirmedStruct *source = &g_tracker.confirmed[order[i]];
        uint8_t rejected = (uint8_t) ((source->flags &
            BEACON_CONFIRMED_FLAG_BORDER_REJECTED) != 0u);
        if ((retained >= CORE4_VISION_MAX_PUBLISHED_TRACKS) ||
            ((rejected == 0u) &&
             (ordinaryRetained >= g_activeShared.maxBeacons)))
        {
            g_observation.truncated = 1u;
            continue;
        }
        copyTrack(&g_observation.tracks[retained], source);
        retained++;
        if (rejected == 0u)
        {
            ordinaryRetained++;
            beaconTrackMarkPublished(&g_tracker, source->trackId);
        }
    }
    g_observation.retainedCount = retained;
    g_observation.valid = 1u;
}

uint8_t core4VisionPipelineInit(void)
{
    u8Image source;
    BEACONCC_CONFIG_STRUCT binaryConfig;

    memset(&g_status, 0, sizeof(g_status));
    memset(&g_activeShared, 0, sizeof(g_activeShared));
    memset(g_preview, 0, sizeof(g_preview));
    g_ownerSession = 0u;
    g_sourceBootSession = 0u;
    g_localRevision = 0u;
    source.ptr = g_preview;
    source.xLen = CORE4_VISION_WIDTH;
    source.yLen = CORE4_VISION_HEIGHT;
    source.size = CORE4_VISION_PIXELS;
    memset(&binaryConfig, 0, sizeof(binaryConfig));
    beaconCcInit(&binaryConfig);
    cannyInit(&source,
        CORE4_VISION_CANNY_SIGMA,
        0u,
        0u,
        CORE4_VISION_WIDTH - 1u,
        CORE4_VISION_HEIGHT - 1u,
        CORE4_VISION_LEGACY_CANNY_LOW_DEFAULT,
        CORE4_VISION_LEGACY_CANNY_HIGH_DEFAULT);
    clearTracking();
    g_status.ready = 1u;
    return 1u;
}

void core4VisionPipelineSetSelectedTrackId(uint16_t trackId)
{
    g_selectedTrackId = trackId;
}

uint8_t core4VisionPipelineApplyAtFrameBoundary(
    const core4VisionParamsStruct *localParams,
    uint32_t localRevision,
    const observerLinkSharedConfig *sharedConfig,
    uint32_t sourceBootSession,
    uint32_t ownerSession)
{
    uint8_t sharedChanged;
    uint8_t modeChanged;
    uint8_t ownerChanged;

    if ((g_status.ready == 0u) || (localParams == NULL) ||
        (sharedConfig == NULL) || (sourceBootSession == 0u) ||
        (ownerSession == 0u) ||
        (observerLinkSharedConfigIsValid(sharedConfig) == 0u))
    {
        return 0u;
    }
    sharedChanged = (uint8_t) ((g_status.applied == 0u) ||
                               (g_activeShared.revision != sharedConfig->revision) ||
                               (g_activeShared.hash != sharedConfig->hash));
    modeChanged = (uint8_t) ((g_status.applied != 0u) &&
                             (g_activeShared.detectMode != sharedConfig->detectMode));
    ownerChanged = (uint8_t) ((g_status.applied != 0u) &&
                              (g_ownerSession != ownerSession));
    if ((sharedChanged != 0u) || (g_localRevision != localRevision) ||
        (ownerChanged != 0u))
    {
        applyDetectorConfig(localParams, sharedConfig);
    }
    if ((modeChanged != 0u) || (ownerChanged != 0u))
    {
        clearTracking();
        if (modeChanged != 0u)
        {
        }
    }
    else if (sharedChanged != 0u)
    {
        g_observation.valid = 0u;
    }
    g_activeShared = *sharedConfig;
    g_sourceBootSession = sourceBootSession;
    g_ownerSession = ownerSession;
    g_localRevision = localRevision;
    g_status.applied = 1u;
    g_status.detectMode = sharedConfig->detectMode;
    return 1u;
}

uint8_t core4VisionPipelineProcess(const core4CameraSnapshot *frame)
{
    u8Image source;
    u8Image preview;
    u8Image gaussian;

    if ((g_status.applied == 0u) || (frame == NULL) ||
        (frame->data == NULL) || (frame->width != CORE4_VISION_WIDTH) ||
        (frame->height != CORE4_VISION_HEIGHT))
    {
        return 0u;
    }
    source.ptr = (uint8_t *) frame->data;
    source.xLen = frame->width;
    source.yLen = frame->height;
    source.size = CORE4_VISION_PIXELS;
    preview.ptr = g_preview;
    preview.xLen = frame->width;
    preview.yLen = frame->height;
    preview.size = CORE4_VISION_PIXELS;
    if (g_activeShared.detectMode == 1u)
    {
        gaussian.ptr = g_core4VisionWorkspace.scratch.canny.gaussian;
        gaussian.xLen = frame->width;
        gaussian.yLen = frame->height;
        gaussian.size = CORE4_VISION_PIXELS;
        cannyEdgeDetection(&source, &gaussian, &preview);
        (void) beaconDetect(&preview, &source, &g_detector);
    }
    else
    {
        (void) beaconCcDetect(&source, &preview, &g_detector);
    }
    beaconTrackUpdate(&g_tracker, &g_detector);
    publishObservation(frame);
    return 1u;
}

void core4VisionPipelineInvalidate(void)
{
    if (g_status.applied != 0u)
    {
        clearTracking();
    }
    g_status.applied = 0u;
    g_status.detectMode = 0u;
    memset(&g_activeShared, 0, sizeof(g_activeShared));
    g_sourceBootSession = 0u;
    g_ownerSession = 0u;
}

void core4VisionPipelineGetObservation(core4VisionObservation *observation)
{
    if (observation != NULL)
    {
        *observation = g_observation;
    }
}

void core4VisionPipelineGetStatus(core4VisionPipelineStatus *status)
{
    if (status != NULL)
    {
        *status = g_status;
    }
}

const uint8_t *core4VisionPipelineGetPreview(void)
{
    return g_preview;
}
