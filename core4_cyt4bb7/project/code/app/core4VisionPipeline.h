#ifndef CORE4_VISION_PIPELINE_H
#define CORE4_VISION_PIPELINE_H

#include <stdint.h>

#include "core4CameraService.h"
#include "observerLinkProtocol.h"
#include "core4VisionParams.h"
#include "beaconTrack.h"

#define CORE4_VISION_MAX_PUBLISHED_TRACKS (32u)

typedef struct
{
    uint16_t centerX;
    uint16_t centerY;
    uint16_t size;
    uint16_t trackId;
    uint16_t predX;
    uint16_t predY;
    uint16_t predSize;
    uint16_t misses;
    uint8_t fresh;
    uint8_t flags;
    float velX;
    float velY;
    float areaVel;
} core4VisionTrack;

typedef struct
{
    uint8_t valid;
    uint8_t sourceId;
    uint8_t detectMode;
    uint8_t maxBeacons;
    uint8_t truncated;
    beaconTrackEdgeBandsStruct edgeBands;
    beaconTrackBorderConfigStruct border;
    uint16_t confirmedTotal;
    uint16_t freshTotal;
    uint16_t freshLeft;
    uint16_t freshRight;
    uint16_t retainedCount;
    uint32_t sourceBootSession;
    uint32_t ownerSession;
    uint32_t configRevision;
    uint32_t configHash;
    uint32_t appFrameSeq;
    uint32_t trackerFrameSeq;
    uint32_t tickMs;
    core4VisionTrack tracks[CORE4_VISION_MAX_PUBLISHED_TRACKS];
} core4VisionObservation;

typedef struct
{
    uint8_t ready;
    uint8_t applied;
    uint8_t detectMode;
    uint8_t padding;
} core4VisionPipelineStatus;

uint8_t core4VisionPipelineInit(void);
uint8_t core4VisionPipelineApplyAtFrameBoundary(
    const core4VisionParamsStruct *localParams,
    uint32_t localRevision,
    const observerLinkSharedConfig *sharedConfig,
    uint32_t sourceBootSession,
    uint32_t ownerSession);
uint8_t core4VisionPipelineProcess(const core4CameraSnapshot *frame);
void core4VisionPipelineSetSelectedTrackId(uint16_t trackId);
void core4VisionPipelineInvalidate(void);
void core4VisionPipelineGetObservation(core4VisionObservation *observation);
void core4VisionPipelineGetStatus(core4VisionPipelineStatus *status);
const uint8_t *core4VisionPipelineGetPreview(void);

#endif /* CORE4_VISION_PIPELINE_H */
