#ifndef CORE3_VISION_PIPELINE_H
#define CORE3_VISION_PIPELINE_H

#include <stdint.h>

#include "core3CameraService.h"
#include "observerLinkProtocol.h"
#include "core3VisionParams.h"
#include "beaconTrack.h"

#define CORE3_VISION_MAX_PUBLISHED_TRACKS (32u)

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
} core3VisionTrack;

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
    core3VisionTrack tracks[CORE3_VISION_MAX_PUBLISHED_TRACKS];
} core3VisionObservation;

typedef struct
{
    uint8_t ready;
    uint8_t applied;
    uint8_t detectMode;
    uint8_t padding;
} core3VisionPipelineStatus;

uint8_t core3VisionPipelineInit(void);
uint8_t core3VisionPipelineApplyAtFrameBoundary(
    const core3VisionParamsStruct *localParams,
    uint32_t localRevision,
    const observerLinkSharedConfig *sharedConfig,
    uint32_t sourceBootSession,
    uint32_t ownerSession);
uint8_t core3VisionPipelineProcess(const core3CameraSnapshot *frame);
void core3VisionPipelineSetSelectedTrackId(uint16_t trackId);
void core3VisionPipelineInvalidate(void);
void core3VisionPipelineGetObservation(core3VisionObservation *observation);
void core3VisionPipelineGetStatus(core3VisionPipelineStatus *status);
const uint8_t *core3VisionPipelineGetPreview(void);

#endif /* CORE3_VISION_PIPELINE_H */
