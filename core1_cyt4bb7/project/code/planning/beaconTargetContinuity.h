#ifndef BEACON_TARGET_CONTINUITY_H
#define BEACON_TARGET_CONTINUITY_H

#include <stdint.h>
#include "beaconTrack.h"

#define BEACON_CONTINUITY_MAX_SOURCES (3u)

typedef enum
{
    BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED = 0u,
    BEACON_SOURCE_GEOMETRY_DOWNWARD_HEADING = 1u,
    BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING = 2u
} beaconSourceGeometryMode;

typedef struct
{
    float centerX;
    float centerY;
    float scale;
    float mountYawRad;
    float bodyHeadingRad;
    uint8_t mirrorX;
    int8_t errorFwdSign;
    int8_t errorRightSign;
    uint8_t geometryMode;
} beaconSourceProfile;

typedef struct
{
    uint8_t sourceId;
    uint8_t fresh;
    uint16_t trackId;
    uint32_t session;
    uint32_t observationSeq;
    const beaconConfirmedStruct *tracks;
    uint16_t count;
    beaconSourceProfile profile;
} beaconSourceObservationView;

typedef struct
{
    uint8_t valid;
    uint8_t fresh;
    uint8_t holding;
    uint8_t sourceId;
    uint16_t trackId;
    uint16_t size;
    uint16_t centerX;
    uint16_t centerY;
    uint16_t predictedX;
    uint16_t predictedY;
    uint32_t session;
    uint32_t observationSeq;
    float errFwd;
    float errRight;
    float predictedFwd;
    float predictedRight;
    float velocityFwd;
    float velocityRight;
    float intentScale;
    float sourceCenterX;
    float sourceCenterY;
} beaconControlCandidate;

typedef struct
{
    beaconControlCandidate candidate;
    uint8_t searchActive;
    int8_t searchDirection;
    uint8_t qualifiedCount;
} beaconTargetContinuityOutput;

typedef struct
{
    beaconControlCandidate last;
    uint32_t lastTickMs;
    uint32_t searchStartTickMs;
    uint8_t trendValid;
    uint8_t searchRunning;
    uint8_t searchTimedOut;
    int8_t searchDirection;
    uint8_t edgeHoldActive;
    uint8_t clockPrimed;
    uint8_t rejectedOwnerSource;
    uint32_t clockTickMs;
} beaconTargetContinuity;

void beaconTargetContinuityInit(beaconTargetContinuity *continuity);
uint8_t beaconTargetContinuityBodyToObserver(const beaconSourceProfile *profile,
    float errFwd, float errRight, float *u, float *v);
void beaconTargetContinuityStep(beaconTargetContinuity *continuity,
    const beaconSourceObservationView *views,
    uint8_t viewCount,
    uint32_t tickMs,
    uint16_t edgeHoldMs,
    uint16_t searchTimeoutMs,
    uint8_t searchEnabled,
    uint8_t targetAdvanceAllowed,
    uint8_t searchAdvanceAllowed,
    beaconTargetContinuityOutput *output);

#endif
