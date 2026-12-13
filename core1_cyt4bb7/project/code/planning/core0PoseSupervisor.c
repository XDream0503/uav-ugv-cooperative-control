#include "core0PoseSupervisor.h"

#include <string.h>

#include "core1KvmRouter.h"
#include "coreDataTransfer.h"
#include "uartLinkProto.h"

#define POSE_ZERO_WAIT_MS (3000u)
#define POSE_MAX_X_Q8 (187u * 256u)
#define POSE_MAX_Y_Q8 (119u * 256u)

typedef struct
{
    core0PoseSupervisorSnapshot snapshot;
    uint32_t lastPositionTickMs;
    uint32_t lastHeadingTickMs;
    uint32_t lastSeq;
    uint8_t havePosition;
    uint8_t haveHeading;
    uint8_t poseSeqPrimed;
    uint8_t poseEpochPrimed;
    uint8_t trustedLaunchKnown;
    uint8_t lastTrustedLaunched;
    uint8_t episodePositionQualified;
    uint8_t episodeFencePrimed;
} poseSupervisorContext;

static poseSupervisorContext g_pose;

static float wrapPi(float value)
{
    while (value > 3.14159265358979323846f) value -= 6.28318530717958647692f;
    while (value < -3.14159265358979323846f) value += 6.28318530717958647692f;
    return value;
}

static uint16_t ageU16(uint32_t now, uint32_t then)
{
    uint32_t age = now - then;
    return (age > 0xFFFFu) ? 0xFFFFu : (uint16_t) age;
}

static uint8_t finiteFloat(float value)
{
    return (uint8_t) ((value == value) &&
        (value > -3.4028234e38f) && (value < 3.4028234e38f));
}

static uint8_t seq32Advanced(uint32_t sequence, uint32_t previous)
{
    uint32_t delta = sequence - previous;
    return (uint8_t) ((delta != 0u) && (delta < 0x80000000u));
}

static void beginPositionEpisode(void)
{
    g_pose.episodePositionQualified = 0u;
    g_pose.episodeFencePrimed = (uint8_t) (
        (g_pose.poseEpochPrimed != 0u) &&
        (g_pose.poseSeqPrimed != 0u));
}

void core0PoseSupervisorInit(void)
{
    memset(&g_pose, 0, sizeof(g_pose));
    g_pose.snapshot.stage = CORE0_POSE_STAGE_WAIT_FIRST;
}

void core0PoseSupervisorStep(uint32_t tickMs,
    uint16_t holdMs,
    float minHeadingConfidence,
    int8_t headingSign,
    float headingOffsetRad,
    core0PoseSupervisorSnapshot *snapshot)
{
    core1SystemFactsSnapshot facts;
    core0PoseToVisionStruct pose;
    uint8_t transportAlive;
    uint8_t statusUsable;
    uint8_t launched = 0u;
    uint8_t poseAdvanced = 0u;
    uint8_t positionAccepted = 0u;
    uint8_t epochChanged = 0u;
    uint8_t episodeStarted = 0u;
    core1KvmRouterGetSystemFacts(&facts);
    transportAlive = (uint8_t) ((facts.ready != 0u) &&
        (facts.linkUp != 0u));
    statusUsable = (uint8_t) (transportAlive &&
        (facts.core0StatusValid != 0u));
    g_pose.snapshot.linkAlive = transportAlive;
    if ((transportAlive != 0u) &&
        (coreDataTryReadCore0Pose(&pose) != 0u) &&
        (pose.magic == CORE1_C0POSE_READY_MAGIC))
    {
        if ((g_pose.poseEpochPrimed != 0u) &&
            (pose.poseEpoch != g_pose.snapshot.poseEpoch))
        {
            epochChanged = 1u;
        }
        if (epochChanged != 0u)
        {
            g_pose.poseSeqPrimed = 0u;
        }
        if ((g_pose.poseEpochPrimed == 0u) || (epochChanged != 0u))
        {
            g_pose.poseEpochPrimed = 1u;
            g_pose.snapshot.poseEpoch = pose.poseEpoch;
        }
        if ((g_pose.poseSeqPrimed == 0u) ||
            (seq32Advanced(pose.seq32, g_pose.lastSeq) != 0u))
        {
            uint8_t sourceOk;
            uint8_t positionOk;
            uint8_t headingOk;
            poseAdvanced = 1u;
            g_pose.poseSeqPrimed = 1u;
            g_pose.lastSeq = pose.seq32;
            g_pose.snapshot.confidenceQ8 = pose.confidenceQ8;
            g_pose.snapshot.flags = pose.flags;
            sourceOk = (uint8_t) (
                ((pose.flags & UART_LINK_POSE_FLAG_TRACK_LOCKED) != 0u) &&
                ((pose.flags & UART_LINK_POSE_FLAG_TARGET_LOST) == 0u));
            positionOk = (uint8_t) (sourceOk &&
                ((pose.flags & UART_LINK_POSE_FLAG_POSITION_NUMERIC_VALID) != 0u) &&
                ((pose.flags & UART_LINK_POSE_FLAG_POSITION_FRESH) != 0u) &&
                (pose.xQ8 <= POSE_MAX_X_Q8) &&
                (pose.yQ8 <= POSE_MAX_Y_Q8));
            headingOk = (uint8_t) (
                ((pose.flags & UART_LINK_POSE_FLAG_HEADING_FRESH) != 0u) &&
                ((float) pose.confidenceQ8 / 255.0f >= minHeadingConfidence) &&
                (finiteFloat(pose.orientationRad) != 0u) &&
                (pose.orientationRad >= -3.1415927f) && (pose.orientationRad <= 3.1415927f));
            if (positionOk != 0u)
            {
                g_pose.snapshot.x = (float) pose.xQ8 / 256.0f;
                g_pose.snapshot.y = (float) pose.yQ8 / 256.0f;
                g_pose.lastPositionTickMs = tickMs;
                g_pose.havePosition = 1u;
                positionAccepted = 1u;
            }
            if (headingOk != 0u)
            {
                g_pose.snapshot.headingRad = wrapPi((float) headingSign *
                    pose.orientationRad + headingOffsetRad);
                g_pose.lastHeadingTickMs = tickMs;
                g_pose.haveHeading = 1u;
            }
        }
    }
    if ((epochChanged != 0u) && (g_pose.trustedLaunchKnown != 0u) &&
        (g_pose.lastTrustedLaunched != 0u))
    {
        beginPositionEpisode();
        episodeStarted = 1u;
    }
    if (statusUsable != 0u)
    {
        launched = (uint8_t) ((facts.core0StatusFlags &
            UART_LINK_C0_FLAG_LAUNCHED) != 0u);
        if (g_pose.trustedLaunchKnown == 0u)
        {
            g_pose.trustedLaunchKnown = 1u;
            g_pose.lastTrustedLaunched = launched;
            if (launched != 0u)
            {
                beginPositionEpisode();
                episodeStarted = 1u;
            }
        }
        else if (launched != g_pose.lastTrustedLaunched)
        {
            g_pose.lastTrustedLaunched = launched;
            if (launched != 0u)
            {
                beginPositionEpisode();
                episodeStarted = 1u;
            }
            else
            {
                g_pose.episodePositionQualified = 0u;
                g_pose.episodeFencePrimed = 0u;
            }
        }
        if ((launched != 0u) && (episodeStarted == 0u) &&
            (poseAdvanced != 0u))
        {
            if (g_pose.episodeFencePrimed == 0u)
            {
                g_pose.episodeFencePrimed = 1u;
            }
            else if (positionAccepted != 0u)
            {
                g_pose.episodePositionQualified = 1u;
            }
        }
    }
    g_pose.snapshot.positionAgeMs = g_pose.havePosition ?
        ageU16(tickMs, g_pose.lastPositionTickMs) : 0xFFFFu;
    g_pose.snapshot.headingAgeMs = g_pose.haveHeading ?
        ageU16(tickMs, g_pose.lastHeadingTickMs) : 0xFFFFu;
    g_pose.snapshot.positionValid = (uint8_t) (g_pose.havePosition &&
        g_pose.snapshot.positionAgeMs <= holdMs);
    g_pose.snapshot.headingValid = (uint8_t) (g_pose.haveHeading &&
        g_pose.snapshot.headingAgeMs <= holdMs);
    if (g_pose.snapshot.headingValid == 0u)
    {
        g_pose.haveHeading = 0u;
        g_pose.snapshot.headingRad = 0.0f;
    }
    g_pose.snapshot.positionHolding = (uint8_t) (g_pose.snapshot.positionValid &&
        g_pose.snapshot.positionAgeMs != 0u);
    g_pose.snapshot.headingHolding = (uint8_t) (g_pose.snapshot.headingValid &&
        g_pose.snapshot.headingAgeMs != 0u);
    if (statusUsable == 0u)
    {
        g_pose.snapshot.stage = CORE0_POSE_STAGE_LINK_BYPASS;
        g_pose.snapshot.motionPermitted = 0u;
        if (snapshot != 0) *snapshot = g_pose.snapshot;
        return;
    }
    if (launched == 0u)
    {
        g_pose.snapshot.stage = g_pose.snapshot.positionValid ? CORE0_POSE_STAGE_FRESH :
            CORE0_POSE_STAGE_WAIT_FIRST;
    }
    else if (g_pose.episodePositionQualified == 0u)
    {
        g_pose.snapshot.stage = CORE0_POSE_STAGE_WAIT_FIRST;
    }
    else
    {
        if (g_pose.snapshot.positionAgeMs == 0u) g_pose.snapshot.stage = CORE0_POSE_STAGE_FRESH;
        else if (g_pose.snapshot.positionAgeMs <= holdMs) g_pose.snapshot.stage = CORE0_POSE_STAGE_HOLD;
        else if (g_pose.snapshot.positionAgeMs < (uint32_t) holdMs + POSE_ZERO_WAIT_MS)
            g_pose.snapshot.stage = CORE0_POSE_STAGE_ZERO_WAIT;
        else g_pose.snapshot.stage = CORE0_POSE_STAGE_FAULT;
    }
    g_pose.snapshot.motionPermitted = (uint8_t) ((g_pose.snapshot.stage == CORE0_POSE_STAGE_FRESH) ||
        (g_pose.snapshot.stage == CORE0_POSE_STAGE_HOLD));
    if (snapshot != 0) *snapshot = g_pose.snapshot;
}
