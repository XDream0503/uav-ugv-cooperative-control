#include "takeoffMotionGate.h"

#include <string.h>

#include "uartLinkProto.h"

typedef struct
{
    uint32_t epoch;
    uint32_t delayElapsedMs;
    uint32_t lastPrepareMs;
    uint16_t delayMs;
    uint8_t phase;
    uint8_t episodeActive;
    uint8_t mode2Selected;
    uint8_t runtimePermitted;
    uint8_t delayClockPrimed;
} takeoffMotionGateContextStruct;

static takeoffMotionGateContextStruct gateContext;

static void fillDecision(takeoffMotionGateDecisionStruct *decision)
{
    if (decision == 0)
    {
        return;
    }

    decision->epoch = gateContext.epoch;
    decision->phase = gateContext.phase;
    decision->motionUnlocked = (uint8_t) (
        gateContext.runtimePermitted != 0u &&
        (gateContext.phase == TAKEOFF_MOTION_PHASE_PREBEACON ||
         gateContext.phase == TAKEOFF_MOTION_PHASE_NORMAL));
    decision->suppressNavigator = (uint8_t) (gateContext.mode2Selected != 0u &&
        (gateContext.runtimePermitted == 0u ||
         gateContext.phase == TAKEOFF_MOTION_PHASE_INACTIVE ||
         gateContext.phase == TAKEOFF_MOTION_PHASE_DELAY));
    decision->startupForwardActive = (uint8_t) (
        gateContext.runtimePermitted != 0u &&
        gateContext.phase == TAKEOFF_MOTION_PHASE_PREBEACON);
}

static void endEpisode(void)
{
    gateContext.delayElapsedMs = 0u;
    gateContext.lastPrepareMs = 0u;
    gateContext.phase = TAKEOFF_MOTION_PHASE_INACTIVE;
    gateContext.episodeActive = 0u;
    gateContext.runtimePermitted = 0u;
    gateContext.delayClockPrimed = 0u;
}

void takeoffMotionGateInit(void)
{
    (void) memset(&gateContext, 0, sizeof(gateContext));
    gateContext.phase = TAKEOFF_MOTION_PHASE_INACTIVE;
}

void takeoffMotionGateApplyParams(uint16_t postTakeoffDelayMs)
{
    gateContext.delayMs = postTakeoffDelayMs;
}

void takeoffMotionGatePrepare(const takeoffMotionGateInputStruct *input,
    takeoffMotionGateDecisionStruct *decision)
{
    uint8_t explicitEpisodeExit;
    uint8_t episodeStart;
    uint8_t previousRuntimePermitted;
    uint32_t elapsedStepMs = 0u;

    if (input == 0)
    {
        endEpisode();
        gateContext.mode2Selected = 0u;
        fillDecision(decision);
        return;
    }

    if (input->core0StatusValid != 0u)
    {
        gateContext.mode2Selected = (uint8_t) (
            input->systemMode == UART_LINK_SYS_MODE_RS485_AUTO);
    }
    explicitEpisodeExit = (uint8_t) (input->core0StatusValid != 0u &&
        (gateContext.mode2Selected == 0u || input->launched == 0u));
    if (explicitEpisodeExit != 0u)
    {
        endEpisode();
        fillDecision(decision);
        return;
    }

    episodeStart = (uint8_t) (gateContext.episodeActive == 0u &&
        input->core0StatusValid != 0u &&
        gateContext.mode2Selected != 0u && input->launched != 0u &&
        input->cruiseQualified != 0u);
    if (episodeStart != 0u)
    {
        gateContext.episodeActive = 1u;
        gateContext.delayElapsedMs = 0u;
        gateContext.lastPrepareMs = input->nowMs;
        gateContext.delayClockPrimed = 1u;
        gateContext.epoch++;
        if (gateContext.epoch == 0u)
        {
            gateContext.epoch = 1u;
        }
        gateContext.phase = TAKEOFF_MOTION_PHASE_DELAY;
    }
    else if (gateContext.episodeActive != 0u)
    {
        if (gateContext.delayClockPrimed != 0u)
        {
            elapsedStepMs = (uint32_t) (input->nowMs - gateContext.lastPrepareMs);
        }
        gateContext.lastPrepareMs = input->nowMs;
        gateContext.delayClockPrimed = 1u;
    }

    previousRuntimePermitted = gateContext.runtimePermitted;
    gateContext.runtimePermitted = (uint8_t) (
        gateContext.episodeActive != 0u && input->core0StatusValid != 0u &&
        gateContext.mode2Selected != 0u && input->launched != 0u &&
        input->cruiseQualified != 0u && input->runtimePermitted != 0u);

    if (gateContext.phase == TAKEOFF_MOTION_PHASE_DELAY &&
        gateContext.runtimePermitted != 0u &&
        (gateContext.delayMs == 0u || previousRuntimePermitted != 0u))
    {
        if ((UINT32_MAX - gateContext.delayElapsedMs) < elapsedStepMs)
        {
            gateContext.delayElapsedMs = UINT32_MAX;
        }
        else
        {
            gateContext.delayElapsedMs += elapsedStepMs;
        }
        if (gateContext.delayElapsedMs >= (uint32_t) gateContext.delayMs)
        {
            gateContext.phase = TAKEOFF_MOTION_PHASE_PREBEACON;
        }
    }

    fillDecision(decision);
}

void takeoffMotionGateFinalize(uint8_t freshTargetAccepted,
    takeoffMotionGateDecisionStruct *decision)
{
    if (gateContext.phase == TAKEOFF_MOTION_PHASE_PREBEACON &&
        gateContext.runtimePermitted != 0u && freshTargetAccepted != 0u)
    {
        gateContext.phase = TAKEOFF_MOTION_PHASE_NORMAL;
    }
    fillDecision(decision);
}
