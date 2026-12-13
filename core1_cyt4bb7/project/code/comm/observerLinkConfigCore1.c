#include "observerLinkConfigCore1.h"

#include <limits.h>
#include <string.h>

#include "configBeaconDetect.h"
#include "core4LinkCore1.h"
#include "visionParams.h"

typedef struct
{
    uint8_t initialized;
    uint32_t revision;
    uint32_t hash;
    uint32_t session;
} observerEndpointConfigIdentity;

static observerEndpointConfigIdentity g_core3Identity;
static observerEndpointConfigIdentity g_core4Identity;

static void buildConfig(const visionParamsStruct *params,
    uint8_t sourceId,
    observerLinkSharedConfig *config)
{
    memset(config, 0, sizeof(*config));
    config->detectMode = params->detectMode;
    config->maxBeacons = params->maxBeacons;
    config->edgePredictionHoldMs = params->planningEdgePredictionHoldMs;
    config->sourceId = sourceId;
    config->profileVersion = 1u;
    config->c1BorderEnterLeft = params->c1BorderEnterLeft;
    config->c1BorderEnterRight = params->c1BorderEnterRight;
    config->c1BorderEnterTop = params->c1BorderEnterTop;
    config->c1BorderEnterBottom = params->c1BorderEnterBottom;
    config->c1BorderExitLeft = params->c1BorderExitLeft;
    config->c1BorderExitRight = params->c1BorderExitRight;
    config->c1BorderExitTop = params->c1BorderExitTop;
    config->c1BorderExitBottom = params->c1BorderExitBottom;
    config->observerBorderEnterLeft = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderEnterLeft : params->observerBorderEnterLeft;
    config->observerBorderEnterRight = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderEnterRight : params->observerBorderEnterRight;
    config->observerBorderEnterTop = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderEnterTop : params->observerBorderEnterTop;
    config->observerBorderEnterBottom = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderEnterBottom : params->observerBorderEnterBottom;
    config->observerBorderExitLeft = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderExitLeft : params->observerBorderExitLeft;
    config->observerBorderExitRight = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderExitRight : params->observerBorderExitRight;
    config->observerBorderExitTop = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderExitTop : params->observerBorderExitTop;
    config->observerBorderExitBottom = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4BorderExitBottom : params->observerBorderExitBottom;
    config->c1EdgeBandLeft = params->c1EdgeBandLeft;
    config->c1EdgeBandRight = params->c1EdgeBandRight;
    config->c1EdgeBandTop = params->c1EdgeBandTop;
    config->c1EdgeBandBottom = params->c1EdgeBandBottom;
    config->observerEdgeBandLeft = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4EdgeBandLeft : params->observerEdgeBandLeft;
    config->observerEdgeBandRight = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4EdgeBandRight : params->observerEdgeBandRight;
    config->observerEdgeBandTop = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4EdgeBandTop : params->observerEdgeBandTop;
    config->observerEdgeBandBottom = (sourceId == OBSERVER_LINK_SOURCE_CORE4) ?
        params->c4EdgeBandBottom : params->observerEdgeBandBottom;
    config->beaconSizeMin = params->beaconSizeMin;
    config->beaconSizeMax = params->beaconSizeMax;
    config->beaconEccMax = params->beaconEccMax;
    config->beaconBrightnessMin = params->beaconBrightnessMin;
    config->beaconMaxEndpoints = params->beaconMaxEndpoints;
    config->beaconFillMin = params->beaconFillMin;
    config->beaconHuMax = params->beaconHuMax;
    config->beaconHuAreaMin = params->beaconHuAreaMin;
    config->trackMaxAssocDist = params->trackMaxAssocDist;
    config->trackSizeRatioMax = params->trackSizeRatioMax;
    config->trackConfirmHits = params->trackConfirmHits;
    config->trackDropMisses = params->trackDropMisses;
    config->trackCoastMisses = params->trackCoastMisses;
    config->trackPositionAlpha = params->trackPositionAlpha;
    config->trackSizeAlpha = params->trackSizeAlpha;
    config->trackAreaVelAlpha = params->trackAreaVelAlpha;
    config->trackAssocScoreMax = params->trackAssocScoreMax;
    config->trackAssocAreaWeight = params->trackAssocAreaWeight;
    config->trackAssocAreaVelWeight = params->trackAssocAreaVelWeight;
    config->beaconHuTemplate[0] = VISION_BEACON_HU_TEMPLATE_0;
    config->beaconHuTemplate[1] = VISION_BEACON_HU_TEMPLATE_1;
    config->beaconHuTemplate[2] = VISION_BEACON_HU_TEMPLATE_2;
    config->beaconHuTemplate[3] = VISION_BEACON_HU_TEMPLATE_3;
    config->beaconHuTemplate[4] = VISION_BEACON_HU_TEMPLATE_4;
    config->beaconHuTemplate[5] = VISION_BEACON_HU_TEMPLATE_5;
    config->beaconHuTemplate[6] = VISION_BEACON_HU_TEMPLATE_6;
}

static uint32_t nextRevision(uint32_t revision)
{
    return (revision == UINT32_MAX) ? 1u : (revision + 1u);
}

static uint32_t refreshCore3Identity(const visionParamsStruct *params,
    uint32_t hash)
{
    if (g_core3Identity.initialized == 0u)
    {
        g_core3Identity.revision = ((params->sharedConfigRevision != 0u) &&
            (params->sharedConfigHash == hash)) ?
            params->sharedConfigRevision : nextRevision(params->sharedConfigRevision);
        g_core3Identity.initialized = 1u;
    }
    else if (g_core3Identity.hash != hash)
    {
        g_core3Identity.revision = nextRevision(g_core3Identity.revision);
    }
    g_core3Identity.hash = hash;
    if ((params->sharedConfigRevision != g_core3Identity.revision) ||
        (params->sharedConfigHash != hash))
    {
        (void) visionParamsUpdateSharedIdentity(g_core3Identity.revision, hash);
    }
    return g_core3Identity.revision;
}

static uint32_t refreshCore4Identity(uint32_t session, uint32_t hash)
{
    if (session == 0u) return 0u;
    if ((g_core4Identity.initialized == 0u) ||
        (g_core4Identity.session != session))
    {
        /* Core4没有Flash身份槽；每个独立endpoint session建立自己的运行时seed。 */
        g_core4Identity.revision = session;
        g_core4Identity.session = session;
        g_core4Identity.initialized = 1u;
    }
    else if (g_core4Identity.hash != hash)
    {
        g_core4Identity.revision = nextRevision(g_core4Identity.revision);
    }
    g_core4Identity.hash = hash;
    return g_core4Identity.revision;
}

uint8_t observerLinkConfigCore1Provide(void *providerContext,
    uint8_t sourceId,
    observerLinkSharedConfig *config)
{
    visionParamsStruct params;
    observerLinkSharedConfig desired;
    uint32_t revision;
    uint32_t hash;
    (void) providerContext;
    if ((config == NULL) ||
        ((sourceId != OBSERVER_LINK_SOURCE_CORE3) &&
         (sourceId != OBSERVER_LINK_SOURCE_CORE4))) return 0u;
    visionParamsGetActive(&params);
    buildConfig(&params, sourceId, &desired);
    hash = observerLinkSharedConfigHash(&desired);
    if (sourceId == OBSERVER_LINK_SOURCE_CORE3)
    {
        revision = refreshCore3Identity(&params, hash);
    }
    else
    {
        core4LinkCore1Status status;
        core4LinkCore1GetStatus(&status);
        revision = refreshCore4Identity(status.localSession, hash);
    }
    if (revision == 0u) return 0u;
    *config = desired;
    config->revision = revision;
    config->hash = hash;
    return observerLinkSharedConfigIsValid(config);
}
