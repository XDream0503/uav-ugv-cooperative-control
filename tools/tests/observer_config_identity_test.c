#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "core4LinkCore1.h"
#include "observerLinkConfigCore1.h"
#include "visionParams.h"

static visionParamsStruct g_params;
static core4LinkCore1Status g_core4Status;

void visionParamsGetActive(visionParamsStruct *out)
{
    assert(out != 0);
    *out = g_params;
}

uint8_t visionParamsUpdateSharedIdentity(uint32_t revision, uint32_t hash)
{
    g_params.sharedConfigRevision = revision;
    g_params.sharedConfigHash = hash;
    return 1u;
}

void core4LinkCore1GetStatus(core4LinkCore1Status *status)
{
    assert(status != 0);
    *status = g_core4Status;
}

static void initValidParams(void)
{
    memset(&g_params, 0, sizeof(g_params));
    memset(&g_core4Status, 0, sizeof(g_core4Status));
    g_params.sharedConfigRevision = 10u;
    g_params.maxBeacons = 3u;
    g_params.beaconSizeMin = 1u;
    g_params.beaconSizeMax = 100u;
    g_params.beaconEccMax = 1.0f;
    g_params.beaconMaxEndpoints = 10u;
    g_params.beaconFillMin = 0.5f;
    g_params.beaconHuMax = 10.0f;
    g_params.beaconHuAreaMin = 1u;
    g_params.trackMaxAssocDist = 10.0f;
    g_params.trackSizeRatioMax = 2.0f;
    g_params.trackConfirmHits = 1u;
    g_params.trackDropMisses = 1u;
    g_params.trackCoastMisses = 1u;
    g_params.trackPositionAlpha = 0.5f;
    g_params.trackSizeAlpha = 0.5f;
    g_params.trackAreaVelAlpha = 0.5f;
    g_params.trackAssocScoreMax = 1.0f;
    g_params.trackAssocAreaWeight = 0.5f;
    g_params.trackAssocAreaVelWeight = 0.5f;
    g_core4Status.localSession = 100u;
}

int main(void)
{
    observerLinkSharedConfig c3a;
    observerLinkSharedConfig c3b;
    observerLinkSharedConfig c3c;
    observerLinkSharedConfig c3d;
    observerLinkSharedConfig c4a;
    observerLinkSharedConfig c4b;
    observerLinkSharedConfig c4c;
    observerLinkSharedConfig c4d;

    initValidParams();
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE3, &c3a));
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE4, &c4a));
    assert(c3a.revision == 11u);
    assert(c4a.revision == 100u);

    g_params.c4BorderEnterLeft = 2u;
    g_params.c4BorderExitLeft = 1u;
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE3, &c3b));
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE4, &c4b));
    assert(c3b.revision == c3a.revision && c3b.hash == c3a.hash);
    assert(c4b.revision == c4a.revision + 1u && c4b.hash != c4a.hash);

    g_params.observerBorderEnterLeft = 2u;
    g_params.observerBorderExitLeft = 1u;
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE3, &c3c));
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE4, &c4c));
    assert(c3c.revision == c3b.revision + 1u && c3c.hash != c3b.hash);
    assert(c4c.revision == c4b.revision && c4c.hash == c4b.hash);

    g_params.maxBeacons = 4u;
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE3, &c3d));
    assert(observerLinkConfigCore1Provide(0, OBSERVER_LINK_SOURCE_CORE4, &c4d));
    assert(c3d.revision == c3c.revision + 1u && c3d.hash != c3c.hash);
    assert(c4d.revision == c4c.revision + 1u && c4d.hash != c4c.hash);

    return 0;
}
