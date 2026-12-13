#include "observerLinkProtocol.h"

#include <string.h>

#include "crc32Ieee.h"

static void putU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t) value;
    dst[1] = (uint8_t) (value >> 8);
}

static void putFloat(uint8_t *dst, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    dst[0] = (uint8_t) bits;
    dst[1] = (uint8_t) (bits >> 8);
    dst[2] = (uint8_t) (bits >> 16);
    dst[3] = (uint8_t) (bits >> 24);
}

static uint8_t finiteInRange(float value, float minimum, float maximum)
{
    if ((value != value) || (value > 1.0e30f) || (value < -1.0e30f))
    {
        return 0u;
    }
    return (uint8_t) ((value >= minimum) && (value <= maximum));
}

uint8_t observerLinkQuantizeSigned(float value, float scale,
    float minimum, float maximum, int16_t *quantized)
{
    float scaled;

    if ((quantized == NULL) ||
        (finiteInRange(value, minimum, maximum) == 0u) ||
        (finiteInRange(scale, 0.000001f, 1.0e30f) == 0u))
    {
        return 0u;
    }
    scaled = value * scale;
    if (finiteInRange(scaled, -32768.0f, 32767.0f) == 0u)
    {
        return 0u;
    }
    scaled += (scaled >= 0.0f) ? 0.5f : -0.5f;
    *quantized = (int16_t) scaled;
    return 1u;
}

static void packSharedConfig(const observerLinkSharedConfig *config,
    uint8_t payload[OBSERVER_LINK_SHARED_CONFIG_BYTES])
{
    uint8_t i;
    memset(payload, 0, OBSERVER_LINK_SHARED_CONFIG_BYTES);
    payload[8] = config->detectMode;
    payload[9] = config->maxBeacons;
    putU16(&payload[10], config->edgePredictionHoldMs);
    putU16(&payload[12], config->beaconSizeMin);
    putU16(&payload[14], config->beaconSizeMax);
    putFloat(&payload[16], config->beaconEccMax);
    payload[20] = config->beaconBrightnessMin;
    payload[21] = config->sourceId;
    putU16(&payload[22], config->beaconMaxEndpoints);
    putFloat(&payload[24], config->beaconFillMin);
    putFloat(&payload[28], config->beaconHuMax);
    putU16(&payload[32], config->beaconHuAreaMin);
    payload[34] = config->profileVersion;
    putFloat(&payload[36], config->trackMaxAssocDist);
    putFloat(&payload[40], config->trackSizeRatioMax);
    putU16(&payload[44], config->trackConfirmHits);
    putU16(&payload[46], config->trackDropMisses);
    putU16(&payload[48], config->trackCoastMisses);
    putFloat(&payload[52], config->trackPositionAlpha);
    putFloat(&payload[56], config->trackSizeAlpha);
    putFloat(&payload[60], config->trackAreaVelAlpha);
    putFloat(&payload[64], config->trackAssocScoreMax);
    putFloat(&payload[68], config->trackAssocAreaWeight);
    putFloat(&payload[72], config->trackAssocAreaVelWeight);
    for (i = 0u; i < 7u; i++)
    {
        putFloat(&payload[76u + (uint16_t) i * 4u],
            config->beaconHuTemplate[i]);
    }
    payload[104] = config->c1BorderEnterLeft;
    payload[105] = config->c1BorderEnterRight;
    payload[106] = config->c1BorderEnterTop;
    payload[107] = config->c1BorderEnterBottom;
    payload[108] = config->c1BorderExitLeft;
    payload[109] = config->c1BorderExitRight;
    payload[110] = config->c1BorderExitTop;
    payload[111] = config->c1BorderExitBottom;
    payload[112] = config->observerBorderEnterLeft;
    payload[113] = config->observerBorderEnterRight;
    payload[114] = config->observerBorderEnterTop;
    payload[115] = config->observerBorderEnterBottom;
    payload[116] = config->observerBorderExitLeft;
    payload[117] = config->observerBorderExitRight;
    payload[118] = config->observerBorderExitTop;
    payload[119] = config->observerBorderExitBottom;
    payload[120] = config->c1EdgeBandLeft;
    payload[121] = config->c1EdgeBandRight;
    payload[122] = config->c1EdgeBandTop;
    payload[123] = config->c1EdgeBandBottom;
    payload[124] = config->observerEdgeBandLeft;
    payload[125] = config->observerEdgeBandRight;
    payload[126] = config->observerEdgeBandTop;
    payload[127] = config->observerEdgeBandBottom;
}

uint32_t observerLinkSharedConfigHash(const observerLinkSharedConfig *config)
{
    uint8_t payload[OBSERVER_LINK_SHARED_CONFIG_BYTES];
    if (config == NULL) return 0u;
    packSharedConfig(config, payload);
    return crc32IeeeCalc(&payload[8], OBSERVER_LINK_SHARED_CONFIG_BYTES - 8u);
}

static uint8_t borderSideValid(uint8_t enter, uint8_t exit, uint8_t maximum)
{
    if ((enter == 0u) && (exit == 0u)) return 1u;
    return (uint8_t) ((enter >= 1u) && (enter <= maximum) && (exit < enter));
}

static uint8_t sharedConfigBorderValid(const observerLinkSharedConfig *config)
{
    return (uint8_t) (
        (config->edgePredictionHoldMs <= OBSERVER_LINK_EDGE_PREDICTION_HOLD_MS_MAX) &&
        (config->sourceId == OBSERVER_LINK_SOURCE_CORE4) &&
        (config->profileVersion == 1u) &&
        (config->c1EdgeBandLeft <= OBSERVER_LINK_EDGE_PREDICTION_BAND_X_MAX) &&
        (config->c1EdgeBandRight <= OBSERVER_LINK_EDGE_PREDICTION_BAND_X_MAX) &&
        (config->c1EdgeBandTop <= OBSERVER_LINK_EDGE_PREDICTION_BAND_Y_MAX) &&
        (config->c1EdgeBandBottom <= OBSERVER_LINK_EDGE_PREDICTION_BAND_Y_MAX) &&
        (config->observerEdgeBandLeft <= OBSERVER_LINK_EDGE_PREDICTION_BAND_X_MAX) &&
        (config->observerEdgeBandRight <= OBSERVER_LINK_EDGE_PREDICTION_BAND_X_MAX) &&
        (config->observerEdgeBandTop <= OBSERVER_LINK_EDGE_PREDICTION_BAND_Y_MAX) &&
        (config->observerEdgeBandBottom <= OBSERVER_LINK_EDGE_PREDICTION_BAND_Y_MAX) &&
        borderSideValid(config->c1BorderEnterLeft, config->c1BorderExitLeft, 93u) &&
        borderSideValid(config->c1BorderEnterRight, config->c1BorderExitRight, 93u) &&
        borderSideValid(config->c1BorderEnterTop, config->c1BorderExitTop, 59u) &&
        borderSideValid(config->c1BorderEnterBottom, config->c1BorderExitBottom, 59u) &&
        borderSideValid(config->observerBorderEnterLeft, config->observerBorderExitLeft, 93u) &&
        borderSideValid(config->observerBorderEnterRight, config->observerBorderExitRight, 93u) &&
        borderSideValid(config->observerBorderEnterTop, config->observerBorderExitTop, 59u) &&
        borderSideValid(config->observerBorderEnterBottom, config->observerBorderExitBottom, 59u));
}

uint8_t observerLinkSharedConfigIsValid(const observerLinkSharedConfig *config)
{
    uint8_t i;
    if ((config == NULL) || (config->revision == 0u) ||
        (config->hash != observerLinkSharedConfigHash(config)) ||
        (config->detectMode > 1u) ||
        (config->maxBeacons < 1u) || (config->maxBeacons > 32u) ||
        (sharedConfigBorderValid(config) == 0u) ||
        (config->beaconSizeMin < 1u) ||
        (config->beaconSizeMax <= config->beaconSizeMin) ||
        (config->beaconSizeMax > 60000u) ||
        (config->beaconMaxEndpoints > 200u) ||
        (config->beaconHuAreaMin < 1u) ||
        (config->beaconHuAreaMin > 100u) ||
        (config->trackConfirmHits < 1u) || (config->trackConfirmHits > 60u) ||
        (config->trackDropMisses < 1u) || (config->trackDropMisses > 60u) ||
        (config->trackCoastMisses < 1u) || (config->trackCoastMisses > 60u))
    {
        return 0u;
    }
    for (i = 0u; i < 7u; i++)
    {
        if (finiteInRange(config->beaconHuTemplate[i],
            -1000000.0f, 1000000.0f) == 0u)
        {
            return 0u;
        }
    }
    return (uint8_t) (
        finiteInRange(config->beaconEccMax, 0.0f, 20.0f) &&
        finiteInRange(config->beaconFillMin, 0.0f, 1.0f) &&
        finiteInRange(config->beaconHuMax, 0.0f, 200.0f) &&
        finiteInRange(config->trackMaxAssocDist, 1.0f, 100.0f) &&
        finiteInRange(config->trackSizeRatioMax, 1.1f, 10.0f) &&
        finiteInRange(config->trackPositionAlpha, 0.01f, 1.0f) &&
        finiteInRange(config->trackSizeAlpha, 0.01f, 1.0f) &&
        finiteInRange(config->trackAreaVelAlpha, 0.01f, 1.0f) &&
        finiteInRange(config->trackAssocScoreMax, 0.1f, 10.0f) &&
        finiteInRange(config->trackAssocAreaWeight, 0.0f, 3.0f) &&
        finiteInRange(config->trackAssocAreaVelWeight, 0.0f, 3.0f));
}
