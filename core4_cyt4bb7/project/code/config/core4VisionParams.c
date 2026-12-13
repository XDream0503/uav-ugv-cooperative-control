#include "core4VisionParams.h"

#include <string.h>

static core4VisionParamsStruct g_activeParams;
static uint32_t g_revision;

static uint32_t clampU32(uint32_t value, uint32_t minimum, uint32_t maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static uint16_t clampU16(uint16_t value, uint16_t minimum, uint16_t maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

void core4VisionParamsLoadDefaults(core4VisionParamsStruct *params)
{
    if (params == NULL)
    {
        return;
    }

    memset(params, 0, sizeof(*params));
    params->exposure = CORE4_VISION_EXPOSURE_DEFAULT;
    params->hudPeriodMs = CORE4_VISION_HUD_PERIOD_DEFAULT_MS;
    params->previewPeriodMs = CORE4_VISION_PREVIEW_PERIOD_DEFAULT_MS;
    params->statsPeriodMs = CORE4_VISION_STATS_PERIOD_DEFAULT_MS;
    params->binaryLow = CORE4_VISION_BINARY_LOW_DEFAULT;
    params->binaryHigh = CORE4_VISION_BINARY_HIGH_DEFAULT;
    params->legacyCannyLow = CORE4_VISION_LEGACY_CANNY_LOW_DEFAULT;
    params->legacyCannyHigh = CORE4_VISION_LEGACY_CANNY_HIGH_DEFAULT;
}

void core4VisionParamsSanitize(core4VisionParamsStruct *params)
{
    if (params == NULL)
    {
        return;
    }

    if (params->exposure < CORE4_VISION_EXPOSURE_MIN)
    {
        params->exposure = CORE4_VISION_EXPOSURE_MIN;
    }
    if (params->exposure > CORE4_VISION_EXPOSURE_MAX)
    {
        params->exposure = CORE4_VISION_EXPOSURE_MAX;
    }
    params->hudPeriodMs = clampU32(params->hudPeriodMs,
        CORE4_VISION_HUD_PERIOD_MIN_MS,
        CORE4_VISION_HUD_PERIOD_MAX_MS);
    params->previewPeriodMs = clampU32(params->previewPeriodMs,
        CORE4_VISION_PREVIEW_PERIOD_MIN_MS,
        CORE4_VISION_PREVIEW_PERIOD_MAX_MS);
    params->statsPeriodMs = clampU32(params->statsPeriodMs,
        CORE4_VISION_STATS_PERIOD_MIN_MS,
        CORE4_VISION_STATS_PERIOD_MAX_MS);
    params->binaryLow = clampU16(params->binaryLow,
        CORE4_VISION_BINARY_MIN,
        CORE4_VISION_BINARY_MAX);
    params->binaryHigh = clampU16(params->binaryHigh,
        CORE4_VISION_BINARY_MIN,
        CORE4_VISION_BINARY_MAX);
    if (params->binaryLow > params->binaryHigh)
    {
        params->binaryLow = params->binaryHigh;
    }
    params->legacyCannyLow = clampU16(params->legacyCannyLow,
        CORE4_VISION_LEGACY_CANNY_MIN,
        CORE4_VISION_LEGACY_CANNY_MAX);
    params->legacyCannyHigh = clampU16(params->legacyCannyHigh,
        CORE4_VISION_LEGACY_CANNY_MIN,
        CORE4_VISION_LEGACY_CANNY_MAX);
    if ((uint32_t) params->legacyCannyLow + CORE4_VISION_LEGACY_CANNY_GAP >
        params->legacyCannyHigh)
    {
        if (params->legacyCannyHigh >=
            (CORE4_VISION_LEGACY_CANNY_MIN + CORE4_VISION_LEGACY_CANNY_GAP))
        {
            params->legacyCannyLow = (uint16_t) (params->legacyCannyHigh -
                                                 CORE4_VISION_LEGACY_CANNY_GAP);
        }
        else
        {
            params->legacyCannyLow = CORE4_VISION_LEGACY_CANNY_MIN;
            params->legacyCannyHigh = (uint16_t) (CORE4_VISION_LEGACY_CANNY_MIN +
                                                  CORE4_VISION_LEGACY_CANNY_GAP);
        }
    }
}

void core4VisionParamsSetInitial(const core4VisionParamsStruct *params)
{
    if (params == NULL)
    {
        return;
    }

    g_activeParams = *params;
    core4VisionParamsSanitize(&g_activeParams);
    g_revision = 1u;
}

void core4VisionParamsCommit(const core4VisionParamsStruct *params)
{
    if (params == NULL)
    {
        return;
    }

    g_activeParams = *params;
    core4VisionParamsSanitize(&g_activeParams);
    g_revision++;
    if (g_revision == 0u) g_revision = 1u;
}

const core4VisionParamsStruct *core4VisionParamsGetActive(void)
{
    return &g_activeParams;
}

uint32_t core4VisionParamsGetRevision(void)
{
    return g_revision;
}
