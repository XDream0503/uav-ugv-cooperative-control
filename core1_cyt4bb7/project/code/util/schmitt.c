/*
 * schmitt.c
 *
 *  Created: 20250718
 *  Author: XDream
 */
#include "schmitt.h"

void schmittInit(SchmittTrigger *obj, float upperThresh, float lowerThresh, uint8_t initState)
{
    initState = (initState > 0u) ? 1u : 0u;

    if (upperThresh < lowerThresh)
    {
        obj->upperThreshold = lowerThresh;
        obj->lowerThreshold = upperThresh;
    }
    else
    {
        obj->upperThreshold = upperThresh;
        obj->lowerThreshold = lowerThresh;
    }

    obj->outputState = initState;
}

void schmittSetThresholds(SchmittTrigger *obj, float upperThresh, float lowerThresh)
{
    if (upperThresh < lowerThresh)
    {
        obj->upperThreshold = lowerThresh;
        obj->lowerThreshold = upperThresh;
    }
    else
    {
        obj->upperThreshold = upperThresh;
        obj->lowerThreshold = lowerThresh;
    }
}

void schmittUpdate(SchmittTrigger *obj, float inputValue)
{
    const float val = inputValue;
    obj->outputState = obj->outputState
        ? ((val <= obj->lowerThreshold) ? 0u : 1u)
        : ((val >= obj->upperThreshold) ? 1u : 0u);
}

void schmittReset(SchmittTrigger *obj, uint8_t state)
{
    obj->outputState = (state > 0u) ? 1u : 0u;
}
