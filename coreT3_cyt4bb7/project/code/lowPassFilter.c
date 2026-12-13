/*
 * lowPassFilter.c
 *
 *  Created: 20250319
 *  Author: XDream
 */
#include "lowPassFilter.h"

void lowPassFilterInit(LowPassFilterData *obj, float alpha)
{
    obj->alpha = alpha;

    obj->filteredValue = 0;
    obj->firstFlag = 1;
    obj->lastOutput = 0;
}

void lowPassFilterReset(LowPassFilterData *obj, float value)
{
    obj->firstFlag = 0u;
    obj->lastOutput = value;
    obj->filteredValue = value;
}

void lowPassFilter(LowPassFilterData *obj, const float value)
{
    if ((obj)->firstFlag == 1u)
    {
        (obj)->firstFlag = 0u;
        (obj)->lastOutput = value;
    }
    (obj)->filteredValue = (obj)->alpha * value + (1.0f - (obj)->alpha) * (obj)->lastOutput;
    (obj)->lastOutput = (obj)->filteredValue;
}
