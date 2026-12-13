#ifndef OM_TRACKING_INTERNAL_H
#define OM_TRACKING_INTERNAL_H

/*
 * openMorph 跟踪滤波内部助手。
 * 必须在 om_internal.h 之后包含；普通 static 保持各翻译单元原有本地链接与调用语义。
 */

static void omTrackingLowPass(LowPassFilterData* f, float sample, float alpha)
{
    f->alpha = alpha;
    lowPassFilter(f, sample);
}

static void omTrackingAngleLowPass(LowPassFilterData* f, float sample, float alpha)
{
    f->alpha = alpha;
    if (f->firstFlag == 1u)
    {
        lowPassFilterReset(f, sample);
        return;
    }
    float diff = sample - f->lastOutput;
    diff = wrapToPi(diff);
    lowPassFilter(f, f->lastOutput + diff);
    float out = f->filteredValue;
    out = wrapToPi(out);
    f->filteredValue = out;
    f->lastOutput = out;
}

static void omTrackingUpdateVelocity(CONTOUR_DETECTOR_STRUCT* obj, float rawX, float rawY, float sampleDtS)
{
    if (!obj->velocityPrimed)
    {
        obj->lastRawCenterX = rawX;
        obj->lastRawCenterY = rawY;
        lowPassFilterReset(&obj->velocityXFilter, 0.0f);
        lowPassFilterReset(&obj->velocityYFilter, 0.0f);
        obj->velocityPrimed = 1u;
        return;
    }

    if (sampleDtS >= OM_VELOCITY_DT_MIN_S && sampleDtS <= OM_VELOCITY_DT_MAX_S)
    {
        obj->velocityXFilter.alpha = OM_VELOCITY_ALPHA;
        obj->velocityYFilter.alpha = OM_VELOCITY_ALPHA;
        lowPassFilter(&obj->velocityXFilter, (rawX - obj->lastRawCenterX) / sampleDtS);
        lowPassFilter(&obj->velocityYFilter, (rawY - obj->lastRawCenterY) / sampleDtS);
    }
    else
    {
        lowPassFilterReset(&obj->velocityXFilter, 0.0f);
        lowPassFilterReset(&obj->velocityYFilter, 0.0f);
    }

    obj->lastRawCenterX = rawX;
    obj->lastRawCenterY = rawY;
}

static void omTrackingResetVelocity(CONTOUR_DETECTOR_STRUCT* obj)
{
    obj->velocityPrimed = 0u;
    obj->lastRawCenterX = 0.0f;
    obj->lastRawCenterY = 0.0f;
    lowPassFilterReset(&obj->velocityXFilter, 0.0f);
    lowPassFilterReset(&obj->velocityYFilter, 0.0f);
}

#endif /* OM_TRACKING_INTERNAL_H */
