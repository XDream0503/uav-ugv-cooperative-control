#ifndef OBSERVER_OVERLAY_POSE_MAPPING_H
#define OBSERVER_OVERLAY_POSE_MAPPING_H

#include <math.h>
#include <stdint.h>

typedef struct
{
    uint16_t x;
    uint16_t y;
    int16_t headingQ8;
    uint8_t poseMapped;
    uint8_t headingMapped;
} observerOverlayPoseMapping;

static inline uint8_t observerOverlayMapCoordinate(float value,
    uint16_t limit, uint16_t *pixel)
{
    if ((pixel == 0) || (!isfinite(value)) ||
        (value < 0.0f) || (value > (float) (limit - 1u))) return 0u;
    *pixel = (uint16_t) (value + 0.5f);
    return 1u;
}

static inline void observerOverlayPoseMap(float rawX, float rawY,
    float offsetX, float offsetY, uint8_t poseValid,
    float rawHeadingRad, uint8_t headingValid,
    observerOverlayPoseMapping *mapping)
{
    if (mapping == 0) return;
    mapping->x = 0u;
    mapping->y = 0u;
    mapping->headingQ8 = 0;
    mapping->poseMapped = 0u;
    mapping->headingMapped = 0u;
    if ((poseValid == 0u) ||
        (observerOverlayMapCoordinate(rawX + offsetX, 188u,
            &mapping->x) == 0u) ||
        (observerOverlayMapCoordinate(rawY + offsetY, 120u,
            &mapping->y) == 0u)) return;
    mapping->poseMapped = 1u;
    if ((headingValid == 0u) || (!isfinite(rawHeadingRad)) ||
        (rawHeadingRad < -3.1415927f) ||
        (rawHeadingRad > 3.1415927f)) return;
    mapping->headingQ8 = (int16_t) (rawHeadingRad * 256.0f);
    mapping->headingMapped = 1u;
}

#endif
