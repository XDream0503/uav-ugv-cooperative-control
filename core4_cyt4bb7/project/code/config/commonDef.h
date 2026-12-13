#ifndef CORE4_COMMON_DEF_H
#define CORE4_COMMON_DEF_H

#include <stdint.h>

#define range(x, min, max)              (((x) < (min)) ? (min) : (((x) > (max)) ? (max) : (x)))
#define unsignRange(x, max)             (((x) > (max)) ? (max) : (x))

#define toRad(x)                        ((x) * 0.017453292519943295f)
#define toDeg(x)                        ((x) * 57.29577951308232f)

#ifndef PI
#define PI                              (3.14159265358979323846f)
#endif
#define TWO_PI                          (6.28318530717958647692f)
#define HALF_PI                         (1.57079632679489661923f)

#define BLACK                           (0)
#define WHITE                           (255)
#define cReverse(x)                     ((x) ? BLACK : WHITE)

static inline float clampf(float value, float minValue, float maxValue)
{
    return (value < minValue) ? minValue : ((value > maxValue) ? maxValue : value);
}

static inline float wrapToPi(float angle)
{
    while (angle > PI)
    {
        angle -= TWO_PI;
    }
    while (angle < -PI)
    {
        angle += TWO_PI;
    }
    return angle;
}

typedef struct
{
    uint8_t* ptr;
    uint32_t xLen;
    uint32_t yLen;
    uint32_t size;
} u8Image;

#endif /* CORE4_COMMON_DEF_H */
