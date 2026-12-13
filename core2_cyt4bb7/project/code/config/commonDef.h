#ifndef COMMON_DEF_H
#define COMMON_DEF_H

#include <stdint.h>

#define range(x, min, max) (((x) < (min)) ? (min) : (((x) > (max)) ? (max) : (x)))
#define clampSym(x, limit) (range((x), -(limit), (limit))) /* 对称限幅：等价 range(x,-limit,+limit)，limit 须非负 */
#define unsignRange(x, max) (((x) > (max)) ? (max) : (x))
#define absf(x) (((x) < 0.0f) ? -(x) : (x)) /* 浮点绝对值（入参须无副作用，求值两次）*/

#define toRad(x) ((x) * 3.14159265358979323846f / 180.0f)
#define toDeg(x) ((x) * 180.0f / 3.14159265358979323846f)

#define PI (3.14159265358979323846f)
#define TWO_PI (2.0f * PI)
#define HALF_PI (0.5f * PI)

static inline uint8_t floatIsFinite(float v)
{
    return (uint8_t) ((v == v) && ((v - v) == 0.0f));
}

#endif
