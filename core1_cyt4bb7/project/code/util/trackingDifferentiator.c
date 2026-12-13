#include "trackingDifferentiator.h"

#include <stdint.h>
#include <math.h>

/*
 * TD/fhan 实现，忠实移植自 common-algorithm-library LADRC.c 的 fhan +
 * trackingDifferentiatorProcess（去掉 firstFlag 首帧贴输入，Init/Reset 显式锚定 x1）。
 * double 字面量统一改 float 后缀（嵌入式规范）；d<=0 除零守卫（R/N 已由调用方 clamp 到正区间，
 * 此为额外数值安全）。fal/powf 不移植（仅 LADRC ESO 用）。
 */

static int8_t tdSign(float x)
{
    return (x > 0.0f) ? (int8_t) 1 : ((x < 0.0f) ? (int8_t) -1 : (int8_t) 0);
}

static float tdFhan(float x1, float x2, float r, float h)
{
    float d = r * h * h;
    float a0 = h * x2;
    float y = x1 + a0;
    float a1;
    float a2;
    float sy;
    float a;
    float sa;
    if (d <= 0.0f) return 0.0f; /* 除零/负参数守卫：R/N clamp 后 d>0，此处仅兜底 */
    a1 = sqrtf(d * (d + 8.0f * fabsf(y)));
    a2 = a0 + (float) tdSign(y) * (a1 - d) * 0.5f;
    sy = (float) (tdSign(y + d) - tdSign(y - d)) * 0.5f;
    a = (a0 + y) * sy + a2 * (1.0f - sy);
    sa = (float) (tdSign(a + d) - tdSign(a - d)) * 0.5f;
    return -r * (a / d) * sa - r * (float) tdSign(a) * (1.0f - sa);
}

void trackingDifferentiatorInit(trackingDifferentiatorStruct* obj, float r, float h, float n, float value)
{
    if (obj == 0) return;
    obj->r = r;
    obj->h = h;
    obj->h0 = n * h;
    obj->x1 = value;
    obj->x2 = 0.0f;
}

void trackingDifferentiatorSetParams(trackingDifferentiatorStruct* obj, float r, float h, float n)
{
    if (obj == 0) return;
    obj->r = r;
    obj->h = h;
    obj->h0 = n * h;
}

void trackingDifferentiatorReset(trackingDifferentiatorStruct* obj, float value)
{
    if (obj == 0) return;
    obj->x1 = value;
    obj->x2 = 0.0f;
}

float trackingDifferentiatorUpdate(trackingDifferentiatorStruct* obj, float v)
{
    if (obj == 0) return 0.0f;
    obj->x1 = obj->x1 + obj->h * obj->x2;
    obj->x2 = obj->x2 + obj->h * tdFhan(obj->x1 - v, obj->x2, obj->r, obj->h0);
    return obj->x1;
}
