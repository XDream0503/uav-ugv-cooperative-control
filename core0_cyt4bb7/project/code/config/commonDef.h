#ifndef COMMON_DEF_H
#define COMMON_DEF_H

#include <stdint.h>

/*
 * 跨模块公共定义：纯常量 / 数学工具 / 图像类型。
 * 本文件不含编译期硬件选择器（在 boardConfig.h，需要者直接包含）、也不含运行时可调参数
 * （在 configFlightControlDefaults.h / flightParams.h）。这里全是无副作用、可安全包含的常量与工具。
 */

/* ============================================================
 * 1. 数学宏（钳位 / 角度换算 / 圆周率）
 * ============================================================ */
#define range(x, min, max)  (((x) < (min)) ? (min) : (((x) > (max)) ? (max) : (x)))
#define unsignRange(x, max) (((x) > (max)) ? (max) : (x))

#define toRad(x) ((x) * 3.14159265358979323846f / 180.0f) /* 储备：当前无消费者，与在用的 toDeg 对称保留 */
#define toDeg(x) ((x) * 180.0f / 3.14159265358979323846f)

/* PI 可能已由 CMSIS DSP 的 arm_math.h 定义（值在 float 精度下等价），
 * 用 #ifndef 守卫避免 Pa181 宏重定义警告 */
#ifndef PI
#define PI      (3.14159265358979323846f)
#endif
#define TWO_PI  (2.0f * PI)
#define HALF_PI (0.5f * PI)

/* ============================================================
 * 2. 二值图像颜色
 * ============================================================ */
#define BLACK 0          /* 二值背景色 */
#define WHITE 255        /* 二值前景色 */
#define cReverse(x) ((x) ? BLACK : WHITE) /* 颜色翻转 */

/* ============================================================
 * 3. 跨模块 inline 工具（钳位 / 角度归一化）
 * ============================================================ */
static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline uint8_t floatIsFinite(float v)
{
    return (uint8_t) ((v == v) && ((v - v) == 0.0f));
}

static inline float wrapToPi(float a)
{
    while (a > PI)  a -= TWO_PI;
    while (a < -PI) a += TWO_PI;
    return a;
}

/* ============================================================
 * 4. 通用图像 typedef
 *   u8Image 为视觉管线主力类型。
 * ============================================================ */
typedef struct
{
    uint8_t* ptr;

    uint32_t xLen;
    uint32_t yLen;

    uint32_t size;
} u8Image;

#endif
