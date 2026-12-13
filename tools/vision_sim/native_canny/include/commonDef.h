#ifndef COMMON_DEF_H
#define COMMON_DEF_H

#include <stdint.h>

#define range(x, min, max) (((x) < (min)) ? (min) : (((x) > (max)) ? (max) : (x)))
#define unsignRange(x, max) (((x) > (max)) ? (max) : (x))

#define toRad(x) ((x) * 3.14159265358979323846f / 180.0f)
#define toDeg(x) ((x) * 180.0f / 3.14159265358979323846f)

// 二值背景色
#define BLACK 0
// 二值前景色
#define WHITE 255
// 颜色翻转宏
#define cReverse(x) ((x) ? BLACK : WHITE)

#define PI (3.14159265358979323846f)
#define TWO_PI (2.0f * PI)
#define HALF_PI (0.5f * PI)

typedef struct
{
    uint8_t* ptr;

    uint32_t xLen;
    uint32_t yLen;

    uint32_t size;
} u8Image;

typedef struct
{
    uint16_t* ptr;

    uint32_t xLen;
    uint32_t yLen;

    uint32_t size;
} u16Image;

typedef struct
{
    float* ptr;

    uint32_t xLen;
    uint32_t yLen;

    uint32_t size;
} floatKernel;

typedef union
{
    uint8_t data[4];
    float value;
} floatByteUnion;

#endif
