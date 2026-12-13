#ifndef COMMON_DEF_H
#define COMMON_DEF_H

#include <stdint.h>

/* coreT3 工作模式: cm_7_0 采集 MT9V03X 原始灰度帧并经 WiFi SPI 上行。 */
#define CORET3_MODE_RAW_IMAGE_STREAM (0)
#define CORET3_MODE                  (CORET3_MODE_RAW_IMAGE_STREAM)

#define range(x, min, max)  (((x) < (min)) ? (min) : (((x) > (max)) ? (max) : (x)))
#define unsignRange(x, max) (((x) > (max)) ? (max) : (x))

#define toRad(x) ((x) * 3.14159265358979323846f / 180.0f)
#define toDeg(x) ((x) * 180.0f / 3.14159265358979323846f)

#define BLACK 0
#define WHITE 255
#define cReverse(x) ((x) ? BLACK : WHITE)

#ifndef PI
#define PI      (3.14159265358979323846f)
#endif
#define TWO_PI  (2.0f * PI)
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

#endif /* COMMON_DEF_H */