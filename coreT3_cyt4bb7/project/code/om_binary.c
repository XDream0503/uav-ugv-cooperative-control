/*
 * om_binary.c - [2] 二值化
 *
 * 单阈值 / 双阈值 / RGB565 二值化
 */

#include "om_internal.h"

// ---- typedef ----

typedef struct
{
    uint8_t threshold;
    uint8_t thresholdUp;
    uint8_t thresholdDown;
    uint8_t background;
    uint8_t r_min, r_max;
    uint8_t g_min, g_max;
    uint8_t b_min, b_max;
} binaryConfigStruct;

// ---- 内部变量 ----

static binaryConfigStruct binaryConfig;

// ---- 外部函数实现 ----

void toBinaryInit(uint8_t threshold)
{
    binaryConfig.threshold = threshold;
}

void toBinaryDoubleThresholdInit(uint8_t thresholdUp, uint8_t thresholdDown)
{
    binaryConfig.thresholdUp = thresholdUp;
    binaryConfig.thresholdDown = thresholdDown;
}

void rgb565toBinaryInit(uint8_t background, uint8_t r_min, uint8_t r_max, uint8_t g_min, uint8_t g_max, uint8_t b_min, uint8_t b_max)
{
    binaryConfig.background = background;
    binaryConfig.r_min = r_min;
    binaryConfig.r_max = r_max;
    binaryConfig.g_min = g_min;
    binaryConfig.g_max = g_max;
    binaryConfig.b_min = b_min;
    binaryConfig.b_max = b_max;
}

inline void toBinary(const u8Image* src, u8Image* dst)
{
    for (uint16_t i = 0; i < src->xLen * src->yLen; i++) dst->ptr[i] = (src->ptr[i] > binaryConfig.threshold) ? WHITE : BLACK;
}

inline void toBinaryDoubleThreshold(const u8Image* src, u8Image* dst)
{
    for (uint16_t i = 0; i < src->xLen * src->yLen; i++) dst->ptr[i] = ((src->ptr[i] < binaryConfig.thresholdDown) ? BLACK : ((src->ptr[i] <= binaryConfig.thresholdUp) ? WHITE : BLACK));
}

inline void rgb565toBinary(const u8Image* src, u8Image* dst)
{
    // 注意: src->ptr 按小端存储 RGB565, 每像素2字节
    // src->xLen/yLen 为像素维度, 迭代像素总数
    for (uint32_t i = 0; i < src->xLen * src->yLen; i++)
    {
        uint16_t pixel = (uint16_t) src->ptr[i * 2u] | ((uint16_t) src->ptr[i * 2u + 1u] << 8);

        // 从RGB565格式中提取RGB分量
        uint8_t r = (pixel >> 11) << 3;          // 红色分量 (5位 -> 8位)
        uint8_t g = ((pixel >> 5) & 0x3F) << 2;  // 绿色分量 (6位 -> 8位)
        uint8_t b = (pixel & 0x1F) << 3;         // 蓝色分量 (5位 -> 8位)

        // 根据范围判断是否为前景
        dst->ptr[i] = (r >= binaryConfig.r_min && r <= binaryConfig.r_max && g >= binaryConfig.g_min && g <= binaryConfig.g_max && b >= binaryConfig.b_min && b <= binaryConfig.b_max) ? cReverse(binaryConfig.background) : binaryConfig.background;
    }
}
