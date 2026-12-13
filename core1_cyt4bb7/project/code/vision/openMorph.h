/*
 * openMorph.h - 图像处理 头文件
 *
 *  Created: 20250804
 *  Author: XDream
 *
 *  活跃模块: 高斯/Canny、legacy 信标与 BinaryCC 信标检测。
 */
#ifndef OPENMORPH_H
#define OPENMORPH_H

// ============================================================================
//  包含文件
// ============================================================================

#include <stdint.h>

#include "commonDef.h"
#include "openMorph_config.h"
// ============================================================================
//  [4] 高斯模糊与Canny边缘检测
// ============================================================================

// ---- 函数声明 ----

void gaussianInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY);
void cannyInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY, uint16_t thresholdLow, uint16_t thresholdHigh);
void cannySetThreshold(uint16_t thresholdLow, uint16_t thresholdHigh);
void cannyEdgeDetection(const u8Image* src, u8Image* dstGaussBlur, u8Image* dst);

// ============================================================================
//  [6] 信标检测 (Beacon Detection)
// ============================================================================

// ---- typedef ----

// 单个信标数据
typedef struct
{
    uint16_t centerX;      // 质心 X
    uint16_t centerY;      // 质心 Y
    uint16_t contourSize;  // 轮廓像素数
    uint8_t brightness;    // 质心区域亮度 (用于排查)
} BEACON_DATA_STRUCT;

// 信标检测器数据
typedef struct
{
    BEACON_DATA_STRUCT beaconData[OM_MAX_OBJECTS];  // 信标数据缓存
    uint8_t beaconCount;                            // 有效信标数量
} BEACON_DETECTOR_STRUCT;

// ---- 函数声明 ----

// eccMax: 偏心率上限 (>=1.0, 1.0=理想圆, 3.0=允许中等椭圆)
// brightnessMin: 信标内部亮度下限 (0~255, 建议大于120才视为发光体)
// maxEndpoints: 允许最大端点数 (信标边缘可有断口, 建议6~10)
void beaconDetectInit(uint16_t sizeMin, uint16_t sizeMax, float eccMax, uint8_t brightnessMin, uint16_t maxEndpoints);

// 检测: edgeSrc=Canny边缘图, graySrc=灰度原图 (亮度采样)
// 返回检测到的信标数量 (结果存入 obj->beaconData)
uint16_t beaconDetect(const u8Image* edgeSrc, const u8Image* graySrc, BEACON_DETECTOR_STRUCT* obj);

#endif  // OPENMORPH_H
