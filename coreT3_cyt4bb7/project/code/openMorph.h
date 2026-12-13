/*
 * openMorph.h - 图像处理 头文件
 *
 *  Created: 20250804
 *  Author: XDream
 *
 *  模块组成:
 *    [1] 形态学运算        —— 腐蚀 / 膨胀 / 开运算 / 闭运算
 *    [2] 二值化            —— 单阈值 / 双阈值 / RGB565
 *    [3] 连通域处理        —— 四连通 / 八连通 Two-Pass
 *    [4] 高斯模糊与Canny   —— 3x3定点高斯核 / 逐行流水线边缘检测
 *    [5] 轮廓提取          —— 8邻域BFS闭合轮廓检测与几何特征
 *    [6] 信标检测          —— Canny+BFS的目标点亮信标检测
 */
#ifndef OPENMORPH_H
#define OPENMORPH_H

// ============================================================================
//  包含文件
// ============================================================================

#include <stdint.h>

#include "commonDef.h"
#include "openMorph_config.h"
#include "lowPassFilter.h"

// ============================================================================
//  [1] 形态学运算
// ============================================================================

// ---- 函数声明 ----

void morphInit(uint8_t background);

void morphErode(const u8Image* src, const u8Image* kernel, u8Image* dst);
void morphDilate(const u8Image* src, const u8Image* kernel, u8Image* dst);
void morphOpen(const u8Image* src, const u8Image* kernel, u8Image* dst);
void morphClose(const u8Image* src, const u8Image* kernel, u8Image* dst);

// ============================================================================
//  [2] 二值化
// ============================================================================

// ---- 函数声明 ----

void toBinaryInit(uint8_t threshold);
void toBinaryDoubleThresholdInit(uint8_t thresholdUp, uint8_t thresholdDown);
void rgb565toBinaryInit(uint8_t background, uint8_t r_min, uint8_t r_max, uint8_t g_min, uint8_t g_max, uint8_t b_min, uint8_t b_max);

void toBinary(const u8Image* src, u8Image* dst);
void toBinaryDoubleThreshold(const u8Image* src, u8Image* dst);
void rgb565toBinary(const u8Image* src, u8Image* dst);

// ============================================================================
//  [3] 连通域处理
// ============================================================================

// ---- typedef ----

// 单个信标区域数据
typedef struct
{
    uint32_t beaX;     // 质心 X (累加和平均)
    uint32_t beaY;     // 质心 Y (累加和平均)
    uint16_t beaArea;  // 区域像素数
} SBEA;

// 连通域检测器数据
typedef struct
{
    uint16_t beaCount;                   // 有效区域数量
    uint8_t lastFrameBeaExist;           // 上帧是否存在
    uint32_t lastFrameSelectedBeaXY[2];  // 上帧选中区域质心
    uint16_t selectedIndex;              // 当前选中区域索引
    SBEA sbea[OM_MAX_OBJECTS];           // 区域缓存
} BEAINF;

// ---- 函数声明 ----

void twoPassConnectedAreaInit(uint8_t background, u8Image* src, u8Image* sho, float areaMinLow, float areaMaxLow, float areaMinHigh, float areaMaxHigh, float leftDeadZone, float rightDeadZone, float topDeadZone, float bottomDeadZone);

// 处理四连通区域
void twoPassFourConnectedAreaProcess(BEAINF* obj);

// 处理八连通区域
void twoPassEightConnectedAreaProcess(BEAINF* obj);

// ============================================================================
//  [4] 高斯模糊与Canny边缘检测
// ============================================================================

// ---- 函数声明 ----

void gaussianInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY);
void gaussianBlur(const u8Image* src, u8Image* dst);
void cannyInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY, uint16_t thresholdLow, uint16_t thresholdHigh);
void cannySetThreshold(uint16_t thresholdLow, uint16_t thresholdHigh);
void cannyEdgeDetection(const u8Image* src, u8Image* dstGaussBlur, u8Image* dst);

// ============================================================================
//  [5] 轮廓提取
// ============================================================================

// ---- typedef ----

// 单个轮廓数据
typedef struct
{
    uint16_t centerX;      // 质心 X
    uint16_t centerY;      // 质心 Y
    uint16_t contourSize;  // 全部像素数
    float huDistance;      /* Hu 距离: 0 = 未参与 Hu (未进 Top-K); >0 = 实际匹配距离 */
} CONTOUR_DATA_STRUCT;

// 跟踪状态枚举
#define OM_TRACK_SEARCHING    (0u)
#define OM_TRACK_ACQUIRING    (1u)
#define OM_TRACK_LOCKED       (2u)
#define OM_TRACK_LOST_HOLDING (3u)

// 轮廓检测器数据
typedef struct
{
    CONTOUR_DATA_STRUCT contourData[OM_MAX_OBJECTS];  // 轮廓数据缓存

    uint8_t selectedIndex;  // 当前选中轮廓索引
    uint8_t contourCount;   // 有效闭合轮廓数量
    uint8_t targetLost;     // 1=目标丢失(无候选或Hu距离超阈值), 0=锁定中
    float orientation;      // 选中轮廓的几何朝向 (弧度, -PI ~ PI)

    /* 跨帧状态保持 */
    uint16_t lastValidCenterX;
    uint16_t lastValidCenterY;
    float lastValidOrientation;
    float lastValidHuDistance;
    uint16_t lastValidSize;
    uint8_t lostFrameCount;
    uint8_t lockFrameCount;
    uint8_t trackingState;
    float m3Confidence;              // 三阶矩定向置信度 (用于朝向鲁棒性)
    LowPassFilterData orientFilter;  // 朝向低通 (角度域, 系数 OM_ORIENTATION_ALPHA)
    LowPassFilterData centerXFilter; // 位置 X 低通 (系数 OM_POSITION_ALPHA)
    LowPassFilterData centerYFilter; // 位置 Y 低通 (系数 OM_POSITION_ALPHA)
} CONTOUR_DETECTOR_STRUCT;

// ---- 函数声明 ----

void contourDetectInit(uint16_t sizeMin, uint16_t sizeMax, uint8_t centroidFeature, uint16_t visionCenterX, uint16_t visionCenterY, uint16_t roiRadius, uint16_t earlyStopRadius, uint8_t brightnessMax);

// 运行时更新尺寸过滤范围 (标定后收紧)
void contourDetectSetSizeRange(uint16_t sizeMin, uint16_t sizeMax);

// 设置目标形状Hu矩模板
// shapeWeight: 0=纯距离选择, >0=Hu距离+距离微调权重, 建议0.15
// huLostThreshold: 选中轮廓Hu距离超阈值则置targetLost=1, 建议20.0
// huMoments: 可传NULL以禁用Hu模板(此时退化为纯距离逻辑)
void contourDetectSetTemplate(const float* huMoments, float shapeWeight, float huLostThreshold);

// 检测: src=Canny边缘图, graySrc=灰度原图 (用于亮度筛除), 返回检测到的闭合轮廓数量
// brightnessMax=255时跳过亮度筛除
uint16_t contourDetect(const u8Image* src, const u8Image* graySrc, CONTOUR_DETECTOR_STRUCT* obj);

// 从最近一次 contourDetect() 结果中提取指定轮廓的 7 维 Hu 矩
// 返回 1=成功, 0=索引越界或无数据（必须在同一帧 contourDetect 之后调用）
uint8_t contourExtractHuMoments(const CONTOUR_DETECTOR_STRUCT* obj, uint8_t contourIndex, float huOut[7]);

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
