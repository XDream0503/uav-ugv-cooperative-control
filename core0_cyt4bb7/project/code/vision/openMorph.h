/*
 * openMorph.h - 图像处理 头文件
 *
 *  Created: 20250804
 *  Author: XDream
 *
 *  活跃模块: 高斯/Canny 与绿色灯板轮廓提取。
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
//  [4] 高斯模糊与Canny边缘检测
// ============================================================================

// ---- 函数声明 ----

void gaussianInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY);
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

// 朝向跳变保护态 (逻辑同 ToF 定高跳变保护)
#define OM_ORIENT_NORMAL    (0u)
#define OM_ORIENT_SUSPENDED (1u)

// 轮廓检测器数据
typedef struct
{
    CONTOUR_DATA_STRUCT contourData[OM_MAX_OBJECTS];  // 轮廓数据缓存

    uint8_t selectedIndex;  // 当前选中轮廓索引
    uint8_t contourCount;   // 有效闭合轮廓数量
    uint8_t targetLost;     // 1=目标丢失(无候选/Hu超阈值/触边), 0=目标本体有效
    float orientation;      // 选中轮廓的几何朝向 (弧度, -PI ~ PI)
    float orientationConfidence;  // 选中轮廓本帧朝向置信度 (0~1, 低置信只拒绝朝向更新, 不代表目标丢失)

    /* 跨帧状态保持 */
    uint16_t lastValidCenterX;
    uint16_t lastValidCenterY;
    float lastValidOrientation;
    uint16_t lastValidSize;
    uint8_t lostFrameCount;
    uint8_t lockFrameCount;
    uint8_t trackingState;
    uint8_t orientProtectState;         // OM_ORIENT_NORMAL / OM_ORIENT_SUSPENDED
    uint8_t orientSpikeFrameCount;      // SUSPENDED 态累计帧数 (达确认帧数后接受新朝向)
    uint8_t orientBaselineValid;        // 已有可用于跳变保护/低通输出的可信朝向基线
    uint8_t orientAcquireFrameCount;    // 无基线时连续接受朝向样本计数
    uint8_t orientRejectFrameCount;     // 连续拒绝/丢失朝向样本计数
    LowPassFilterData orientFilter;     // 朝向低通 (角度域, 系数 OM_ORIENTATION_ALPHA)
    LowPassFilterData centerXFilter;    // 发布质心 X 状态 (OM_POSITION_ALPHA=1.0 默认不过滤)
    LowPassFilterData centerYFilter;    // 发布质心 Y 状态 (OM_POSITION_ALPHA=1.0 默认不过滤)
    LowPassFilterData velocityXFilter;  // 原始质心 X 差分速度低通 (px/s)
    LowPassFilterData velocityYFilter;  // 原始质心 Y 差分速度低通 (px/s)
    float lastRawCenterX;               // 上一个有效原始质心 X
    float lastRawCenterY;               // 上一个有效原始质心 Y
    uint8_t velocityPrimed;             // 速度差分基线已建立
} CONTOUR_DETECTOR_STRUCT;

// ---- 函数声明 ----

void contourDetectInit(uint16_t sizeMin, uint16_t sizeMax, uint8_t centroidFeature, uint16_t visionCenterX, uint16_t visionCenterY, uint16_t roiRadius, uint16_t earlyStopRadius, uint8_t brightnessMax);

// 运行时更新尺寸过滤范围 (标定后收紧)
void contourDetectSetSizeRange(uint16_t sizeMin, uint16_t sizeMax);

// 运行时更新质心亮度过滤上限 (255=关闭过滤)
void contourDetectSetBrightnessMax(uint8_t brightnessMax);

/* 朝向跳变保护参数由 contour owner 私有持有，仅通过本命令热重载。 */
void contourDetectSetOrientProtect(float jumpMax, float recoverRad, uint8_t confirmFrames);
uint8_t contourDetectOrientationJumpAllowed(float deltaRad);

// 设置目标形状Hu矩模板
// huLostThreshold: 选中轮廓Hu距离超阈值则置targetLost=1, 建议20.0
// huMoments: 可传NULL以禁用Hu模板(此时退化为纯距离逻辑)
void contourDetectSetTemplate(const float* huMoments, float huLostThreshold);

// 检测: src=Canny边缘图, graySrc=灰度原图 (用于亮度筛除), sampleDtS=相邻处理帧实测间隔
// brightnessMax=255时跳过亮度筛除；返回检测到的闭合轮廓数量
uint16_t contourDetect(const u8Image* src, const u8Image* graySrc, float sampleDtS, CONTOUR_DETECTOR_STRUCT* obj);

// 从最近一次 contourDetect() 结果中提取指定轮廓的 7 维 Hu 矩
// 返回 1=成功, 0=索引越界或无数据（必须在同一帧 contourDetect 之后调用）
uint8_t contourExtractHuMoments(const CONTOUR_DETECTOR_STRUCT* obj, uint8_t contourIndex, float huOut[7]);

#endif  // OPENMORPH_H
