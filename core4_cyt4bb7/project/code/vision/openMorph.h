/*
 * Core4 openMorph 子集：保留 Core1 生产版 Canny 与两套信标检测所需 ABI。
 * Core4 不移植 image.c、形态学、Two-Pass 与轮廓跟踪，避免重复相机 owner 和无消费者代码。
 */
#ifndef OPENMORPH_H
#define OPENMORPH_H

#include <stdint.h>

#include "commonDef.h"
#include "openMorph_config.h"

void gaussianInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY,
                  uint32_t endX, uint32_t endY);
void cannyInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY,
               uint32_t endX, uint32_t endY, uint16_t thresholdLow, uint16_t thresholdHigh);
void cannySetThreshold(uint16_t thresholdLow, uint16_t thresholdHigh);
void cannyEdgeDetection(const u8Image* src, u8Image* dstGaussBlur, u8Image* dst);

typedef struct
{
    uint16_t centerX;
    uint16_t centerY;
    uint16_t contourSize;
    uint8_t brightness;
} BEACON_DATA_STRUCT;

typedef struct
{
    BEACON_DATA_STRUCT beaconData[OM_MAX_OBJECTS];
    uint8_t beaconCount;
} BEACON_DETECTOR_STRUCT;

void beaconDetectInit(uint16_t sizeMin, uint16_t sizeMax, float eccMax,
                      uint8_t brightnessMin, uint16_t maxEndpoints);
uint16_t beaconDetect(const u8Image* edgeSrc, const u8Image* graySrc,
                      BEACON_DETECTOR_STRUCT* obj);

#endif /* OPENMORPH_H */
