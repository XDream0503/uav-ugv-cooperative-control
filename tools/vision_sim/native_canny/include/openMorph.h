#ifndef OPEN_MORPH_H
#define OPEN_MORPH_H

#include <stdint.h>

#include "commonDef.h"

void cannyInit(const u8Image* src, float sigma, uint32_t startX, uint32_t startY, uint32_t endX, uint32_t endY, uint16_t thresholdLow, uint16_t thresholdHigh);
void cannySetThreshold(uint16_t thresholdLow, uint16_t thresholdHigh);
void cannyEdgeDetection(const u8Image* src, u8Image* dstGaussBlur, u8Image* dst);

#endif  // OPEN_MORPH_H
