#ifndef OM_BINARYCC_H
#define OM_BINARYCC_H

#include <stdint.h>

#include "openMorph.h"

typedef struct
{
    uint8_t thresholdLow;
    uint8_t thresholdHigh;
    uint16_t areaMin;
    uint16_t areaMax;
    uint8_t brightnessMin;
    float eccMax;
    float fillMin;
    float huMax;
    uint8_t orientationBrightMin;
    uint8_t orientationBorderMargin;
    float orientationConfidenceMin;
    uint8_t orientationHoldFrames;
    uint16_t referenceCenterX;
    uint16_t referenceCenterY;
} BINARYCC_CONFIG_STRUCT;

void binaryCcInit(const BINARYCC_CONFIG_STRUCT* config);
void binaryCcSetConfig(const BINARYCC_CONFIG_STRUCT* config);
void binaryCcSetTemplate(const float hu[7], float huMax);
uint16_t binaryCcDetect(const u8Image* graySrc, u8Image* maskDst, float sampleDtS, CONTOUR_DETECTOR_STRUCT* obj);
uint8_t binaryCcExtractHuMoments(const CONTOUR_DETECTOR_STRUCT* obj, uint8_t contourIndex, float huOut[7]);
#endif /* OM_BINARYCC_H */
