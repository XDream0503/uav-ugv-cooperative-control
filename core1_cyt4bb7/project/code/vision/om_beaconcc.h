#ifndef OM_BEACONCC_H
#define OM_BEACONCC_H

#include <stdint.h>

#include "openMorph.h"

typedef struct
{
    uint8_t thresholdLow;
    uint8_t thresholdHigh;
    uint16_t areaMin;
    uint16_t areaMax;
    uint8_t brightnessMin;
    float eccMax;       /* 0=关闭 */
    float fillMin;      /* 0=关闭 */
    float huMax;        /* 0=关闭 */
    uint16_t huAreaMin; /* 小于该面积的远点只输出 Hu，不按 Hu 拒绝 */
} BEACONCC_CONFIG_STRUCT;

void beaconCcInit(const BEACONCC_CONFIG_STRUCT* config);
void beaconCcSetConfig(const BEACONCC_CONFIG_STRUCT* config);
void beaconCcSetTemplate(const float hu[7], float huMax);
uint16_t beaconCcDetect(const u8Image* graySrc, u8Image* maskDst, BEACON_DETECTOR_STRUCT* obj);

#endif /* OM_BEACONCC_H */
