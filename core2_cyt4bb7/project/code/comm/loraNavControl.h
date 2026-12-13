#ifndef _LORA_NAV_CONTROL_H_
#define _LORA_NAV_CONTROL_H_

#include <stdint.h>

#define LORA_NAV_MAX_FRAMES (2000u)

typedef struct
{
    float correctionKp;
    float correctionLimit;
    float errorLimitPulses;
    float loraVMaxMps;
    float loraWzMaxRadps;
} loraNavControlParamViewStruct;

typedef enum
{
    LORA_NAV_IDLE = 0u,
    LORA_NAV_RECORDING,
    LORA_NAV_READY,
    LORA_NAV_REPLAYING,
    LORA_NAV_DONE,
    LORA_NAV_ERROR
} loraNavControlStateEnum;

typedef struct
{
    loraNavControlStateEnum state;
    uint16_t frameCount;
    uint16_t frameIndex;
    int32_t flActualAccum;
    int32_t frActualAccum;
    int32_t blActualAccum;
    int32_t brActualAccum;
    float flError;
    float frError;
    float blError;
    float brError;
    uint32_t seq;
    uint8_t valid;
} loraNavControlSnapshotStruct;

void loraNavControlInit(void);
void loraNavControlApplyParams(const loraNavControlParamViewStruct *params);
void loraNavControlAbortSession(void);
/* standalone：1=模式4 脱机(本地 S3+S4 解锁门控)，0=模式3 联机(飞机到顶 launchGate 门控车驾驶，车禁动直到飞机到顶)。
 * launchGate：模式3 时=core1 下发 RS-485 LAUNCH 位(飞机已发车&&到顶)；模式4 时忽略。 */
void loraNavControlPit500us(uint8_t standalone, uint8_t launchGate);
void loraNavControlWhile(void);
void loraNavControlGetSnapshot(loraNavControlSnapshotStruct *out);

#endif
