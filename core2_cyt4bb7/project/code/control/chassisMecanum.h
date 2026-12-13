#ifndef _CHASSIS_MECANUM_H_
#define _CHASSIS_MECANUM_H_

/* 麦轮运动学量纲约定：
 *  - 对外接口（chassisSpeedStruct vx/vy/wz）单位：vx/vy = m/s，wz = rad/s。
 *  - 内部轮速（wheelSpeedStruct fl/fr/bl/br）单位：脉冲/速度环采样周期（pulse per speedSamplePeriodS）。
 *  - 转换系数 wheelLinearToPulse = encoderPulsesPerRev * speedSamplePeriodS / (2*pi*wheelRadius)，
 *    由 chassisMecanumConfigInit 据物理参数算出；wheelPulseToLinear 为其倒数（正解算用）。
 *  逆解算输入 m/s,rad/s → 输出 pulse；正解算输入 pulse → 输出 m/s,rad/s。 */

#include <stdint.h>

typedef struct
{
    float vx;
    float vy;
    float wz;
} chassisSpeedStruct;

typedef struct
{
    float fl;
    float fr;
    float bl;
    float br;
} wheelSpeedStruct;

typedef struct
{
    float wheelRadius;
    float wheelBase;
    float wheelTrack;
    uint32_t encoderPulsesPerRev;
    float speedSamplePeriodS;
    float wheelLinearToPulse;
    float wheelPulseToLinear;
    float maxWheelPulseSpeed;
} chassisMecanumConfigStruct;

void chassisMecanumConfigInit(
    chassisMecanumConfigStruct* config,
    float wheelRadius,
    float wheelBase,
    float wheelTrack,
    uint32_t encoderPulsesPerRev,
    float speedSamplePeriodS,
    float maxWheelLinearSpeedMps);
void chassisMecanumConfigSetMaxLinearSpeed(chassisMecanumConfigStruct* config, float maxWheelLinearSpeedMps);
wheelSpeedStruct chassisMecanumInverse(const chassisMecanumConfigStruct* config, chassisSpeedStruct speed);
chassisSpeedStruct chassisMecanumForward(const chassisMecanumConfigStruct* config, wheelSpeedStruct speed);
wheelSpeedStruct chassisMecanumNormalize(wheelSpeedStruct speed, float maxValue);

#endif
