#ifndef _CHASSIS_APPLICATION_H_
#define _CHASSIS_APPLICATION_H_

#include <stdint.h>

#include "IMU.h"
#include "chassisMecanum.h"
#include "encoder.h"

typedef struct
{
    float yawRateKp;
    float yawRateKi;
    float yawRateKd;
    float yawRateIntegralMax;
    float headingKp;
    float headingRateLimit;
    float yawRateOutputLimit;
} chassisApplicationParamViewStruct;

typedef enum
{
    CHASSIS_YAW_DISABLED = 0u,
    CHASSIS_YAW_RATE,
    CHASSIS_YAW_HEADING
} chassisYawControlModeEnum;

typedef chassisSpeedStruct chassisMotionCommandStruct;

typedef struct
{
    chassisMotionCommandStruct targetCommand;
    wheelSpeedStruct baseWheelSpeed;
    wheelSpeedStruct targetWheelSpeed;
    wheelSpeedStruct feedbackWheelSpeed;
    encoderDataStruct encoderData;
    imuSnapshotStruct imu;
    chassisSpeedStruct actualSpeed;
    float yawCorrection;
    float headingReference;
    float headingError;
    float headingRateTarget;
    uint8_t yawRateEnabled;
    uint8_t yawControlMode;
    uint8_t attitudeHealthy;
    uint8_t attitudeDataFresh;
    uint8_t attitudeFaultActive;
    uint32_t seq;
    uint8_t valid;
} chassisApplicationSnapshotStruct;

uint8_t chassisApplicationInit(void);
uint8_t chassisApplicationApplyParams(const chassisApplicationParamViewStruct *params);
void chassisApplicationApplyYawOutputLimit(float outputLimit);
void chassisApplicationSetMotionCommand(chassisMotionCommandStruct command);
void chassisApplicationApplyWheelTarget(wheelSpeedStruct targetSpeed);
void chassisApplicationApplyReplayWheelTarget(
    wheelSpeedStruct baseTarget,
    wheelSpeedStruct encoderCorrection,
    float wz);
void chassisApplicationStop(void);
void chassisApplicationUpdateFeedback(void);
void chassisApplicationGetSnapshot(chassisApplicationSnapshotStruct *out);
void chassisApplicationApplyCommandWithLimit(
    chassisMotionCommandStruct command,
    float maxLinearSpeedMps,
    float maxYawRateRadps);
void chassisApplicationYawRateTick(void);
void chassisApplicationSetYawRateEnable(uint8_t enable);

#endif
