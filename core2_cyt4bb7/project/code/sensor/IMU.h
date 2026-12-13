#ifndef _IMU_H_
#define _IMU_H_

#include <stdint.h>

typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
    float roll;
    float pitch;
    float yawRate;
    float yawAngle;
    int16_t gyroX;
    int16_t gyroY;
    int16_t gyroZ;
    int16_t accX;
    int16_t accY;
    int16_t accZ;
    uint32_t seq;
    uint32_t faultSeq;
    uint8_t fresh;
    uint8_t healthy;
    uint8_t valid;
    uint8_t accelCorrectionActive;
} imuSnapshotStruct;

uint8_t IMUInit(void);
void IMUUpdate(void);
void IMUProcess(void);
uint8_t IMUTryGetSnapshot(imuSnapshotStruct *out);

#endif
