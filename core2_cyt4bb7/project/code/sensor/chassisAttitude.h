#ifndef _CHASSIS_ATTITUDE_H_
#define _CHASSIS_ATTITUDE_H_

#include <stdint.h>

typedef struct
{
    float q[4];
    float integral[3];
    float roll;
    float pitch;
    float yaw;
    float yawRate;
    uint8_t valid;
    uint8_t accelCorrectionActive;
} chassisAttitudeStruct;

uint8_t chassisAttitudeInit(chassisAttitudeStruct *attitude,
    float accX, float accY, float accZ);
uint8_t chassisAttitudeUpdate(chassisAttitudeStruct *attitude,
    float gyroXRadps, float gyroYRadps, float gyroZRadps,
    float accX, float accY, float accZ, float dtS);

#endif
