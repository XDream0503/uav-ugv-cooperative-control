#ifndef _IMU_H_
#define _IMU_H_

#include <stdint.h>

/*
 * core0 IMU（imu660ra）装配方向 → 物理姿态映射（机械零点均为 0°）
 *   物理 pitch（前倾正） ← imuData.roll  与  *imuData.gx
 *   物理 roll （左倾正） ← imuData.pitch 与  *imuData.gy
 *   物理 yaw  （CW 为负）← imuData.yaw   与  *imuData.gz
 *
 * Mahony 解算逻辑保持不变，只在使用层（pidFlightController / core0Loop）按上述映射重新绑定。
 *
 * Gyro 双路：
 *   - imuData.gx/gy/gz 指针指向 raw（未滤波）gyro，喂给 Mahony，避免低通带来的相位滞后。
 *   - imuGyroFilteredX/Y/Z 指针指向 1ms 一阶 LPF 滤波后的 gyro，专供角速度内环 PID 使用。
 *     LPF 系数由运行时 flightParams.gyroLpfAlpha 控制，可经 IMUApplyParams() 热重载。
 */
typedef struct
{
    uint32_t seq;
    uint8_t valid;
    uint8_t healthReason;
    uint16_t unchangedMs;
    float q[4];
    float physicalPitch;
    float physicalRoll;
    float yaw;
    float gyroPitchRaw;
    float gyroRollRaw;
    float gyroYawRaw;
    float gyroPitchFiltered;
    float gyroRollFiltered;
    float gyroYawFiltered;
    float accelSensorX;
    float accelSensorY;
    float accelSensorZ;
} imuSnapshotStruct;

#define IMU_HEALTH_OK     (0u)
#define IMU_HEALTH_FROZEN (1u)

/* 一次短临界区返回同拍姿态、角速度和加速度；调用方不再依赖 Mahony/厂商类型。 */
void IMUGetSnapshot(imuSnapshotStruct *out);

uint8_t IMUInit(void);
void IMUApplyParams(void);
void IMUUpdate(void);

#endif  // _IMU_H_
