#include "IMU.h"

#include "zf_driver_delay.h"
#include "zf_common_interrupt.h"
#include "zf_device_imu660ra.h"

#include "commonDef.h"
#include "lowPassFilter.h"
#include "flightParams.h"
#include "mahony.h"

/* imu660ra: ±8G / ±2000DPS 默认配置（与驱动 IMU660RA_*_SAMPLE_DEFAULT 保持一致）
 * 加速度满量程 ±8g → 32768 LSB / 8g → 4096 LSB/g → 1g = 9.81 m/s^2
 *   增益 = 9.81 / 4096 ≈ 0.002395 m/s^2 / LSB
 * 陀螺仪满量程 ±2000DPS → 32768 LSB / 2000 → 16.384 LSB/(°/s)
 *   增益 = (1/16.384) * π/180 rad/s/LSB
 */
#define IMU660RA_ACC_GAIN_MPS2   (9.81f / 4096.0f)
#define IMU660RA_GYRO_GAIN_RADPS ((1.0f / 16.384f) * (PI / 180.0f))

#define IMUOffectCount   (2000)
#define IMUOffectDelayMs (2u)
#define IMU_FREEZE_TIMEOUT_MS       (100u)
#define IMU_FREEZE_RECOVERY_SAMPLES (20u)

typedef struct
{
    volatile _6IMUDATA data;
    volatile uint32_t snapshotSeq;
    volatile uint8_t snapshotValid;
    volatile uint8_t healthReason;
    volatile uint16_t unchangedMs;
    uint8_t recoverySamples;
    uint8_t rawPrimed;
    int16_t lastRaw[6];
    int16_t gyroXOffset;
    int16_t gyroYOffset;
    int16_t gyroZOffset;
    float gyroXRaw;
    float gyroYRaw;
    float gyroZRaw;
    volatile float gyroXFiltered;
    volatile float gyroYFiltered;
    volatile float gyroZFiltered;
    float accX;
    float accY;
    float accZ;
    LowPassFilterData gyroLpfX;
    LowPassFilterData gyroLpfY;
    LowPassFilterData gyroLpfZ;
} imuContextStruct;

static imuContextStruct imuContext;

#define imuData          imuContext.data
#define imuSnapshotSeq   imuContext.snapshotSeq
#define imuSnapshotValid imuContext.snapshotValid
#define imuHealthReason  imuContext.healthReason
#define imuUnchangedMs   imuContext.unchangedMs
#define gyroXOffset      imuContext.gyroXOffset
#define gyroYOffset      imuContext.gyroYOffset
#define gyroZOffset      imuContext.gyroZOffset
#define gyroXRaw         imuContext.gyroXRaw
#define gyroYRaw         imuContext.gyroYRaw
#define gyroZRaw         imuContext.gyroZRaw
#define gyroXFiltered    imuContext.gyroXFiltered
#define gyroYFiltered    imuContext.gyroYFiltered
#define gyroZFiltered    imuContext.gyroZFiltered
#define accX             imuContext.accX
#define accY             imuContext.accY
#define accZ             imuContext.accZ
#define gyroLpfX         imuContext.gyroLpfX
#define gyroLpfY         imuContext.gyroLpfY
#define gyroLpfZ         imuContext.gyroLpfZ

static void getOffset(void);

uint8_t IMUInit(void)
{
    uint8_t imuInitState = imu660ra_init();
    flightParamsStruct params;

    imuSnapshotValid = 0u;
    imuHealthReason = IMU_HEALTH_OK;
    imuUnchangedMs = 0u;
    imuContext.recoverySamples = 0u;
    imuContext.rawPrimed = 0u;
    imuSnapshotSeq = 0u;
    if (imuInitState) return imuInitState;

    getOffset();

    flightParamsGetActive(&params);
    lowPassFilterInit(&gyroLpfX, params.gyroLpfAlpha);
    lowPassFilterInit(&gyroLpfY, params.gyroLpfAlpha);
    lowPassFilterInit(&gyroLpfZ, params.gyroLpfAlpha);

    mahony6Init((_6IMUDATA *) &imuData, &gyroXRaw, &gyroYRaw, &gyroZRaw, &accX, &accY, &accZ);
    imuSnapshotValid = 1u;

    return imuInitState;
}

void IMUApplyParams(void)
{
    flightParamsStruct params;
    flightParamsGetActive(&params);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    gyroLpfX.alpha = params.gyroLpfAlpha;
    gyroLpfY.alpha = params.gyroLpfAlpha;
    gyroLpfZ.alpha = params.gyroLpfAlpha;
    __set_PRIMASK(primask);
}

inline void IMUUpdate(void)
{
    uint8_t changed;
    imu660ra_get_gyro();
    imu660ra_get_acc();

    changed = (uint8_t)((imuContext.rawPrimed == 0u) ||
        (imu660ra_gyro_x != imuContext.lastRaw[0]) ||
        (imu660ra_gyro_y != imuContext.lastRaw[1]) ||
        (imu660ra_gyro_z != imuContext.lastRaw[2]) ||
        (imu660ra_acc_x != imuContext.lastRaw[3]) ||
        (imu660ra_acc_y != imuContext.lastRaw[4]) ||
        (imu660ra_acc_z != imuContext.lastRaw[5]));
    if (changed != 0u)
    {
        imuContext.lastRaw[0] = imu660ra_gyro_x;
        imuContext.lastRaw[1] = imu660ra_gyro_y;
        imuContext.lastRaw[2] = imu660ra_gyro_z;
        imuContext.lastRaw[3] = imu660ra_acc_x;
        imuContext.lastRaw[4] = imu660ra_acc_y;
        imuContext.lastRaw[5] = imu660ra_acc_z;
        imuContext.rawPrimed = 1u;
        imuUnchangedMs = 0u;
        if (imuHealthReason == IMU_HEALTH_FROZEN)
        {
            if (imuContext.recoverySamples < IMU_FREEZE_RECOVERY_SAMPLES)
                imuContext.recoverySamples++;
            if (imuContext.recoverySamples >= IMU_FREEZE_RECOVERY_SAMPLES)
            {
                imuHealthReason = IMU_HEALTH_OK;
                imuSnapshotValid = 1u;
                imuContext.recoverySamples = 0u;
            }
        }
    }
    else
    {
        if (imuUnchangedMs < IMU_FREEZE_TIMEOUT_MS) imuUnchangedMs++;
        if (imuUnchangedMs >= IMU_FREEZE_TIMEOUT_MS)
        {
            imuHealthReason = IMU_HEALTH_FROZEN;
            imuSnapshotValid = 0u;
            imuContext.recoverySamples = 0u;
        }
    }

    gyroXRaw = (float) (imu660ra_gyro_x - gyroXOffset) * IMU660RA_GYRO_GAIN_RADPS;
    gyroYRaw = (float) (imu660ra_gyro_y - gyroYOffset) * IMU660RA_GYRO_GAIN_RADPS;
    gyroZRaw = (float) (imu660ra_gyro_z - gyroZOffset) * IMU660RA_GYRO_GAIN_RADPS;

    lowPassFilter(&gyroLpfX, gyroXRaw);
    lowPassFilter(&gyroLpfY, gyroYRaw);
    lowPassFilter(&gyroLpfZ, gyroZRaw);

    gyroXFiltered = gyroLpfX.filteredValue;
    gyroYFiltered = gyroLpfY.filteredValue;
    gyroZFiltered = gyroLpfZ.filteredValue;

    accX = (float) imu660ra_acc_x * IMU660RA_ACC_GAIN_MPS2;
    accY = (float) imu660ra_acc_y * IMU660RA_ACC_GAIN_MPS2;
    accZ = (float) imu660ra_acc_z * IMU660RA_ACC_GAIN_MPS2;

    mahony6Update((_6IMUDATA *) &imuData);
    imuSnapshotSeq++;
}

void IMUGetSnapshot(imuSnapshotStruct *out)
{
    uint32_t primask;
    uint8_t i;
    if (out == 0) return;

    primask = __get_PRIMASK();
    __disable_irq();
    out->seq = imuSnapshotSeq;
    out->valid = imuSnapshotValid;
    out->healthReason = imuHealthReason;
    out->unchangedMs = imuUnchangedMs;
    for (i = 0u; i < 4u; i++) out->q[i] = imuData.q[i];
    out->physicalPitch = imuData.roll;
    out->physicalRoll = imuData.pitch;
    out->yaw = imuData.yaw;
    out->gyroPitchRaw = gyroXRaw;
    out->gyroRollRaw = gyroYRaw;
    out->gyroYawRaw = gyroZRaw;
    out->gyroPitchFiltered = gyroXFiltered;
    out->gyroRollFiltered = gyroYFiltered;
    out->gyroYawFiltered = gyroZFiltered;
    out->accelSensorX = accX;
    out->accelSensorY = accY;
    out->accelSensorZ = accZ;
    __set_PRIMASK(primask);
}

static void getOffset(void)
{
    system_delay_ms(500u);

    int xTemp = 0, yTemp = 0, zTemp = 0;

    for (uint16_t i = 0; i < IMUOffectCount; i++)
    {
        imu660ra_get_gyro();

        xTemp += (int) imu660ra_gyro_x;
        yTemp += (int) imu660ra_gyro_y;
        zTemp += (int) imu660ra_gyro_z;

        system_delay_ms(IMUOffectDelayMs);
    }

    gyroXOffset = (int16_t) (xTemp / IMUOffectCount);
    gyroYOffset = (int16_t) (yTemp / IMUOffectCount);
    gyroZOffset = (int16_t) (zTemp / IMUOffectCount);
}
