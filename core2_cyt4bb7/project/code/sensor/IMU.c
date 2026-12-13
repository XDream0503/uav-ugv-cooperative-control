#include "IMU.h"

#include "zf_device_imu660rb.h"
#include "zf_common_interrupt.h"
#include "zf_driver_delay.h"

#include "chassisAttitude.h"
#include "commonDef.h"
#include "configChassisPhysical.h"

typedef struct
{
    imuSnapshotStruct snapshot;
    chassisAttitudeStruct attitude;
    int16_t gyroOffset[3];
    uint8_t attitudeFaultReported;
} imuContextStruct;

typedef struct
{
    int16_t gyroX;
    int16_t gyroY;
    int16_t gyroZ;
    int16_t accX;
    int16_t accY;
    int16_t accZ;
} imuRawSampleStruct;

/* 1ms采样下保留63ms前台阻塞裕量；满队列仍fail-closed并要求新运动授权。 */
#define IMU_SAMPLE_QUEUE_SIZE (64u)

static imuContextStruct imuContext = {0};
static volatile imuSnapshotStruct imuPublished = {0};
static volatile uint32_t imuPublishGeneration = 0u;
static imuRawSampleStruct imuSampleQueue[IMU_SAMPLE_QUEUE_SIZE];
static volatile uint8_t imuSampleWriteIndex = 0u;
static volatile uint8_t imuSampleReadIndex = 0u;
static volatile uint8_t imuSampleOverflow = 0u;

static void getOffsets(void);
static int16_t imuMapGyroX(void);
static int16_t imuMapGyroY(void);
static int16_t imuMapGyroZ(void);
static int16_t imuMapAccX(void);
static int16_t imuMapAccY(void);
static int16_t imuMapAccZ(void);
static void imuPublish(void);

uint8_t IMUInit(void)
{
    float accX;
    float accY;
    float accZ;
    uint8_t imuInitState = imu660rb_init();

    if (imuInitState != 0u) return imuInitState;
    getOffsets();
    imu660rb_get_acc();
    imuContext.snapshot.accX = imuMapAccX();
    imuContext.snapshot.accY = imuMapAccY();
    imuContext.snapshot.accZ = imuMapAccZ();
    accX = imu660rb_acc_transition(imuContext.snapshot.accX);
    accY = imu660rb_acc_transition(imuContext.snapshot.accY);
    accZ = imu660rb_acc_transition(imuContext.snapshot.accZ);
    if (chassisAttitudeInit(&imuContext.attitude, accX, accY, accZ) == 0u)
    {
        imuContext.snapshot.valid = 0u;
        imuPublish();
        return 1u;
    }
    imuContext.snapshot.valid = 1u;
    imuContext.snapshot.fresh = 1u;
    imuContext.snapshot.healthy = 1u;
    imuContext.snapshot.accelCorrectionActive = 1u;
    imuContext.snapshot.q0 = imuContext.attitude.q[0];
    imuContext.snapshot.q1 = imuContext.attitude.q[1];
    imuContext.snapshot.q2 = imuContext.attitude.q[2];
    imuContext.snapshot.q3 = imuContext.attitude.q[3];
    imuContext.snapshot.roll = imuContext.attitude.roll;
    imuContext.snapshot.pitch = imuContext.attitude.pitch;
    imuContext.snapshot.yawAngle = imuContext.attitude.yaw;
    imuContext.snapshot.yawRate = 0.0f;
    imuPublish();
    return 0u;
}

void IMUUpdate(void)
{
    uint8_t writeIndex = imuSampleWriteIndex;
    uint8_t nextIndex = (uint8_t) ((writeIndex + 1u) % IMU_SAMPLE_QUEUE_SIZE);

    /* PIT ISR只做传感器采样与SPSC入队；四元数/三角函数全部在前台IMUProcess。 */
    imu660rb_get_gyro();
    imu660rb_get_acc();
    if (nextIndex == imuSampleReadIndex)
    {
        imuSampleOverflow = 1u;
        return;
    }
    imuSampleQueue[writeIndex].gyroX = imuMapGyroX();
    imuSampleQueue[writeIndex].gyroY = imuMapGyroY();
    imuSampleQueue[writeIndex].gyroZ = imuMapGyroZ();
    imuSampleQueue[writeIndex].accX = imuMapAccX();
    imuSampleQueue[writeIndex].accY = imuMapAccY();
    imuSampleQueue[writeIndex].accZ = imuMapAccZ();
    __DMB();
    imuSampleWriteIndex = nextIndex;
}

void IMUProcess(void)
{
    float gyroX;
    float gyroY;
    float gyroZ;
    float accX;
    float accY;
    float accZ;
    imuRawSampleStruct sample;
    uint8_t overflowed;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    overflowed = imuSampleOverflow;
    if (overflowed != 0u)
    {
        imuSampleOverflow = 0u;
        imuSampleReadIndex = imuSampleWriteIndex;
    }
    __set_PRIMASK(primask);
    if (overflowed != 0u)
    {
        imuContext.attitude.valid = 0u;
        imuContext.attitudeFaultReported = 1u;
        imuContext.snapshot.faultSeq++;
        imuContext.snapshot.seq++;
        imuContext.snapshot.valid = 0u;
        imuContext.snapshot.fresh = 0u;
        imuContext.snapshot.healthy = 0u;
        imuContext.snapshot.yawRate = 0.0f;
        imuPublish();
        return;
    }

    while (imuSampleReadIndex != imuSampleWriteIndex)
    {
        uint8_t readIndex = imuSampleReadIndex;
        __DMB();
        sample = imuSampleQueue[readIndex];
        imuSampleReadIndex = (uint8_t) ((readIndex + 1u) % IMU_SAMPLE_QUEUE_SIZE);
        imuContext.snapshot.gyroX = (int16_t) (sample.gyroX - imuContext.gyroOffset[0]);
        imuContext.snapshot.gyroY = (int16_t) (sample.gyroY - imuContext.gyroOffset[1]);
        imuContext.snapshot.gyroZ = (int16_t) (sample.gyroZ - imuContext.gyroOffset[2]);
        imuContext.snapshot.accX = sample.accX;
        imuContext.snapshot.accY = sample.accY;
        imuContext.snapshot.accZ = sample.accZ;
        gyroX = toRad(imu660rb_gyro_transition(imuContext.snapshot.gyroX));
        gyroY = toRad(imu660rb_gyro_transition(imuContext.snapshot.gyroY));
        gyroZ = toRad(imu660rb_gyro_transition(imuContext.snapshot.gyroZ));
        accX = imu660rb_acc_transition(imuContext.snapshot.accX);
        accY = imu660rb_acc_transition(imuContext.snapshot.accY);
        accZ = imu660rb_acc_transition(imuContext.snapshot.accZ);
        if (imuContext.attitude.valid == 0u)
        {
            (void) chassisAttitudeInit(&imuContext.attitude, accX, accY, accZ);
        }
        else
        {
            (void) chassisAttitudeUpdate(&imuContext.attitude,
                gyroX, gyroY, gyroZ, accX, accY, accZ, IMU_SAMPLE_PERIOD_S);
        }
        if (imuContext.attitude.valid == 0u)
        {
            if (imuContext.attitudeFaultReported == 0u)
            {
                imuContext.snapshot.faultSeq++;
                imuContext.attitudeFaultReported = 1u;
            }
            imuContext.snapshot.valid = 0u;
            imuContext.snapshot.fresh = 1u;
            imuContext.snapshot.healthy = 0u;
            imuContext.snapshot.yawRate = 0.0f;
        }
        else
        {
            imuContext.attitudeFaultReported = 0u;
            imuContext.snapshot.q0 = imuContext.attitude.q[0];
            imuContext.snapshot.q1 = imuContext.attitude.q[1];
            imuContext.snapshot.q2 = imuContext.attitude.q[2];
            imuContext.snapshot.q3 = imuContext.attitude.q[3];
            imuContext.snapshot.roll = imuContext.attitude.roll;
            imuContext.snapshot.pitch = imuContext.attitude.pitch;
            imuContext.snapshot.yawAngle = imuContext.attitude.yaw;
            imuContext.snapshot.yawRate = imuContext.attitude.yawRate;
            imuContext.snapshot.accelCorrectionActive =
                imuContext.attitude.accelCorrectionActive;
            imuContext.snapshot.fresh = 1u;
            imuContext.snapshot.healthy = 1u;
            imuContext.snapshot.valid = 1u;
        }
        imuContext.snapshot.seq++;
        imuPublish();
    }
}

uint8_t IMUTryGetSnapshot(imuSnapshotStruct *out)
{
    uint8_t attempt;
    imuSnapshotStruct snapshot;

    if (out == 0) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        uint32_t before = imuPublishGeneration;
        uint32_t after;
        if ((before & 1u) != 0u) continue;
        __DMB();
        snapshot = imuPublished;
        __DMB();
        after = imuPublishGeneration;
        if ((before == after) && ((after & 1u) == 0u))
        {
            *out = snapshot;
            return 1u;
        }
    }
    /* 前台writer被PIT抢占时generation会保持奇数；碰撞不能伪造成全零IMU事实。 */
    return 0u;
}

#if defined(CORE2_IMU_HOST_TEST)
void imuHostTestSetPublished(imuSnapshotStruct snapshot, uint32_t generation)
{
    imuPublished = snapshot;
    imuPublishGeneration = generation;
}
#endif

static void getOffsets(void)
{
    system_delay_ms(500);

    int32_t sumX = 0;
    int32_t sumY = 0;
    int32_t sumZ = 0;
    uint16_t i;
    for (i = 0u; i < 200u; i++)
    {
        imu660rb_get_gyro();
        sumX += imuMapGyroX();
        sumY += imuMapGyroY();
        sumZ += imuMapGyroZ();
        system_delay_ms(5);
    }
    imuContext.gyroOffset[0] = (int16_t) (sumX / 200);
    imuContext.gyroOffset[1] = (int16_t) (sumY / 200);
    imuContext.gyroOffset[2] = (int16_t) (sumZ / 200);
}

/* 传感器 Z/X/-Y 映射到车体 前/左/上，gyro 与 acc 共用同一正交变换。 */
static int16_t imuMapGyroX(void) { return imu660rb_gyro_z; }
static int16_t imuMapGyroY(void) { return imu660rb_gyro_x; }
static int16_t imuMapGyroZ(void) { return (int16_t) -imu660rb_gyro_y; }
static int16_t imuMapAccX(void) { return imu660rb_acc_z; }
static int16_t imuMapAccY(void) { return imu660rb_acc_x; }
static int16_t imuMapAccZ(void) { return (int16_t) -imu660rb_acc_y; }

static void imuPublish(void)
{
    imuPublishGeneration++;
    __DMB();
    imuPublished = imuContext.snapshot;
    __DMB();
    imuPublishGeneration++;
}
