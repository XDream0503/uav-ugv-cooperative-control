#include "chassisAttitude.h"

#include <math.h>
#include <string.h>

#define ATTITUDE_TWO_KP              (1.0f)
#define ATTITUDE_TWO_KI              (0.0f)
#define ATTITUDE_ACCEL_NORM_SQ_MIN   (0.25f)
#define ATTITUDE_ACCEL_NORM_SQ_MAX   (2.25f)
#define ATTITUDE_Q_NORM_SQ_MIN       (0.25f)
#define ATTITUDE_Q_NORM_SQ_MAX       (4.0f)
#define ATTITUDE_COS_PITCH_MIN       (0.10f)

static uint8_t finite3(float x, float y, float z)
{
    return (uint8_t) (isfinite(x) && isfinite(y) && isfinite(z));
}

static float wrapPi(float angle)
{
    const float pi = 3.14159265358979323846f;
    const float twoPi = 6.28318530717958647692f;
    while (angle > pi) angle -= twoPi;
    while (angle < -pi) angle += twoPi;
    return angle;
}

static uint8_t normalizeQuaternion(chassisAttitudeStruct *attitude)
{
    float normSq = attitude->q[0] * attitude->q[0] +
        attitude->q[1] * attitude->q[1] +
        attitude->q[2] * attitude->q[2] +
        attitude->q[3] * attitude->q[3];
    float invNorm;
    uint8_t i;

    if (!isfinite(normSq) || normSq < ATTITUDE_Q_NORM_SQ_MIN ||
        normSq > ATTITUDE_Q_NORM_SQ_MAX) return 0u;
    invNorm = 1.0f / sqrtf(normSq);
    if (!isfinite(invNorm)) return 0u;
    for (i = 0u; i < 4u; i++) attitude->q[i] *= invNorm;
    return 1u;
}

static uint8_t updateEuler(chassisAttitudeStruct *attitude,
    float gyroYRadps, float gyroZRadps)
{
    float q0 = attitude->q[0];
    float q1 = attitude->q[1];
    float q2 = attitude->q[2];
    float q3 = attitude->q[3];
    float sinPitch = 2.0f * (q0 * q2 - q3 * q1);
    float cosPitch;

    if (sinPitch > 1.0f) sinPitch = 1.0f;
    if (sinPitch < -1.0f) sinPitch = -1.0f;
    attitude->roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
        1.0f - 2.0f * (q1 * q1 + q2 * q2));
    attitude->pitch = asinf(sinPitch);
    attitude->yaw = wrapPi(atan2f(2.0f * (q0 * q3 + q1 * q2),
        1.0f - 2.0f * (q2 * q2 + q3 * q3)));
    cosPitch = cosf(attitude->pitch);
    if (!finite3(attitude->roll, attitude->pitch, attitude->yaw) ||
        !isfinite(cosPitch) || fabsf(cosPitch) < ATTITUDE_COS_PITCH_MIN)
        return 0u;
    attitude->yawRate = (sinf(attitude->roll) * gyroYRadps +
        cosf(attitude->roll) * gyroZRadps) / cosPitch;
    return (uint8_t) isfinite(attitude->yawRate);
}

uint8_t chassisAttitudeInit(chassisAttitudeStruct *attitude,
    float accX, float accY, float accZ)
{
    float normSq;
    float roll;
    float pitch;
    float cr;
    float sr;
    float cp;
    float sp;

    if (attitude == 0 || !finite3(accX, accY, accZ)) return 0u;
    memset(attitude, 0, sizeof(*attitude));
    normSq = accX * accX + accY * accY + accZ * accZ;
    if (!isfinite(normSq) || normSq < ATTITUDE_ACCEL_NORM_SQ_MIN ||
        normSq > ATTITUDE_ACCEL_NORM_SQ_MAX) return 0u;
    roll = atan2f(accY, accZ);
    pitch = atan2f(-accX, sqrtf(accY * accY + accZ * accZ));
    cr = cosf(0.5f * roll);
    sr = sinf(0.5f * roll);
    cp = cosf(0.5f * pitch);
    sp = sinf(0.5f * pitch);
    attitude->q[0] = cr * cp;
    attitude->q[1] = sr * cp;
    attitude->q[2] = cr * sp;
    attitude->q[3] = -sr * sp;
    if (!normalizeQuaternion(attitude) || !updateEuler(attitude, 0.0f, 0.0f))
        return 0u;
    attitude->valid = 1u;
    attitude->accelCorrectionActive = 1u;
    return 1u;
}

uint8_t chassisAttitudeUpdate(chassisAttitudeStruct *attitude,
    float gyroXRadps, float gyroYRadps, float gyroZRadps,
    float accX, float accY, float accZ, float dtS)
{
    float q0;
    float q1;
    float q2;
    float q3;
    float accNormSq;
    float halfDt;
    float measuredGyroY;
    float measuredGyroZ;

    if (attitude == 0) return 0u;
    if (attitude->valid == 0u ||
        !finite3(gyroXRadps, gyroYRadps, gyroZRadps) ||
        !isfinite(dtS) || dtS <= 0.0f)
    {
        attitude->valid = 0u;
        attitude->accelCorrectionActive = 0u;
        attitude->yawRate = 0.0f;
        return 0u;
    }
    q0 = attitude->q[0]; q1 = attitude->q[1];
    q2 = attitude->q[2]; q3 = attitude->q[3];
    measuredGyroY = gyroYRadps;
    measuredGyroZ = gyroZRadps;
    attitude->accelCorrectionActive = 0u;
    accNormSq = accX * accX + accY * accY + accZ * accZ;
    if (!finite3(accX, accY, accZ) || !isfinite(accNormSq))
    {
        attitude->valid = 0u;
        attitude->yawRate = 0.0f;
        return 0u;
    }
    /* 运行期有限加速度模长越界只表示该拍不适合重力校正；姿态继续由陀螺积分。 */
    if (accNormSq >= ATTITUDE_ACCEL_NORM_SQ_MIN &&
        accNormSq <= ATTITUDE_ACCEL_NORM_SQ_MAX)
    {
        float invAccNorm = 1.0f / sqrtf(accNormSq);
        float halfVx;
        float halfVy;
        float halfVz;
        float halfEx;
        float halfEy;
        float halfEz;
        accX *= invAccNorm; accY *= invAccNorm; accZ *= invAccNorm;
        halfVx = q1 * q3 - q0 * q2;
        halfVy = q0 * q1 + q2 * q3;
        halfVz = q0 * q0 - 0.5f + q3 * q3;
        halfEx = accY * halfVz - accZ * halfVy;
        halfEy = accZ * halfVx - accX * halfVz;
        halfEz = accX * halfVy - accY * halfVx;
        if (ATTITUDE_TWO_KI > 0.0f)
        {
            attitude->integral[0] += ATTITUDE_TWO_KI * halfEx * dtS;
            attitude->integral[1] += ATTITUDE_TWO_KI * halfEy * dtS;
            attitude->integral[2] += ATTITUDE_TWO_KI * halfEz * dtS;
            gyroXRadps += attitude->integral[0];
            gyroYRadps += attitude->integral[1];
            gyroZRadps += attitude->integral[2];
        }
        gyroXRadps += ATTITUDE_TWO_KP * halfEx;
        gyroYRadps += ATTITUDE_TWO_KP * halfEy;
        gyroZRadps += ATTITUDE_TWO_KP * halfEz;
        attitude->accelCorrectionActive = 1u;
    }

    halfDt = 0.5f * dtS;
    attitude->q[0] += (-q1 * gyroXRadps - q2 * gyroYRadps - q3 * gyroZRadps) * halfDt;
    attitude->q[1] += ( q0 * gyroXRadps + q2 * gyroZRadps - q3 * gyroYRadps) * halfDt;
    attitude->q[2] += ( q0 * gyroYRadps - q1 * gyroZRadps + q3 * gyroXRadps) * halfDt;
    attitude->q[3] += ( q0 * gyroZRadps + q1 * gyroYRadps - q2 * gyroXRadps) * halfDt;
    if (!normalizeQuaternion(attitude) ||
        !updateEuler(attitude, measuredGyroY, measuredGyroZ))
    {
        attitude->valid = 0u;
        attitude->yawRate = 0.0f;
        return 0u;
    }
    return 1u;
}
