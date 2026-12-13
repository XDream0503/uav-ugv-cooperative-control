/*
 * mahony.c
 *
 *  Created: 20250116
 *  Author: XDream
 */
#include "mahony.h"

#include <math.h>
#include <stddef.h>

//---------------------------------------------------------------------------------------------------
// Definitions

#define sampleFreq 1000.0f  // sample frequency in Hz
#define twoKpDef   (1.0f)   // 2 * proportional gain
#define twoKiDef   (0.0f)   // 2 * integral gain

//---------------------------------------------------------------------------------------------------
// Variable definitions

static volatile float twoKp = twoKpDef;                                            // 2 * proportional gain (Kp)
static volatile float twoKi = twoKiDef;                                            // 2 * integral gain (Ki)
static volatile float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;  // integral error terms scaled by Ki

//---------------------------------------------------------------------------------------------------
// Function declarations

static inline float invSqrt(float x);

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#ifndef M_2PI
#define M_2PI 6.28318530717958647692f
#endif

static void MahonyAHRSupdateIMU(float q[4], float gx, float gy, float gz, float ax, float ay, float az);

void mahony6Init(_6IMUDATA* obj, float* gx, float* gy, float* gz, float* ax, float* ay, float* az)
{
    obj->q[0] = 1.0f;
    obj->q[1] = 0.0f;
    obj->q[2] = 0.0f;
    obj->q[3] = 0.0f;
    obj->gx = gx;
    obj->gy = gy;
    obj->gz = gz;
    obj->ax = ax;
    obj->ay = ay;
    obj->az = az;

    obj->pitch = 0.0f;
    obj->roll = 0.0f;
    obj->yaw = 0.0f;
}

static inline void quaternionToEuler(const float q[4], float* pitch, float* roll, float* yaw);
static volatile const float yawfre = (1.0f / sampleFreq);
void mahony6Update(_6IMUDATA* obj)
{
    MahonyAHRSupdateIMU(obj->q, *(obj->gx), *(obj->gy), *(obj->gz), *(obj->ax), *(obj->ay), *(obj->az));

    quaternionToEuler(obj->q, &(obj->pitch), &(obj->roll), &(obj->yaw));
}

//====================================================================================================
// Functions

//---------------------------------------------------------------------------------------------------
// IMU algorithm update

static void MahonyAHRSupdateIMU(float q[4], float gx, float gy, float gz, float ax, float ay, float az)
{
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    static float half_errorInv;
    static int count = 0;
    /********************************参数规划*********************************************************************************************************************/

    if (count < 3000)
    {
        count += 2;
        twoKp = 20;
    }
    else
    {
        if (half_errorInv < 20)
            twoKp = 0.1f;
        else
            twoKp = 4;
    }

    /*****************************************************************************************************************************************************/

    // Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
    {
        // Normalise accelerometer measurement
        recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        // Estimated direction of gravity and vector perpendicular to magnetic flux
        halfvx = q[1] * q[3] - q[0] * q[2];
        halfvy = q[0] * q[1] + q[2] * q[3];
        halfvz = q[0] * q[0] - 0.5f + q[3] * q[3];

        // Error is sum of cross product between estimated and measured direction of gravity
        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);
        halfez = (ax * halfvy - ay * halfvx);
        half_errorInv = invSqrt(halfex * halfex + halfey * halfey + halfez * halfez);
        // Compute and apply integral feedback if enabled
        if (twoKi > 0.0f)
        {
            integralFBx += twoKi * halfex * (1.0f / sampleFreq);  // integral error scaled by Ki
            integralFBy += twoKi * halfey * (1.0f / sampleFreq);
            integralFBz += twoKi * halfez * (1.0f / sampleFreq);
            gx += integralFBx;  // apply integral feedback
            gy += integralFBy;
            gz += integralFBz;
        }
        else
        {
            integralFBx = 0.0f;  // prevent integral windup
            integralFBy = 0.0f;
            integralFBz = 0.0f;
        }

        // Apply proportional feedback
        gx += twoKp * halfex;
        gy += twoKp * halfey;
        gz += twoKp * halfez;
    }

    // Integrate rate of change of quaternion
    gx *= (0.5f * (1.0f / sampleFreq));  // pre-multiply common factors
    gy *= (0.5f * (1.0f / sampleFreq));
    gz *= (0.5f * (1.0f / sampleFreq));
    qa = q[0];
    qb = q[1];
    qc = q[2];
    q[0] += (-qb * gx - qc * gy - q[3] * gz);
    q[1] += (qa * gx + qc * gz - q[3] * gy);
    q[2] += (qa * gy - qb * gz + q[3] * gx);
    q[3] += (qa * gz + qb * gy - qc * gx);

    // Normalise quaternion
    recipNorm = invSqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    q[0] *= recipNorm;
    q[1] *= recipNorm;
    q[2] *= recipNorm;
    q[3] *= recipNorm;
}

//---------------------------------------------------------------------------------------------------
// Fast inverse square-root
// See: http://en.wikipedia.org/wiki/Fast_inverse_square_root

static inline float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*) &y;
    i = 0x5f3759df - (i >> 1);
    y = *(float*) &i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

static inline void quaternionToEuler(const float q[4], float* pitch, float* roll, float* yaw)
{
    if (q == NULL)
        return;

    const float q0 = q[0];  // w
    const float q1 = q[1];  // x
    const float q2 = q[2];  // y
    const float q3 = q[3];  // z

    const float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    const float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    *roll = atan2f(sinr_cosp, cosr_cosp);

    float sinp = 2.0f * (q0 * q2 - q1 * q3);
    if (sinp > 1.0f)
        sinp = 1.0f;
    else if (sinp < -1.0f)
        sinp = -1.0f;
    *pitch = asinf(sinp);

    const float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    const float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    *yaw = atan2f(siny_cosp, cosy_cosp);
}
