#include <assert.h>
#include <math.h>

#include "chassisAttitude.h"

static void testStationaryAndTilt(void)
{
    chassisAttitudeStruct attitude;
    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    assert(fabsf(attitude.roll) < 1.0e-5f);
    assert(fabsf(attitude.pitch) < 1.0e-5f);
    assert(fabsf(attitude.yaw) < 1.0e-5f);

    assert(chassisAttitudeInit(&attitude, 0.0f, 0.70710678f, 0.70710678f) == 1u);
    assert(attitude.roll > 0.7f && attitude.roll < 0.9f);
    assert(fabsf(attitude.yaw) < 1.0e-4f);
}

static void testYawAndWrap(void)
{
    chassisAttitudeStruct attitude;
    unsigned i;
    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    for (i = 0u; i < 1000u; ++i)
    {
        assert(chassisAttitudeUpdate(&attitude,
            0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.001f) == 1u);
    }
    assert(attitude.yaw > 0.95f && attitude.yaw < 1.05f);
    assert(attitude.yawRate > 0.99f && attitude.yawRate < 1.01f);
    for (i = 0u; i < 3000u; ++i)
    {
        assert(chassisAttitudeUpdate(&attitude,
            0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.001f) == 1u);
    }
    assert(attitude.yaw < 0.0f);
    assert(attitude.yaw >= -3.1415927f && attitude.yaw <= 3.1415927f);
}

static void testCombinedPitchYaw(void)
{
    chassisAttitudeStruct attitude;
    unsigned i;
    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    for (i = 0u; i < 300u; ++i)
    {
        assert(chassisAttitudeUpdate(&attitude,
            0.0f, 0.35f, 0.5f, 0.0f, 0.0f, 1.0f, 0.001f) == 1u);
    }
    assert(isfinite(attitude.pitch));
    assert(isfinite(attitude.yaw));
    assert(attitude.yaw > 0.1f);
}

static void testObserverCorrectionDoesNotPolluteYawRate(void)
{
    chassisAttitudeStruct attitude;
    assert(chassisAttitudeInit(&attitude, 0.0f, 0.70710678f, 0.70710678f) == 1u);
    assert(chassisAttitudeUpdate(&attitude,
        0.0f, 0.0f, 0.0f, 0.1f, 0.65f, 0.75f, 0.001f) == 1u);
    assert(fabsf(attitude.yawRate) < 1.0e-6f);
}

static void testRuntimeAccelQualification(void)
{
    chassisAttitudeStruct attitude;
    unsigned i;

    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    assert(chassisAttitudeUpdate(&attitude,
        0.0f, 0.0f, 0.1f, 0.0f, 0.0f, 0.0f, 0.001f) == 1u);
    assert(attitude.valid == 1u);
    assert(attitude.accelCorrectionActive == 0u);
    assert(isfinite(attitude.yaw));
    assert(isfinite(attitude.yawRate));

    assert(chassisAttitudeUpdate(&attitude,
        0.0f, 0.0f, 0.1f, 0.0f, 0.0f, 0.4f, 0.001f) == 1u);
    assert(attitude.valid == 1u);
    assert(attitude.accelCorrectionActive == 0u);

    for (i = 0u; i < 10000u; ++i)
    {
        assert(chassisAttitudeUpdate(&attitude,
            0.0f, 0.0f, 0.1f, 3.0f, 0.0f, 0.0f, 0.001f) == 1u);
        assert(attitude.valid == 1u);
        assert(attitude.accelCorrectionActive == 0u);
    }
    assert(isfinite(attitude.yaw));
    assert(isfinite(attitude.yawRate));

    assert(chassisAttitudeUpdate(&attitude,
        0.0f, 0.0f, 0.1f, 0.0f, 0.0f, 1.0f, 0.001f) == 1u);
    assert(attitude.valid == 1u);
    assert(attitude.accelCorrectionActive == 1u);

    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 0.4f) == 0u);
    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.6f) == 0u);
}

static void testFaults(void)
{
    chassisAttitudeStruct attitude;

    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    assert(chassisAttitudeUpdate(&attitude,
        0.0f, 0.0f, 0.0f, NAN, 0.0f, 1.0f, 0.001f) == 0u);
    assert(attitude.valid == 0u);

    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    assert(chassisAttitudeUpdate(&attitude,
        NAN, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f) == 0u);
    assert(attitude.valid == 0u);

    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    assert(chassisAttitudeUpdate(&attitude,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f) == 0u);
    assert(attitude.valid == 0u);

    assert(chassisAttitudeInit(&attitude, 0.0f, 0.0f, 1.0f) == 1u);
    attitude.q[0] = 0.0f;
    attitude.q[1] = 0.0f;
    attitude.q[2] = 0.0f;
    attitude.q[3] = 0.0f;
    assert(chassisAttitudeUpdate(&attitude,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f) == 0u);

    assert(chassisAttitudeInit(&attitude, -1.0f, 0.0f, 0.0f) == 0u);
}

int main(void)
{
    testStationaryAndTilt();
    testYawAndWrap();
    testCombinedPitchYaw();
    testObserverCorrectionDoesNotPolluteYawRate();
    testRuntimeAccelQualification();
    testFaults();
    return 0;
}
