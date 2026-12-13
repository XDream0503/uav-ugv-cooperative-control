#include "chassisMecanum.h"

#include "commonDef.h"

static float getRotateFactor(const chassisMecanumConfigStruct* config);

void chassisMecanumConfigInit(
    chassisMecanumConfigStruct* config,
    float wheelRadius,
    float wheelBase,
    float wheelTrack,
    uint32_t encoderPulsesPerRev,
    float speedSamplePeriodS,
    float maxWheelLinearSpeedMps)
{
    if (!config) return;

    config->wheelRadius = wheelRadius;
    config->wheelBase = wheelBase;
    config->wheelTrack = wheelTrack;
    config->encoderPulsesPerRev = encoderPulsesPerRev;
    config->speedSamplePeriodS = speedSamplePeriodS;
    config->wheelLinearToPulse = 0.0f;
    config->wheelPulseToLinear = 0.0f;
    config->maxWheelPulseSpeed = 0.0f;

    if (wheelRadius <= 0.0f) return;
    if (encoderPulsesPerRev == 0u) return;
    if (speedSamplePeriodS <= 0.0f) return;

    config->wheelLinearToPulse =
        ((float) encoderPulsesPerRev * speedSamplePeriodS) /
        (TWO_PI * wheelRadius);
    if (config->wheelLinearToPulse <= 0.0f) return;
    config->wheelPulseToLinear = 1.0f / config->wheelLinearToPulse;
    chassisMecanumConfigSetMaxLinearSpeed(config, maxWheelLinearSpeedMps);
}

void chassisMecanumConfigSetMaxLinearSpeed(chassisMecanumConfigStruct* config, float maxWheelLinearSpeedMps)
{
    if (!config) return;
    if (config->wheelLinearToPulse <= 0.0f || maxWheelLinearSpeedMps <= 0.0f)
    {
        config->maxWheelPulseSpeed = 0.0f;
        return;
    }
    config->maxWheelPulseSpeed = maxWheelLinearSpeedMps * config->wheelLinearToPulse;
}

wheelSpeedStruct chassisMecanumInverse(const chassisMecanumConfigStruct* config, chassisSpeedStruct speed)
{
    wheelSpeedStruct wheelSpeed = {0.0f, 0.0f, 0.0f, 0.0f};
    float rotateFactor;

    if (!config) return wheelSpeed;
    if (config->wheelLinearToPulse <= 0.0f) return wheelSpeed;

    rotateFactor = getRotateFactor(config);

    wheelSpeed.fl = (speed.vx - speed.vy - rotateFactor * speed.wz) * config->wheelLinearToPulse;
    wheelSpeed.fr = (speed.vx + speed.vy + rotateFactor * speed.wz) * config->wheelLinearToPulse;
    wheelSpeed.bl = (speed.vx + speed.vy - rotateFactor * speed.wz) * config->wheelLinearToPulse;
    wheelSpeed.br = (speed.vx - speed.vy + rotateFactor * speed.wz) * config->wheelLinearToPulse;

    if (config->maxWheelPulseSpeed > 0.0f)
    {
        wheelSpeed = chassisMecanumNormalize(wheelSpeed, config->maxWheelPulseSpeed);
    }

    return wheelSpeed;
}

/* 正解算（轮速 pulse/2ms → 底盘速度 m/s）：编码器 4 轮速合成 vx/vy/wz 实际速度。
 * 与逆解算 chassisMecanumInverse 互为逆变换；rotateFactor=0.5(wheelBase+wheelTrack)。 */
chassisSpeedStruct chassisMecanumForward(const chassisMecanumConfigStruct* config, wheelSpeedStruct speed)
{
    chassisSpeedStruct chassisSpeed = {0.0f, 0.0f, 0.0f};
    float rotateFactor;
    float speedFactor;

    if (!config) return chassisSpeed;

    rotateFactor = getRotateFactor(config);
    if (config->wheelPulseToLinear <= 0.0f) return chassisSpeed;
    if (rotateFactor <= 0.0f) return chassisSpeed;

    speedFactor = 0.25f * config->wheelPulseToLinear;

    chassisSpeed.vx = (speed.fl + speed.fr + speed.bl + speed.br) * speedFactor;
    chassisSpeed.vy = (-speed.fl + speed.fr + speed.bl - speed.br) * speedFactor;
    chassisSpeed.wz = (-speed.fl + speed.fr - speed.bl + speed.br) * speedFactor / rotateFactor;

    return chassisSpeed;
}

wheelSpeedStruct chassisMecanumNormalize(wheelSpeedStruct speed, float maxValue)
{
    float currentMax = 0.0f;
    float scale = 1.0f;

    if (maxValue <= 0.0f) return speed;

    currentMax = absf(speed.fl);
    if (absf(speed.fr) > currentMax) currentMax = absf(speed.fr);
    if (absf(speed.bl) > currentMax) currentMax = absf(speed.bl);
    if (absf(speed.br) > currentMax) currentMax = absf(speed.br);

    if (currentMax <= maxValue) return speed;

    scale = maxValue / currentMax;

    speed.fl *= scale;
    speed.fr *= scale;
    speed.bl *= scale;
    speed.br *= scale;

    return speed;
}

static float getRotateFactor(const chassisMecanumConfigStruct* config)
{
    return 0.5f * (config->wheelBase + config->wheelTrack);
}
