#include "PID.h"

#include <math.h>

static void incrementalPidProcessHandler(PID *obj, float currentValue)
{
    float error = obj->expectedValue - currentValue;
    float deltaError = error - obj->lastError;

    obj->controlValue +=
        obj->kp * deltaError +
        obj->ki * error +
        obj->kd * (deltaError - (obj->lastError - obj->beforeLastError));

    obj->beforeLastError = obj->lastError;
    obj->lastError = error;
}

static void positionalPidHandler(PID *obj, float currentValue)
{
    float error = obj->expectedValue - currentValue;

    obj->integral += error;

    if (obj->integralMax)
    {
        if (obj->integral > obj->integralMax) obj->integral = obj->integralMax;
        else if (obj->integral < -obj->integralMax) obj->integral = -obj->integralMax;
    }

    obj->controlValue =
        obj->kp * error +
        obj->ki * obj->integral +
        obj->kd * (error - obj->lastError);

    obj->lastError = error;
}

/* 位置式 PID + D 项一阶低通：对 (error - lastError) 过 LPF 后乘 kd */
static void positionalPidWithDLpfHandler(PID *obj, float currentValue)
{
    float error = obj->expectedValue - currentValue;

    obj->integral += error;

    if (obj->integralMax)
    {
        if (obj->integral > obj->integralMax) obj->integral = obj->integralMax;
        else if (obj->integral < -obj->integralMax) obj->integral = -obj->integralMax;
    }

    lowPassFilter(&obj->dLpf, error - obj->lastError);

    obj->controlValue =
        obj->kp * error +
        obj->ki * obj->integral +
        obj->kd * obj->dLpf.filteredValue;

    obj->lastError = error;
}

void pidInit(PID *obj, float integralMax, float target, float kp, float ki, float kd, float derivativeLpfAlpha)
{
    obj->expectedValue = target;
    obj->kp = kp;
    obj->ki = ki;
    obj->kd = kd;

    if (ki != 0.0f && integralMax != 0.0f) obj->integralMax = fabsf(integralMax / ki);
    else obj->integralMax = 0.0f;

    obj->lastError = 0.0f;
    obj->beforeLastError = 0.0f;
    obj->integral = 0.0f;
    obj->controlValue = 0.0f;

    /* D 项 LPF：仅在位置式 + alpha∈(0,1) 时启用 */
    if (integralMax != 0.0f && derivativeLpfAlpha > 0.0f && derivativeLpfAlpha < 1.0f)
    {
        lowPassFilterInit(&obj->dLpf, derivativeLpfAlpha);
        obj->dLpfEnabled = 1u;
        obj->process = positionalPidWithDLpfHandler;
    }
    else
    {
        lowPassFilterInit(&obj->dLpf, 1.0f);
        obj->dLpfEnabled = 0u;
        if (integralMax == 0.0f) obj->process = incrementalPidProcessHandler;
        else obj->process = positionalPidHandler;
    }
}

inline void pidProcess(PID *obj, float currentValue)
{
    obj->process(obj, currentValue);
}

void pidReset(PID *obj)
{
    obj->expectedValue = 0.0f;
    obj->lastError = 0.0f;
    obj->beforeLastError = 0.0f;
    obj->integral = 0.0f;
    obj->controlValue = 0.0f;
    lowPassFilterInit(&obj->dLpf, obj->dLpf.alpha);
}
