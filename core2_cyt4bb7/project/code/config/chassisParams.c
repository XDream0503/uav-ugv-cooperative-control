#include "chassisParams.h"

#include <string.h>

#include "configChassisPidDefaults.h"
#include "configChassisRemote.h"
#include "lightStrip.h"        /* LIGHT_STRIP_DEFAULT_BRIGHTNESS / _MIN / _MAX（亮度默认与钳位单一真相源） */
#include "commonDef.h"

typedef struct
{
    chassisParamStruct active;
    uint32_t revision;
    uint8_t initialized;
} chassisParamsRepositoryStruct;

static chassisParamsRepositoryStruct chassisParamsRepository = {0};

void chassisParamsInit(void)
{
    chassisParamStruct initial;

    chassisParamsLoadDefaults(&initial);
    chassisParamsFlashLoad(&initial);
    chassisParamsSanitize(&initial);
    chassisParamsRepository.active = initial;
    chassisParamsRepository.revision = 1u;
    chassisParamsRepository.initialized = 1u;
}

void chassisParamsLoadDefaults(chassisParamStruct* p)
{
    if (p == 0) return;

    /* 速度环四轮增益 + 积分钳位 */
    p->speedFl.kp = MOTOR_CONTROL_FL_SPEED_KP;
    p->speedFl.ki = MOTOR_CONTROL_FL_SPEED_KI;
    p->speedFl.kd = MOTOR_CONTROL_FL_SPEED_KD;
    p->speedFr.kp = MOTOR_CONTROL_FR_SPEED_KP;
    p->speedFr.ki = MOTOR_CONTROL_FR_SPEED_KI;
    p->speedFr.kd = MOTOR_CONTROL_FR_SPEED_KD;
    p->speedBl.kp = MOTOR_CONTROL_BL_SPEED_KP;
    p->speedBl.ki = MOTOR_CONTROL_BL_SPEED_KI;
    p->speedBl.kd = MOTOR_CONTROL_BL_SPEED_KD;
    p->speedBr.kp = MOTOR_CONTROL_BR_SPEED_KP;
    p->speedBr.ki = MOTOR_CONTROL_BR_SPEED_KI;
    p->speedBr.kd = MOTOR_CONTROL_BR_SPEED_KD;
    p->speedIntegralMax = MOTOR_CONTROL_SPEED_PID_INTEGRAL_MAX;

    /* 电流环（四轮独立，各读自己一组宏；所有 *_CURRENT_* 宏均有意义） */
    p->currentFl.kp = MOTOR_CONTROL_FL_CURRENT_KP;
    p->currentFl.ki = MOTOR_CONTROL_FL_CURRENT_KI;
    p->currentFl.kd = MOTOR_CONTROL_FL_CURRENT_KD;
    p->currentFr.kp = MOTOR_CONTROL_FR_CURRENT_KP;
    p->currentFr.ki = MOTOR_CONTROL_FR_CURRENT_KI;
    p->currentFr.kd = MOTOR_CONTROL_FR_CURRENT_KD;
    p->currentBl.kp = MOTOR_CONTROL_BL_CURRENT_KP;
    p->currentBl.ki = MOTOR_CONTROL_BL_CURRENT_KI;
    p->currentBl.kd = MOTOR_CONTROL_BL_CURRENT_KD;
    p->currentBr.kp = MOTOR_CONTROL_BR_CURRENT_KP;
    p->currentBr.ki = MOTOR_CONTROL_BR_CURRENT_KI;
    p->currentBr.kd = MOTOR_CONTROL_BR_CURRENT_KD;
    p->currentIntegralMax = MOTOR_CONTROL_CURRENT_PID_INTEGRAL_MAX;

    /* 角速度环 */
    p->yawRate.kp = CHASSIS_YAW_RATE_KP;
    p->yawRate.ki = CHASSIS_YAW_RATE_KI;
    p->yawRate.kd = CHASSIS_YAW_RATE_KD;
    p->yawRateIntegralMax = CHASSIS_YAW_RATE_INTEGRAL_MAX;
    p->headingKp = CHASSIS_HEADING_KP;
    p->headingRateLimit = CHASSIS_HEADING_RATE_LIMIT_RADPS;
    p->yawRateOutputLimit = CHASSIS_YAW_RATE_OUTPUT_LIMIT;

    /* LoRa 映射（真实物理单位） */
    p->loraVMaxMps = LORA_V_MAX_MPS;
    p->loraWzMaxRadps = LORA_WZ_MAX_RADPS;
    p->loraStickDeadzone = (float) LORA_STICK_DEADZONE;

    /* 导航 */
    p->navCorrectionKp = NAV_CORRECTION_KP;
    p->navCorrectionLimit = NAV_CORRECTION_LIMIT;
    p->navErrorLimitPulses = NAV_ERROR_LIMIT_PULSES;

    /* ^ 定位灯条亮度默认（lightStrip.h 单一真相源） */
    p->lightStripBrightness = (float) LIGHT_STRIP_DEFAULT_BRIGHTNESS;

}

/* 钳位单个 PID 增益组：kp/ki/kd 必须非负（极性靠电机方向系数，增益恒非负，负增益=正反馈危险） */
static void sanitizeGain(chassisPidGainStruct* g)
{
    if (g->kp < 0.0f) g->kp = 0.0f;
    if (g->ki < 0.0f) g->ki = 0.0f;
    if (g->kd < 0.0f) g->kd = 0.0f;
}

static uint8_t chassisParamsAllFinite(const chassisParamStruct* p)
{
    const float* values = &p->speedFl.kp;
    uint32_t count = (uint32_t) (sizeof(chassisParamStruct) / sizeof(float));
    uint32_t i;

    for (i = 0u; i < count; i++)
    {
        if (floatIsFinite(values[i]) == 0u) return 0u;
    }
    return 1u;
}

void chassisParamsSanitize(chassisParamStruct* p)
{
    if (p == 0) return;

    if (chassisParamsAllFinite(p) == 0u)
    {
        chassisParamsLoadDefaults(p);
    }

    sanitizeGain((chassisPidGainStruct*) &p->speedFl);
    sanitizeGain((chassisPidGainStruct*) &p->speedFr);
    sanitizeGain((chassisPidGainStruct*) &p->speedBl);
    sanitizeGain((chassisPidGainStruct*) &p->speedBr);
    sanitizeGain((chassisPidGainStruct*) &p->currentFl);
    sanitizeGain((chassisPidGainStruct*) &p->currentFr);
    sanitizeGain((chassisPidGainStruct*) &p->currentBl);
    sanitizeGain((chassisPidGainStruct*) &p->currentBr);
    sanitizeGain((chassisPidGainStruct*) &p->yawRate);

    if (p->speedIntegralMax < 0.0f) p->speedIntegralMax = 0.0f;
    if (p->currentIntegralMax < 0.0f) p->currentIntegralMax = 0.0f;
    if (p->yawRateIntegralMax < 0.0f) p->yawRateIntegralMax = 0.0f;
    if (p->headingKp < 0.0f) p->headingKp = 0.0f;
    if (p->headingKp > CHASSIS_HEADING_KP_MAX) p->headingKp = CHASSIS_HEADING_KP_MAX;
    if (p->headingRateLimit < 0.0f) p->headingRateLimit = 0.0f;
    if (p->headingRateLimit > CHASSIS_HEADING_RATE_LIMIT_MAX_RADPS)
    {
        p->headingRateLimit = CHASSIS_HEADING_RATE_LIMIT_MAX_RADPS;
    }
    if (p->yawRateOutputLimit < 0.0f) p->yawRateOutputLimit = 0.0f;

    /* LoRa 速度上限非负；死区须 < 量程（防 loraRemote 除零/负标度） */
    if (p->loraVMaxMps < 0.0f) p->loraVMaxMps = 0.0f;
    if (p->loraWzMaxRadps < 0.0f) p->loraWzMaxRadps = 0.0f;
    if (p->loraStickDeadzone < 0.0f) p->loraStickDeadzone = 0.0f;
    if (p->loraStickDeadzone >= (float) LORA_STICK_RANGE)
    {
        p->loraStickDeadzone = (float) (LORA_STICK_RANGE - 1);
    }

    /* 导航纠正非负 */
    if (p->navCorrectionKp < 0.0f) p->navCorrectionKp = 0.0f;
    if (p->navCorrectionLimit < 0.0f) p->navCorrectionLimit = 0.0f;
    if (p->navErrorLimitPulses < 0.0f) p->navErrorLimitPulses = 0.0f;

    /* 灯条亮度钳到 [MIN,MAX]（防菜单/flash 注入越界；lightStripSetBrightness 收 uint8_t pct） */
    if (p->lightStripBrightness < (float) LIGHT_STRIP_BRIGHTNESS_MIN) p->lightStripBrightness = (float) LIGHT_STRIP_BRIGHTNESS_MIN;
    if (p->lightStripBrightness > (float) LIGHT_STRIP_BRIGHTNESS_MAX) p->lightStripBrightness = (float) LIGHT_STRIP_BRIGHTNESS_MAX;

}

void chassisParamsGetActive(chassisParamStruct* out)
{
    if (out == 0) return;
    if (!chassisParamsRepository.initialized)
    {
        chassisParamsLoadDefaults(out);
        chassisParamsSanitize(out);
        return;
    }
    *out = chassisParamsRepository.active;
}

uint32_t chassisParamsGetRevision(void)
{
    return chassisParamsRepository.initialized ?
        chassisParamsRepository.revision : 0u;
}

uint8_t chassisParamsCommit(const chassisParamStruct* candidate)
{
    chassisParamStruct sanitized;

    if (candidate == 0) return 0u;
    sanitized = *candidate;
    chassisParamsSanitize(&sanitized);
    chassisParamsRepository.active = sanitized;
    chassisParamsRepository.revision++;
    if (chassisParamsRepository.revision == 0u) chassisParamsRepository.revision = 1u;
    chassisParamsRepository.initialized = 1u;
    return 1u;
}
