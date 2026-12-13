#include "motor.h"

#include "pinMap.h"
#include "zf_driver_pwm.h"
#include "zf_driver_delay.h"

/*
 * 400 Hz Servo PWM
 *   周期 2500µs；脉宽 950-2000µs 映射到 duty 寄存器 3800-8000
 *   (PWM_DUTY_MAX=10000 → 100% duty = 周期；950/2500*10000=3800)
 *
 * core0 移植说明：cm_7_0 不拥有 IPS114（屏幕归 cm_7_1），故 arming 全程
 *   不调用任何 ips114_*。进度通过 volatile motorArmProgress (0~100) 暴露，
 *   并经 motorInit(onProgress) 回调由 cm_7_0 写共享内存（safetyState=0xFE +
 *   armProgress），cm_7_1 据此在屏上画 ESC arming 进度条。 */
#define ESC_PWM_FREQ_HZ   (400u)
#define ESC_PWM_PERIOD_US (1000000u / ESC_PWM_FREQ_HZ)                               /* 2500 */
#define ESC_PWM_REG_MIN   ((MOTOR_STOP_PULSE_US * PWM_DUTY_MAX) / ESC_PWM_PERIOD_US) /* 3800 */
#define ESC_PWM_REG_MAX   ((MOTOR_FULL_PULSE_US * PWM_DUTY_MAX) / ESC_PWM_PERIOD_US) /* 8000 */
#define ESC_PWM_REG_SPAN  (ESC_PWM_REG_MAX - ESC_PWM_REG_MIN)                        /* 4200 */

/* 上电 arming：1050→950µs 扫描后保持 950µs 3s */
#define ESC_ARM_SWEEP_START_US (1050u)
#define ESC_ARM_SWEEP_STEPS    (101u)
#define ESC_ARM_SWEEP_STEP_MS  (20u)
#define ESC_ARM_HOLD_MS        (3000u)
#define ESC_ARM_TOTAL_MS       (ESC_ARM_SWEEP_STEPS * ESC_ARM_SWEEP_STEP_MS + ESC_ARM_HOLD_MS)

/* ESC 物理方位映射（P5.0/1/2/3 = BL/BR/FL/FR）见 pinMap.h */

/* arming 进度 0~100，供跨核调试显示读取 */
volatile uint8_t motorArmProgress = 0u;

/* ==========================================================
 * 内部 helper：duty→PWM 寄存器 / 寄存器→脉宽
 * ========================================================== */

static inline uint32_t rawDutyToReg(int16_t duty)
{
    if (duty <= 0) return (uint32_t) ESC_PWM_REG_MIN;
    return (uint32_t) ESC_PWM_REG_MIN + (uint32_t) ((duty * (int32_t) ESC_PWM_REG_SPAN) / (int32_t) MOTOR_DUTY_MAX);
}

/* ==========================================================
 * 百分比油门 API
 *   0~100%  ←→  MOTOR_ACTIVE_PULSE_MIN_US~MOTOR_ACTIVE_PULSE_MAX_US
 *   pct<=0  →  停机（950µs）
 *   pct>100 →  钳到上限
 * ========================================================== */

static int16_t motorPercentToDuty(float pct)
{
    /* NaN 唯一满足 x!=x 的浮点数；NaN 视为停机 */
    if (pct != pct) return 0;
    if (pct <= 0.0f) return 0;
    if (pct > 100.0f) pct = 100.0f;

    float span = (float) (MOTOR_ACTIVE_DUTY_MAX - MOTOR_ACTIVE_DUTY_MIN);
    float d = (float) MOTOR_ACTIVE_DUTY_MIN + (pct * 0.01f) * span;

    if (d < (float) MOTOR_ACTIVE_DUTY_MIN) d = (float) MOTOR_ACTIVE_DUTY_MIN;
    if (d > (float) MOTOR_ACTIVE_DUTY_MAX) d = (float) MOTOR_ACTIVE_DUTY_MAX;
    return (int16_t) (d + 0.5f);
}

void motorSetThrottlePercent(float flPct, float frPct, float blPct, float brPct)
{
    pwm_set_duty(ESC_CH_PHYSICAL_FL, rawDutyToReg(motorPercentToDuty(flPct)));
    pwm_set_duty(ESC_CH_PHYSICAL_FR, rawDutyToReg(motorPercentToDuty(frPct)));
    pwm_set_duty(ESC_CH_PHYSICAL_BL, rawDutyToReg(motorPercentToDuty(blPct)));
    pwm_set_duty(ESC_CH_PHYSICAL_BR, rawDutyToReg(motorPercentToDuty(brPct)));
}

/* ==========================================================
 * 生命周期
 * ========================================================== */

void motorInit(motorArmProgressCb onProgress)
{
    uint8_t i;
    uint32_t elapsedMs = 0u;

    motorArmProgress = 0u;

    /* 先让4路PWM进入确定的停机脉宽，再发布arming状态。
     * 避免共享状态写入期间ESC控制脚仍处于未初始化/悬空状态。 */
    pwm_init(ESC_CH_PHYSICAL_FL, ESC_PWM_FREQ_HZ, (uint32_t) ESC_PWM_REG_MIN);
    pwm_init(ESC_CH_PHYSICAL_FR, ESC_PWM_FREQ_HZ, (uint32_t) ESC_PWM_REG_MIN);
    pwm_init(ESC_CH_PHYSICAL_BL, ESC_PWM_FREQ_HZ, (uint32_t) ESC_PWM_REG_MIN);
    pwm_init(ESC_CH_PHYSICAL_BR, ESC_PWM_FREQ_HZ, (uint32_t) ESC_PWM_REG_MIN);
    if (onProgress != 0) onProgress(0u);

    /* 阶段 1：1050→950µs 扫描 */
    for (i = 0u; i < ESC_ARM_SWEEP_STEPS; i++)
    {
        uint32_t pulseUs = (uint32_t) ESC_ARM_SWEEP_START_US - (uint32_t) i;
        uint32_t reg = (pulseUs * (uint32_t) PWM_DUTY_MAX) / (uint32_t) ESC_PWM_PERIOD_US;
        pwm_set_duty(ESC_CH_PHYSICAL_FL, reg);
        pwm_set_duty(ESC_CH_PHYSICAL_FR, reg);
        pwm_set_duty(ESC_CH_PHYSICAL_BL, reg);
        pwm_set_duty(ESC_CH_PHYSICAL_BR, reg);
        system_delay_ms(ESC_ARM_SWEEP_STEP_MS);
        elapsedMs += ESC_ARM_SWEEP_STEP_MS;
        motorArmProgress = (uint8_t) ((elapsedMs * 100u) / ESC_ARM_TOTAL_MS);
        if (onProgress != 0) onProgress(motorArmProgress);
    }

    /* 阶段 2：保持 950µs 3s */
    pwm_set_duty(ESC_CH_PHYSICAL_FL, (uint32_t) ESC_PWM_REG_MIN);
    pwm_set_duty(ESC_CH_PHYSICAL_FR, (uint32_t) ESC_PWM_REG_MIN);
    pwm_set_duty(ESC_CH_PHYSICAL_BL, (uint32_t) ESC_PWM_REG_MIN);
    pwm_set_duty(ESC_CH_PHYSICAL_BR, (uint32_t) ESC_PWM_REG_MIN);
    {
        uint32_t holdMs = 0u;
        uint32_t holdStep = 100u;
        while (holdMs < ESC_ARM_HOLD_MS)
        {
            system_delay_ms(holdStep);
            holdMs += holdStep;
            elapsedMs += holdStep;
            motorArmProgress = (uint8_t) ((elapsedMs * 100u) / ESC_ARM_TOTAL_MS);
            if (onProgress != 0) onProgress(motorArmProgress);
        }
    }

    motorArmProgress = 100u;
    if (onProgress != 0) onProgress(100u);
}

void motorStopAll(void)
{
    /* 全通道写停机脉宽 950µs */
    pwm_set_duty(ESC_CH_PHYSICAL_FL, (uint32_t) ESC_PWM_REG_MIN);
    pwm_set_duty(ESC_CH_PHYSICAL_FR, (uint32_t) ESC_PWM_REG_MIN);
    pwm_set_duty(ESC_CH_PHYSICAL_BL, (uint32_t) ESC_PWM_REG_MIN);
    pwm_set_duty(ESC_CH_PHYSICAL_BR, (uint32_t) ESC_PWM_REG_MIN);
}
