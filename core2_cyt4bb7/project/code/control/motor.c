#include "motor.h"

#include <stdint.h>

#include "zf_driver_gpio.h"
#include "zf_driver_pwm.h"

#include "commonDef.h"
#include "configChassisPolarity.h"
#include "pinMap.h"

#define MOTOR_PWM_FREQ (17000u)

static uint32_t speedToDuty(float speed);
static void setSingleMotor(pwm_channel_enum pwmChannel, gpio_pin_enum phPin, float speed);

void motorInit(void)
{
    gpio_init(MOTOR_FL_PH_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(MOTOR_FR_PH_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(MOTOR_BL_PH_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(MOTOR_BR_PH_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    pwm_init(MOTOR_FL_EN_PWM, MOTOR_PWM_FREQ, 0u);
    pwm_init(MOTOR_FR_EN_PWM, MOTOR_PWM_FREQ, 0u);
    pwm_init(MOTOR_BL_EN_PWM, MOTOR_PWM_FREQ, 0u);
    pwm_init(MOTOR_BR_EN_PWM, MOTOR_PWM_FREQ, 0u);
}

void motorSetSpeed(float flSpeed, float frSpeed, float blSpeed, float brSpeed)
{
    /* 乘电机方向系数(configChassisPolarity.h)：极性单一真相源，使 +speed → 四轮物理前进。
     * 各轮系数由实测辨识：FL+1 / FR-1 / BL+1 / BR-1（左侧 FL/BL +1、右侧 FR/BR -1 物理反向）；
     * 与速度环 Kp(全 23)成对成立负反馈。 */
    setSingleMotor(MOTOR_FL_EN_PWM, MOTOR_FL_PH_PIN, flSpeed * MOTOR_FL_OUTPUT_DIR);
    setSingleMotor(MOTOR_FR_EN_PWM, MOTOR_FR_PH_PIN, frSpeed * MOTOR_FR_OUTPUT_DIR);
    setSingleMotor(MOTOR_BL_EN_PWM, MOTOR_BL_PH_PIN, blSpeed * MOTOR_BL_OUTPUT_DIR);
    setSingleMotor(MOTOR_BR_EN_PWM, MOTOR_BR_PH_PIN, brSpeed * MOTOR_BR_OUTPUT_DIR);
}

void motorStopAll(void)
{
    motorSetSpeed(0.0f, 0.0f, 0.0f, 0.0f);
}

static uint32_t speedToDuty(float speed)
{
    float speedAbs = range(absf(speed), 0.0f, 1.0f);

    return (uint32_t) (speedAbs * (float) PWM_DUTY_MAX + 0.5f);
}

static void setSingleMotor(pwm_channel_enum pwmChannel, gpio_pin_enum phPin, float speed)
{
    gpio_set_level(phPin, (speed >= 0.0f) ? GPIO_HIGH : GPIO_LOW);
    pwm_set_duty(pwmChannel, speedToDuty(speed));
}
