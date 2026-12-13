#include "lightStrip.h"

#include "menuKey.h"
#include "pinMap.h"

static volatile uint8_t lightStripBrightness = LIGHT_STRIP_DEFAULT_BRIGHTNESS;

static uint32_t brightnessToDuty(uint8_t pct)
{
    /* PWM_DUTY_MAX = 10000，pct 0..100 → 0..10000 */
    return (uint32_t) pct * (PWM_DUTY_MAX / 100u);
}

static uint8_t clampBrightness(int16_t value)
{
    if (value < (int16_t) LIGHT_STRIP_BRIGHTNESS_MIN)
    {
        return LIGHT_STRIP_BRIGHTNESS_MIN;
    }
    if (value > (int16_t) LIGHT_STRIP_BRIGHTNESS_MAX)
    {
        return LIGHT_STRIP_BRIGHTNESS_MAX;
    }
    return (uint8_t) value;
}

void lightStripInit(void)
{
    lightStripBrightness = LIGHT_STRIP_DEFAULT_BRIGHTNESS;
    pwm_init(LIGHT_STRIP_PWM_CHANNEL, LIGHT_STRIP_PWM_FREQ_HZ,
             brightnessToDuty(lightStripBrightness));
}

void lightStripSetBrightness(uint8_t pct)
{
    uint8_t clamped = clampBrightness((int16_t) pct);
    lightStripBrightness = clamped;
    pwm_set_duty(LIGHT_STRIP_PWM_CHANNEL, brightnessToDuty(clamped));
}

/* 消费一次按键事件（短按或长按均算一次，等价原边沿"按一下调一次"，不连发）。
 * 读到非 RELEASE 即 Clear 并返回 1；长按经 Clear 后进入等释放，不会重复触发。 */
static uint8_t keyConsumed(menuKeyIndexEnum k)
{
    if (menuKeyGetState(k) != MENU_KEY_RELEASE)
    {
        menuKeyClear(k);
        return 1u;
    }
    return 0u;
}

void lightStripKeyScan(void)
{
    int16_t next = (int16_t) lightStripBrightness;
    uint8_t changed = 0u;

    if (keyConsumed(MENU_KEY_1))
    {
        next = (int16_t) LIGHT_STRIP_DEFAULT_BRIGHTNESS;
        changed = 1u;
    }
    if (keyConsumed(MENU_KEY_2))
    {
        next -= (int16_t) LIGHT_STRIP_STEP_COARSE;
        changed = 1u;
    }
    if (keyConsumed(MENU_KEY_3))
    {
        next -= (int16_t) LIGHT_STRIP_STEP_FINE;
        changed = 1u;
    }
    if (keyConsumed(MENU_KEY_4))
    {
        next += (int16_t) LIGHT_STRIP_STEP_FINE;
        changed = 1u;
    }
    if (keyConsumed(MENU_KEY_5))
    {
        next += (int16_t) LIGHT_STRIP_STEP_COARSE;
        changed = 1u;
    }

    if (changed)
    {
        lightStripSetBrightness(clampBrightness(next));
    }
}
