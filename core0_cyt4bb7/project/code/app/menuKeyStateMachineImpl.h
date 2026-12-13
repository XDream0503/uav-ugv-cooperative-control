#ifndef MENU_KEY_STATE_MACHINE_IMPL_H
#define MENU_KEY_STATE_MACHINE_IMPL_H

/* 单翻译单元实现片段：由 menuKey.c 在目标专用 keyPins 定义后包含一次。 */
static volatile uint32_t scanPeriodMs = 0u;
static volatile uint32_t pressTimeMs[MENU_KEY_COUNT];
static volatile uint32_t shortHoldMs[MENU_KEY_COUNT];
static volatile menuKeyStateEnum keyState[MENU_KEY_COUNT];
static volatile uint8_t waitRelease[MENU_KEY_COUNT]; /* 消费后等物理释放，防长按按住期间重复触发 */

void menuKeyInit(uint32_t periodMs)
{
    if (periodMs == 0u) periodMs = 1u;
    scanPeriodMs = periodMs;
    for (uint8_t i = 0u; i < MENU_KEY_COUNT; i++)
    {
        gpio_init(keyPins[i], GPI, GPIO_HIGH, GPI_PULL_UP);
        keyState[i] = MENU_KEY_RELEASE;
        pressTimeMs[i] = 0u;
        shortHoldMs[i] = 0u;
        waitRelease[i] = 0u;
    }
}

void menuKeyScan(void)
{
    for (uint8_t i = 0u; i < MENU_KEY_COUNT; i++)
    {
        uint8_t pressed = (gpio_get_level(keyPins[i]) != MENU_KEY_RELEASE_LEVEL) ? 1u : 0u;

        /* 等释放期间：忽略按键直到物理释放，期间不累计、不产状态 */
        if (waitRelease[i])
        {
            if (!pressed)
            {
                waitRelease[i] = 0u;
                keyState[i] = MENU_KEY_RELEASE;
                pressTimeMs[i] = 0u;
                shortHoldMs[i] = 0u;
            }
            continue;
        }

        /* 短按状态锁存超时清除 */
        if (keyState[i] == MENU_KEY_SHORT_PRESS)
        {
            shortHoldMs[i] += scanPeriodMs;
            if (shortHoldMs[i] >= MENU_KEY_LONG_PERIOD_MS)
            {
                keyState[i] = MENU_KEY_RELEASE;
                shortHoldMs[i] = 0u;
            }
        }

        if (pressed)
        {
            /* 按下：累计时长，达长按门限即升级为长按 */
            pressTimeMs[i] += scanPeriodMs;
            if (pressTimeMs[i] >= MENU_KEY_LONG_PERIOD_MS)
            {
                keyState[i] = MENU_KEY_LONG_PRESS;
            }
        }
        else
        {
            /* 释放：根据持续时长判定短按/释放 */
            if (keyState[i] != MENU_KEY_LONG_PRESS &&
                pressTimeMs[i] >= MENU_KEY_SHOCK_PERIOD_MS &&
                pressTimeMs[i] < MENU_KEY_LONG_PERIOD_MS)
            {
                if (keyState[i] != MENU_KEY_SHORT_PRESS)
                {
                    keyState[i] = MENU_KEY_SHORT_PRESS;
                    shortHoldMs[i] = 0u;
                }
            }
            else if ((keyState[i] != MENU_KEY_SHORT_PRESS) &&
                     (keyState[i] != MENU_KEY_LONG_PRESS))
            {
                keyState[i] = MENU_KEY_RELEASE;
            }
            pressTimeMs[i] = 0u;
        }
    }
}

menuKeyStateEnum menuKeyGetState(menuKeyIndexEnum k)
{
    if (k >= MENU_KEY_COUNT) return MENU_KEY_RELEASE;
    return keyState[k];
}

void menuKeyClear(menuKeyIndexEnum k)
{
    if (k >= MENU_KEY_COUNT) return;
    /* 长按消费后置等释放：防按住期间 scan 立刻再次升级为 LONG_PRESS 重复触发。
     * 短按消费正常清零即可（短按事件本就一次性锁存）。 */
    if (keyState[k] == MENU_KEY_LONG_PRESS) waitRelease[k] = 1u;
    keyState[k] = MENU_KEY_RELEASE;
    pressTimeMs[k] = 0u;
    shortHoldMs[k] = 0u;
}

void menuKeyDiscardUntilRelease(menuKeyIndexEnum k)
{
    if (k >= MENU_KEY_COUNT) return;
    waitRelease[k] = 1u;
    keyState[k] = MENU_KEY_RELEASE;
    pressTimeMs[k] = 0u;
    shortHoldMs[k] = 0u;
}

#endif
