#include "menuKey.h"

#include "pinMap.h"
#include "zf_driver_gpio.h"

/*
 * 实现：5 路 GPI 上拉，按下 = GPIO_LOW（移植自 core0 menuKey，逻辑等价）。
 *   menuKeyScan 在 PIT ISR 周期调用，按 zf_device_key 等价语义实现：
 *     - KEY_RELEASE_LEVEL  = GPIO_HIGH（释放）
 *     - SHOCK_PERIOD_MS    = 10ms（消抖）
 *     - LONG_PERIOD_MS     = 1000ms（短按/长按门限）
 *   时间门限按 scanPeriodMs 累计（与调用周期解耦）：core2 以 1ms 调用即 10/1000 拍。
 *   功能：短按锁存到 menuKeyClear；短按超时自动清；长按消费后等物理释放防重复触发。
 *   引脚 core2 顺序：KEY_1=P19_4 ... KEY_5=P20_3（pinMap.h KEY_INPUT_KEYx_PIN）。
 */

#define MENU_KEY_RELEASE_LEVEL    (GPIO_HIGH)
#define MENU_KEY_SHOCK_PERIOD_MS  (10u)
#define MENU_KEY_LONG_PERIOD_MS   (1000u)

static const gpio_pin_enum keyPins[MENU_KEY_COUNT] =
{
    KEY_INPUT_KEY1_PIN, /* KEY_1 = P19_4 */
    KEY_INPUT_KEY2_PIN, /* KEY_2 = P20_0 */
    KEY_INPUT_KEY3_PIN, /* KEY_3 = P20_1 */
    KEY_INPUT_KEY4_PIN, /* KEY_4 = P20_2 */
    KEY_INPUT_KEY5_PIN, /* KEY_5 = P20_3 */
};

#include "menuKeyStateMachineImpl.h"
