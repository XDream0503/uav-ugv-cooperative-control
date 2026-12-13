#include "menuKey.h"

#include "pinMap.h"
#include "zf_driver_gpio.h"

/*
 * 实现：5 路 GPI 上拉，按下 = GPIO_LOW。
 *   menuKeyScan 在 10ms PIT ISR 调用，按 zf_device_key 等价语义实现：
 *     - KEY_RELEASE_LEVEL = GPIO_HIGH（释放）
 *     - KEY_MAX_SHOCK_PERIOD = 10ms（消抖）
 *     - KEY_LONG_PRESS_PERIOD = 1000ms（短按/长按门限）
 *   对原逆飞库的功能扩展：
 *     - 短按状态锁存到 menuKeyClear 调用（防止短按事件被相邻 scan 周期覆盖）
 *     - 短按事件超时（达长按周期）自动清除，防陈旧事件误触发
 *     - 5 键全覆盖（原库 key_clear_all_state 仅清前 4 键，不在本封装提供 all_clear）
 */

#define MENU_KEY_RELEASE_LEVEL    (GPIO_HIGH)
#define MENU_KEY_SHOCK_PERIOD_MS  (10u)
#define MENU_KEY_LONG_PERIOD_MS   (1000u)

static const gpio_pin_enum keyPins[MENU_KEY_COUNT] = {MENU_KEY1_PIN, MENU_KEY2_PIN, MENU_KEY3_PIN, MENU_KEY4_PIN, MENU_KEY5_PIN};

#include "menuKeyStateMachineImpl.h"
