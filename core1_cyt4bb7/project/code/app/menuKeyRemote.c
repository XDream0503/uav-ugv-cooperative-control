#include "menuKeyRemote.h"

/*
 * core1 远程按键源实现。事务KVM router在前台通过menuKeyRemoteInject投递，
 * 本模块只拥有按键锁存与超时，供菜单handler用menuKeyGetState/Clear消费。
 *
 * 与 core0 menuKey 的差异: 不读 GPIO、不消抖(生产端已消抖识别), 只 seq 去重 + 锁存 + 超时。
 * 与 core0 一致: 短按锁存至 Clear; 长按消费后置等释放; 短按超时自动清除防陈旧。
 */

#define MENU_KEY_LONG_PERIOD_MS (1000u) /* 短按锁存超时(与 core0 一致), 防陈旧事件 */

static volatile uint32_t scanPeriodMs = 0u;
static volatile menuKeyStateEnum keyState[MENU_KEY_COUNT];
static volatile uint8_t keyConsumed[MENU_KEY_COUNT]; /* menuKeyClear 显式消费证据 */
static volatile uint32_t shortHoldMs[MENU_KEY_COUNT]; /* 短按锁存已保持时长 */
static volatile uint8_t linkUpCache = 0u;             /* 最近读到的 core0 链路在线标志 */
static volatile uint8_t controlActiveCache = 0u;      /* core0 远程模式正操控 core1(决定绿/红边框) */
static volatile uint8_t core2LinkLostCache = 0u;      /* core1 cm_7_0 观测到的 core2 链路断联标志 */

void menuKeyInit(uint32_t periodMs)
{
    if (periodMs == 0u) periodMs = 1u;
    scanPeriodMs = periodMs;
    for (uint8_t i = 0u; i < (uint8_t) MENU_KEY_COUNT; i++)
    {
        keyState[i] = MENU_KEY_RELEASE;
        shortHoldMs[i] = 0u;
    }
    linkUpCache = 0u;
    controlActiveCache = 0u;
    core2LinkLostCache = 0u;
}

void menuKeyScan(void)
{
    /* 短按锁存超时清除(与 core0 menuKey 同语义): 短按事件长时间未被消费自动失效。 */
    for (uint8_t i = 0u; i < (uint8_t) MENU_KEY_COUNT; i++)
    {
        if (keyState[i] == MENU_KEY_SHORT_PRESS)
        {
            shortHoldMs[i] += scanPeriodMs;
            if (shortHoldMs[i] >= MENU_KEY_LONG_PERIOD_MS)
            {
                keyState[i] = MENU_KEY_RELEASE;
                shortHoldMs[i] = 0u;
            }
        }
    }

}

uint8_t menuKeyRemoteInject(uint8_t keyId, uint8_t state)
{
    if ((keyId >= (uint8_t) MENU_KEY_COUNT) ||
        ((state != (uint8_t) MENU_KEY_SHORT_PRESS) &&
         (state != (uint8_t) MENU_KEY_LONG_PRESS)) ||
        (keyState[keyId] != MENU_KEY_RELEASE))
    {
        return 0u;
    }
    keyState[keyId] = (menuKeyStateEnum) state;
    shortHoldMs[keyId] = 0u;
    keyConsumed[keyId] = 0u;
    return 1u;
}

uint8_t menuKeyRemoteTakeConsumed(uint8_t keyId)
{
    uint8_t consumed;
    if (keyId >= (uint8_t) MENU_KEY_COUNT) return 0u;
    consumed = keyConsumed[keyId];
    keyConsumed[keyId] = 0u;
    return consumed;
}

void menuKeyRemoteRevoke(void)
{
    uint8_t i;
    for (i = 0u; i < (uint8_t) MENU_KEY_COUNT; i++)
    {
        keyState[i] = MENU_KEY_RELEASE;
        shortHoldMs[i] = 0u;
        keyConsumed[i] = 0u;
    }
}

void menuKeyRemoteSetLinkState(uint8_t linkUp, uint8_t controlActive,
    uint8_t core2LinkLost)
{
    linkUpCache = linkUp ? 1u : 0u;
    controlActiveCache = controlActive ? 1u : 0u;
    core2LinkLostCache = core2LinkLost ? 1u : 0u;
}

menuKeyStateEnum menuKeyGetState(menuKeyIndexEnum k)
{
    if (k >= MENU_KEY_COUNT) return MENU_KEY_RELEASE;
    return keyState[k];
}

void menuKeyClear(menuKeyIndexEnum k)
{
    if (k >= MENU_KEY_COUNT) return;
    /* 远程事件无"按住"概念(每个事务事件单次投递)，消费即清。 */
    if (keyState[k] != MENU_KEY_RELEASE) keyConsumed[k] = 1u;
    keyState[k] = MENU_KEY_RELEASE;
    shortHoldMs[k] = 0u;
}

uint8_t menuKeyRemoteLinkUp(void)
{
    return linkUpCache;
}

uint8_t menuKeyRemoteControlActive(void)
{
    return controlActiveCache;
}

uint8_t menuKeyRemoteCore2LinkLost(void)
{
    return core2LinkLostCache;
}
