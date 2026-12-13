#ifndef _MENU_KEY_REMOTE_H_
#define _MENU_KEY_REMOTE_H_

#include <stdint.h>

/*
 * core1 cm_7_1 远程按键源 —— 接口与 core0 menuKey 完全一致(menuKeyGetState/Clear),
 * 但按键状态不读本地 GPIO(core1 无物理按键), 而来自事务KVM router:
 *   生产者: core1KvmRouter在前台校验session/epoch/lease后调用menuKeyRemoteInject
 *   消费者: 菜单 handler 调 menuKeyGetState/Clear(与 core0 同语义)
 *
 * 保留 core0 的锁存 + 超时清除语义: 短按事件锁存至 menuKeyClear; 长时间未消费自动清除
 * 防陈旧。生产者已是"消抖识别后的事件"(core0 menuKeyScan 产出), 故本端不再消抖, 只做
 * exactly-once由router负责；本模块只做锁存与超时。
 *
 * 线程模型: menuKeyScan在PIT_CH2 10ms ISR更新超时；Inject/Get/Clear在前台调用，
 * 状态数组volatile跨ISR/前台共享。
 */

typedef enum
{
    MENU_KEY_1 = 0u,
    MENU_KEY_2,
    MENU_KEY_3,
    MENU_KEY_4,
    MENU_KEY_5,
    MENU_KEY_COUNT
} menuKeyIndexEnum;

typedef enum
{
    MENU_KEY_RELEASE = 0u,
    MENU_KEY_SHORT_PRESS,
    MENU_KEY_LONG_PRESS
} menuKeyStateEnum;

/* 初始化: 清状态。periodMs = 调用 menuKeyRemoteTick 的周期(毫秒) */
void menuKeyInit(uint32_t periodMs);

/* tick: PIT ISR 只做本地锁存超时，不读共享内存/DCache。 */
void menuKeyScan(void);

/* 仅由前台 KVM router 调用。 */
uint8_t menuKeyRemoteInject(uint8_t keyId, uint8_t keyState);
uint8_t menuKeyRemoteTakeConsumed(uint8_t keyId);
void menuKeyRemoteRevoke(void);
void menuKeyRemoteSetLinkState(uint8_t linkUp, uint8_t controlActive,
    uint8_t core2LinkLost);

/* 查询/清除按键状态(短按事件保留至 menuKeyClear) —— 与 core0 menuKey 同名同义 */
menuKeyStateEnum menuKeyGetState(menuKeyIndexEnum k);
void menuKeyClear(menuKeyIndexEnum k);

/* core0 链路是否在线(共享内存 linkUp)。菜单据此做断联门控/提示。 */
uint8_t menuKeyRemoteLinkUp(void);

/* core0 是否远程模式正操控 core1(共享内存 controlActive)。菜单据此画绿(被控)/红(未控)边框。 */
uint8_t menuKeyRemoteControlActive(void);

/* core1 cm_7_0 观测到 core2 RS-485 链路断联=1；供 HOME HUD 显示。 */
uint8_t menuKeyRemoteCore2LinkLost(void);

#endif /* _MENU_KEY_REMOTE_H_ */
