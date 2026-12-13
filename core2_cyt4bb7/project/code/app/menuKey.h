#ifndef _MENU_KEY_H_
#define _MENU_KEY_H_

#include <stdint.h>

/*
 * core2 板载按键扫描封装（移植自 core0 cm_7_1 menuKey，状态机版）
 *
 *   替代原 keyInput 边沿驱动：提供 短按 / 长按 区分 + 锁存 + 超时清 + 等释放。
 *   实现：
 *     - 5 路 GPIO 直读（pinMap.h KEY_INPUT_KEYx_PIN）+ 周期消抖
 *     - 短按 / 长按 区分（释放时根据持续时长判定）
 *     - 短按锁存：短按事件保留至 menuKeyGetState 读取后由 menuKeyClear 清除
 *     - 短按长时间未消费时自动超时清除（防陈旧事件误触发）
 *     - 长按消费(menuKeyClear)后置"等释放"：按住期间不再重复触发，必须物理释放后才允许下一次事件
 *
 *   引脚顺序：core2 主板 KEY_1=P19_4，KEY_2..5=P20_0..P20_3（与 coreT1/coreT2 反向，
 *   也与 core0 menuKey 的 KEY_1=P20_3 反向）。索引语义见 pinMap.h。
 *
 *   线程模型：
 *     menuKeyScan() 在 PIT ISR 周期调用（core2：500µs PIT ÷KEY_TICK_DIVIDER = 1ms）；
 *     menuKeyGetState/Clear 在前台消费；状态数组 volatile 跨 ISR/前台共享。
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

/* 初始化：配置 GPI 上拉 + 清状态。periodMs = 调用 menuKeyScan 的周期(毫秒) */
void menuKeyInit(uint32_t periodMs);

/* 扫描：在 PIT ISR 周期调用 */
void menuKeyScan(void);

/* 查询按键状态（短按事件保留至 menuKeyClear 调用） */
menuKeyStateEnum menuKeyGetState(menuKeyIndexEnum k);

/* 清除指定按键状态（消费事件） */
void menuKeyClear(menuKeyIndexEnum k);
void menuKeyDiscardUntilRelease(menuKeyIndexEnum k);

#endif /* _MENU_KEY_H_ */
