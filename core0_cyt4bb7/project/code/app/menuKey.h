#ifndef _MENU_KEY_H_
#define _MENU_KEY_H_

#include <stdint.h>

/*
 * core0 cm_7_1 菜单专用按键扫描封装
 *
 *   独立于逆飞 zf_device_key 库，避免修改逆飞原始代码以便后续库同步。
 *   实现：
 *     - 5 路 GPIO 直读（KEY_LIST 引脚）+ 周期消抖
 *     - 短按 / 长按 区分（释放时根据持续时长判定）
 *     - 短按锁存：短按事件保留至 menuKeyGetState 读取后由 menuKeyClear 清除
 *     - 短按长时间未消费时自动超时清除（防止误触发陈旧事件）
 *     - 长按消费(menuKeyClear)后置"等释放"：按住期间不再重复触发，必须物理释放
 *       后才允许下一次事件（防长按操作在按住期间反复触发）
 *
 *   线程模型：
 *     menuKeyScan() 在 PIT ISR 周期调用（10ms）；
 *     menuKeyGetState/Clear 在 whileProcess 前台消费；
 *     状态数组声明 volatile 跨 ISR/前台共享。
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

/* 清除指定按键状态 */
void menuKeyClear(menuKeyIndexEnum k);

/* 丢弃当前事件并禁止重新计时，直到检测到一次物理释放。用于页面切换/安全ACK，
 * 防仍按住的键在新页面重新累计并穿透成菜单或发车动作。 */
void menuKeyDiscardUntilRelease(menuKeyIndexEnum k);

#endif /* _MENU_KEY_H_ */
