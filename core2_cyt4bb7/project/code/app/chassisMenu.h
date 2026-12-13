#ifndef _CHASSIS_MENU_H_
#define _CHASSIS_MENU_H_

/*
 * core2 调参/发车菜单（cm_7_0，PRODUCTION 大类）公共 API。仿 core0 menu.c。
 *
 * 单核：菜单与控制同核(cm_7_0)，菜单只编辑私有 working copy；提交、保存和恢复默认
 * 均通过 core2Runtime 语义命令完成，不直接持有活动参数或 Flash 后端。
 * 操作：5 键(KEY_1..5) 状态机 发车页/页列表/选项列表/编辑；8×16 渲染防闪烁。
 * 参数：速度/电流/yaw PID + LoRa 映射 + 导航 + 灯条亮度；运行源由 carRunState 显示，不在菜单本地切换。
 *
 * 集成(core0Loop.c, PRODUCTION)：
 *   processInit  → chassisMenuInit()（在 chassisParamsInit + 控制 owner init 之后）
 *   pitProcess0  → chassisMenuPitTick()（按键扫描/反馈/亮度保存倒计时，1ms轻量节拍）
 *   whileProcess → chassisMenuInputTick()（前台按键/状态，不触屏）
 *                → chassisMenuRenderTick()（前台渲染，displayFlag 节流）
 */

#include <stdint.h>

void chassisMenuInit(void);
void chassisMenuSetInitHealth(uint8_t failedMask, uint8_t unverifiedMask);
void chassisMenuPitTick(void);  /* ISR 1ms：按键扫描 + 计时器递减，不触屏/不写Flash */
void chassisMenuInputTick(void); /* 前台：按键/页面状态，不触碰IPS114或Flash */
void chassisMenuRenderTick(uint8_t displayDue); /* 前台：渲染(displayDue=20ms到点) */
void chassisMenuServiceDeferred(void); /* 前台尾部：显式动作及亮度合并保存 */

#endif /* _CHASSIS_MENU_H_ */
