#ifndef _MENU_H_
#define _MENU_H_

#include <stdint.h>

/*
 * core1 cm_7_1 菜单 + 屏幕显示(独占 IPS114; 按键来自核间串口透传, core1 无物理按键)。
 *
 *   远程 KVM 模型: core0 发车页长按切换"按键操控目标"到 core1 后, core0 按键事件经核间
 *   串口透传到 core1, 驱动本菜单。core1 在自己的屏显示发车页/阈值编辑器/参数页, 交互/UI
 *   对齐 core0。UI 分割线/边框颜色表示操控权: 被 core0 操控=绿, 未操控=红。
 *
 *   职责拆分(共享状态/类型/原型见 menuInternal.h):
 *     menu.c        共享状态定义 + 公共 API + 状态机分发 + 链路握手门控
 *     menuModel.c   视觉/规划参数工作副本/默认/热重载到 visionParams + 页表 + flash
 *     menuRender.c  8×16 渲染(发车页全屏信标图 + 阈值双图 + 列表) + 绿/红边框
 *     menuKeyRemote 远程按键源(接口同 core0 menuKey)
 *
 *   core1Loop.c 调度:
 *     processInit  → imageInit + visionParamsLoad + menuInit
 *     pitProcess0  → menuPitTick(PIT_CH2 10ms ISR: menuKeyScan + 刷新计数)
 *     whileProcess → KVM Ingress + menuServiceInput + imageProcess/planning + menuTick + KVM Finalize
 *
 *   上电先 MENU_WAIT_LINK 等 core0 链路在线(menuKeyRemoteLinkUp), 确认后进 MENU_HOME。
 *
 *   按键映射(对齐 core0):
 *     发车页:  K1 进菜单 / K3 进阈值编辑器 / K4 短:保存 长:恢复默认 / (K2/K5 预留)
 *     页列表:  K1 进选项 / K2 下 / K3 上 / K4 回发车页 / K5 保存回发车页
 *     选项列表:K1 进编辑 / K2 下 / K3 上 / K4 回页列表 / K5 保存回发车页
 *     编辑:    K1 +大 / K2 +小 / K3 -小 / K4 -大 / K5 回选项列表
 *     阈值编辑器: K1 +大 / K2 +小 / K3 -小 / K4 -大 / K5 短:切项(Lo/Hi/Exp) 长:保存回发车页
 */

void menuInit(void);    /* ips114+按键源初始化, 同步 visionParams 工作副本, 建页表 */
void menuSetInitHealth(uint8_t failedMask, uint8_t unverifiedMask);
void menuPitTick(void); /* PIT_CH2 10ms ISR: menuKeyScan + 刷新计数(轻量) */
void menuServiceInput(void); /* 前台前段: 链路门控 + 按键状态机，不访问 IPS114/Flash */
void menuRenderInputFeedback(void); /* 同页选择/数值变化的轻量即时反馈，不处理Flash/清屏 */
void menuTick(void);    /* 前台尾段: Flash/反馈/渲染 */
typedef struct
{
    uint32_t tickSeq;
    uint8_t state;
    uint8_t homeReady;
    uint8_t inputReady;
    uint8_t valid;
} menuStatusSnapshotStruct;

void menuGetStatus(menuStatusSnapshotStruct *out);

#endif /* _MENU_H_ */
