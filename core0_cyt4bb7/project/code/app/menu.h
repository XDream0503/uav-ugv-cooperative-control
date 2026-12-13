#ifndef _MENU_H_
#define _MENU_H_

#include <stdint.h>

/*
 * core0 cm_7_1 菜单 + 屏幕显示（独占 IPS114 + 5 按键 + flash）
 *
 *   职责拆分为五个 TU（共享状态/类型/原型见 menuInternal.h）：
 *     menu.c        共享状态定义 + 公共 API + 状态机分发 + 开机 arming 门控
 *     menuModel.c   参数默认/本地热重载/下发 cm_7_0 + 分页页表构建
 *     menuPersistence.c flash blob/CRC/版本迁移 + 读写/擦除
 *     menuRender.c  8×16 渲染（绘制原语 + 各状态画面）
 *     menuInput.c   按键状态机 handler + 清屏/填充反馈/滚动窗口维护
 *
 *   core1Loop.c 只做调度：
 *     processInit  → imageInit + menuInit
 *     pitProcess0  → menuPitTick（PIT_CH2 10ms ISR：key_scanner + 计数。
 *                    注意 PIT_CH0/CH1 是 cm_7_0 飞控独占的同片 TCPWM0 定时器，
 *                    cm_7_1 必须用 PIT_CH2，复用 CH1 会跨核争用导致按键节拍失准）
 *     whileProcess → menuServiceInput + imageProcess/publishVisionError + menuTick
 *
 *   按键映射：
 *     发车页短按: K1 进菜单 / K2 标定(成功后自动持久化) / K3 进阈值编辑器 /
 *              K4 短:手动保存全部参数(绿屏反馈) 长:清空恢复默认(红屏反馈) / K5 短:发车 长(飞行态):回待机
 *     发车页长按: K1 直达 Core1 / K2 直达 Core3 阈值页 / K3 直达 Core4 阈值页；远端 K1 长按返回 Core0
 *     页列表:  K1 进入选项 / K2 下 / K3 上 / K4 回发车页 / K5 保存回发车页
 *     选项列表:K1 进入编辑 / K2 下 / K3 上 / K4 回页列表 / K5 保存回发车页
 *     编辑:    K1 +大 / K2 +小 / K3 -小 / K4 -大 / K5 保存回选项列表
 *     阈值编辑器: K1 +大 / K2 +小 / K3 -小 / K4 -大 / K5 短:切项(Lo/Hi/Exp) 长:保存回发车页
 *   开机 ESC arming 期间显示进度条并忽略按键；当前调试配置在飞行中保持屏显。
 */

/* 视觉误差调参（菜单可调，供 core1Loop publishVisionError 计算误差读取）。
 * 与原 configVision.h 宏一一对应，运行时可改 + flash 持久化。
 * 仅在前台 whileProcess 上下文访问（菜单编辑 + 误差发布同线程），无需 volatile。 */
typedef struct
{
    float targetCenterX;  /* ^ 目标像素中点 X (0..MT9V03X_W-1) */
    float targetCenterY;  /* ^ 目标像素中点 Y (0..MT9V03X_H-1) */
    float targetAngleRad; /* ^ 期望朝向参考角 rad */
    float errXSign;       /* errX 极性 (±1) */
    float errYSign;       /* errY 极性 (±1) */
    float yawErrSign;     /* yawErr 极性 (±1) */
    float deadzoneEnterPct; /* 施密特大圆(进入,转高)直径占图像高%，须 > exit */
    float deadzoneExitPct;  /* 施密特小圆(退出,归零)直径占图像高% */
    float lostFreezeMs;     /* 目标丢失后冻结最后输出误差的时间 ms */
    float lostExtrapDiameterPx; /* 目标丢失外推圆直径 px（沿最后视向投影找回目标）*/
} visionTuningStruct;

/* 生命周期 */
void menuInit(void);        /* ips114+key 初始化、加载默认/flash、推参数给 cm_7_0、握手 */
void menuSetInitHealth(uint8_t failedMask, uint8_t unverifiedMask);
void menuPitTick(void);     /* PIT_CH2 10ms ISR：key_scanner + 刷新计数（轻量） */
void menuServiceInput(void); /* 前台前段：门控 + 按键状态机；不访问 IPS114/Flash */
void menuTick(void);        /* 前台尾段：Flash/反馈/渲染服务 */
void menuGetVisionTuning(visionTuningStruct* out);

#endif /* _MENU_H_ */
