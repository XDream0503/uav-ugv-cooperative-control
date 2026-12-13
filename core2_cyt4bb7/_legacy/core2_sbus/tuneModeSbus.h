#ifndef _TUNE_MODE_SBUS_H_
#define _TUNE_MODE_SBUS_H_

#include "zf_common_typedef.h"

/* SBUS 遥控模式专用模块。
 * 由 core0Loop.c 在 MOTOR_TUNE_MODE == MOTOR_TUNE_SBUS 时调用，
 * 完整接管 SBUS 帧解析、CH5 安全锁、蜂鸣器、PID 控制链与显示。
 * 公共调度（PIT 初始化、initReadyFlag、debug/display 计时）仍由 core0Loop.c 负责。
 */
void tuneModeSbusInit(void);          /* processInit 末尾调用一次 */
void tuneModeSbusPit500us(void);      /* pitProcess0 中调用，已假设 currentSenseSample 与 motorControlUpdateCurrentFeedback 已执行 */
void tuneModeSbusWhile(void);         /* whileProcess 中调用，处理 SBUS 帧与 printf 输出 */
void tuneModeSbusDisplayInit(void);   /* tuneDisplayInit 内调用，自己完成 ips114_init/字体/全部字符串 */
void tuneModeSbusDisplayUpdate(void); /* tuneDisplayUpdate 内调用 */
void tuneModeSbusDebugSend(void);     /* debugSendMotorData 内调用，当前 SBUS 模式无 WiFi 调试通道 */

#endif
