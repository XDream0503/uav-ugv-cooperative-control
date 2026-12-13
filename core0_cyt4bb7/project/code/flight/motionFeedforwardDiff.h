#ifndef _MOTION_FEEDFORWARD_DIFF_H_
#define _MOTION_FEEDFORWARD_DIFF_H_

#include <stdint.h>

/*
 * 运动前馈微分（core0 飞控）：对 MOTION 帧的 vx/vy 速度指令做指令微分（dt 下限保护 + 分轴限幅 +
 * 一阶低通），输出 m/s^2 量纲的 dvx/dvy，供 core0Loop 并入 pitch/roll 角度前馈。
 *
 * 状态机自包含（原内联于 core0Loop.c，前台 whileProcess 调用，非 ISR）：
 *   Init   —— processInit 一次性初始化低通并复位状态。
 *   Update —— 收到新 MOTION 快照时按 rxSeq 边沿求微分；同 seq（无新帧）则衰减。
 *   Reset  —— 链路超时/无运动信号时复位（dvx/dvy 归零、状态清空）。
 *   GetDvX/GetDvY —— 前台读取最新微分值（生产消费同前台，无需 volatile）。
 * 参数（限幅/低通 alpha）取自 flightParams，运行时菜单可调；alpha 区间见 FLIGHT_LPF_ALPHA_MIN/MAX。
 */

void motionFeedforwardDiffInit(void);
void motionFeedforwardDiffApplyParams(void);
void motionFeedforwardDiffReset(void);
void motionFeedforwardDiffUpdate(float vx, float vy, uint32_t rxSeq, uint32_t nowMs);
float motionFeedforwardDiffGetDvX(void);
float motionFeedforwardDiffGetDvY(void);

#endif /* _MOTION_FEEDFORWARD_DIFF_H_ */
