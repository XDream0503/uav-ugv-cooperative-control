#ifndef _MOTOR_H_
#define _MOTOR_H_

#include <stdint.h>

/*
 * core0 ESC 驱动：4 路 400Hz Servo PWM（AM32 移植版自动识别为 servo 协议）
 *
 * 实际物理方位映射（用户硬件接线）：
 *   FL → TCPWM_CH11 / P5.2，顺时针
 *   FR → TCPWM_CH12 / P5.3，逆时针
 *   BL → TCPWM_CH09 / P5.0，逆时针
 *   BR → TCPWM_CH10 / P5.1，顺时针
 *
 * ===== 控制接口（百分比油门）=====
 *   闭环控制链路统一使用 motorSetThrottlePercent，输入为百分比（0~100）：
 *     pct <= 0            → 停机（950µs）
 *     0 < pct < 下限      → 抬到 1100µs
 *     下限..100           → 线性映射到 MOTOR_ACTIVE_PULSE_MIN~MAX
 *     pct > 100           → 钳到上限
 *
 * ===== 例外路径 =====
 *   motorInit 内部 arming 与 motorStopAll 直接写 950µs 脉宽，
 *   绕过百分比映射，是上电/急停安全的最后兜底。
 */

#define MOTOR_DUTY_MAX (10000)

#define MOTOR_STOP_PULSE_US       (950u)
#define MOTOR_FULL_PULSE_US       (2000u)
#define MOTOR_ACTIVE_PULSE_MIN_US (1100u)
/* PID 飞控正油门上限：1940µs */
#define MOTOR_ACTIVE_PULSE_MAX_US (1940u)
#define MOTOR_ACTIVE_DUTY_MIN     ((int16_t) (((MOTOR_ACTIVE_PULSE_MIN_US - MOTOR_STOP_PULSE_US) * (uint32_t) MOTOR_DUTY_MAX) / (MOTOR_FULL_PULSE_US - MOTOR_STOP_PULSE_US)))
#define MOTOR_ACTIVE_DUTY_MAX     ((int16_t) (((MOTOR_ACTIVE_PULSE_MAX_US - MOTOR_STOP_PULSE_US) * (uint32_t) MOTOR_DUTY_MAX) / (MOTOR_FULL_PULSE_US - MOTOR_STOP_PULSE_US)))

/* ===== 百分比油门接口 =====
 *   输入：0~100（%），对应脉宽线性映射到 MOTOR_ACTIVE_PULSE_MIN_US ~ MOTOR_ACTIVE_PULSE_MAX_US
 *   特殊值：
 *     pct <= 0            → 停机（950µs）
 *     0 < pct < 实际下限  → 抬到 MOTOR_ACTIVE_PULSE_MIN_US
 *     pct > 上限           → 钳到 MOTOR_ACTIVE_PULSE_MAX_US 等效百分比
 *   钳位逻辑在 motor.c 内部，上层不再重复钳位。
 */
void motorSetThrottlePercent(float flPct, float frPct, float blPct, float brPct);

/* arming 进度 0~100（cm_7_0 无 LCD，进度供跨核调试显示读取） */
extern volatile uint8_t motorArmProgress;

/* arming 进度回调：每步进度更新时调用，供 cm_7_0 把进度写共享内存给 cm_7_1 画进度条。
 * 解耦设计：motor.c 不依赖 coreDataTransfer，由调用方注入。NULL 表示不回调。 */
typedef void (*motorArmProgressCb)(uint8_t progress);

/* ===== 生命周期 ===== */
void motorInit(motorArmProgressCb onProgress); /* 阻塞 ~5s arming（1050→950 扫描 + 3s 保持），无 LCD */
void motorStopAll(void); /* 全部输出停机脉宽 (950µs) */

#endif /* _MOTOR_H_ */
