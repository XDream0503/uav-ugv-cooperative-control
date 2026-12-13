#ifndef _CONFIG_FLIGHT_TIMING_H_
#define _CONFIG_FLIGHT_TIMING_H_

/*
 * core0 飞控调度编译期锁定项。
 *
 * 这些宏与 ISR 分频、控制环节拍绑定，不进入 flightParams、menu 或 flash；
 * 改动前须同步检查所有派生周期。
 */

#define PID_FLIGHT_CASCADE_DIV        (3u)                     /* 相邻级联控制环统一三分频 */
#define PID_FLIGHT_ANGLE_LOOP_DIV     (PID_FLIGHT_CASCADE_DIV) /* 角速度内环 -> 角度外环 (1ms*3=3ms) */
#define PID_FLIGHT_POS_VEL_LOOP_DIV   (PID_FLIGHT_CASCADE_DIV) /* 姿态角环 -> 物理速度环 (3ms*3=9ms) */
#define PID_FLIGHT_POS_LOOP_DIV       (PID_FLIGHT_CASCADE_DIV) /* 物理速度环 -> 视觉位置环 (9ms*3=27ms) */
#define PID_FLIGHT_YAW_ANGLE_LOOP_DIV (PID_FLIGHT_CASCADE_DIV) /* 偏航角速度内环 -> 偏航角度环 (1ms*3=3ms) */
#define ALTITUDE_HOLD_OUTER_DIV       (3u)                     /* 定高速度环 -> 位置环分频 */

#endif /* _CONFIG_FLIGHT_TIMING_H_ */
