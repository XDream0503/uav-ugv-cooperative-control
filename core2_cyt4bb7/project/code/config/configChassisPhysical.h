#ifndef _CONFIG_CHASSIS_PHYSICAL_H_
#define _CONFIG_CHASSIS_PHYSICAL_H_

#include "configCore2Build.h"

/*
 * core2 底盘物理量、静态限幅、滤波与安全保护。
 * 这些宏不进入 chassisParams/flash，改动需重新编译并实车确认。
 */

#define CHASSIS_SPEED_SAMPLE_PERIOD_S (((float) CONTROL_PERIOD_US * (float) SPEED_LOOP_DIVIDER) / 1000000.0f)

#define CHASSIS_WHEEL_RADIUS           (0.05f)
#define CHASSIS_WHEEL_BASE             (0.169f)
#define CHASSIS_WHEEL_TRACK            (0.21f)
#define CHASSIS_ENCODER_PULSES_PER_REV (2385u)
#define CHASSIS_MECANUM_ROLLER_ANGLE_DEG (45u)

#define CHASSIS_RS485_MAX_LINEAR_SPEED_MPS (10.0f)
#define CHASSIS_RS485_MAX_YAW_RATE_RADPS   (50.0f)

#if (CHASSIS_ENCODER_PULSES_PER_REV == 0u)
#error "CHASSIS_ENCODER_PULSES_PER_REV must be > 0"
#endif

#if (CHASSIS_MECANUM_ROLLER_ANGLE_DEG != 45u)
#error "Current chassisMecanum equations assume 45-degree mecanum rollers"
#endif

#define MOTOR_CONTROL_CURRENT_LIMIT              (1000.0f)
#define MOTOR_CONTROL_OUTPUT_LIMIT               (1.0f)
#define MOTOR_CONTROL_SPEED_DERIVATIVE_LPF_ALPHA (0.1f)
#define MOTOR_CONTROL_SPEED_FEEDBACK_LPF_ALPHA   (1.0f)

#define MOTOR_RUNAWAY_SAT_THRESHOLD (0.999f)
#define MOTOR_RUNAWAY_TICKS         (14000u)

#define CHASSIS_ODOM_LPF_ALPHA (0.1f)

#define CURRENT_SENSE_FILTER_COUNT (4u)
#define CURRENT_SENSE_LPF_ALPHA    (0.1f)

#define IMU_SAMPLE_PERIOD_S (0.001f)

#endif /* _CONFIG_CHASSIS_PHYSICAL_H_ */
