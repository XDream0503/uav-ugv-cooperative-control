#ifndef _CONFIG_FLIGHT_CONTROL_DEFAULTS_H_
#define _CONFIG_FLIGHT_CONTROL_DEFAULTS_H_

/*
 * core0 flightParams 运行时可调默认值。
 *
 * 量纲约定：角度 rad；角速度 rad/s；油门 %；控制量 pp；高度 mm；
 * 低通 alpha 属 (0,1]，alpha >= 1.0f 表示不启用 LPF。
 * 本头只放会进入 flightParams RAM 镜像 / 菜单 / flash 的默认值与运行时钳位边界。
 */

/* ---- 油门（%）---- */
#define PID_FLIGHT_BASE_THROTTLE_PCT (19.0f)
#define PID_FLIGHT_THROTTLE_PCT_MIN  (1.0f)
#define PID_FLIGHT_THROTTLE_PCT_MAX  (85.0f)

/* ---- 角度参考（rad，无位置环修正时的基准）---- */
#define PID_FLIGHT_PITCH_REF_RAD (0.0f)
#define PID_FLIGHT_ROLL_REF_RAD  (0.0f)

/* ---- 角度外环 PID（周期 3ms；输入角度 rad -> 输出目标角速度 rad/s）---- */
#define PID_FLIGHT_PITCH_ANGLE_KP           (5.5f)
#define PID_FLIGHT_PITCH_ANGLE_KI           (0.0f)
#define PID_FLIGHT_PITCH_ANGLE_KD           (0.0f)
#define PID_FLIGHT_PITCH_ANGLE_INTEGRAL_MAX (1.0f)
#define PID_FLIGHT_PITCH_ANGLE_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_ROLL_ANGLE_KP           (5.5f)
#define PID_FLIGHT_ROLL_ANGLE_KI           (0.0f)
#define PID_FLIGHT_ROLL_ANGLE_KD           (0.0f)
#define PID_FLIGHT_ROLL_ANGLE_INTEGRAL_MAX (1.0f)
#define PID_FLIGHT_ROLL_ANGLE_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_RATE_CMD_LIMIT_PITCH (1000.0f)
#define PID_FLIGHT_RATE_CMD_LIMIT_ROLL  (1000.0f)

/* ---- 角速度内环 PID（周期 1ms；输入角速度 rad/s -> 输出控制量 pp）---- */
#define PID_FLIGHT_PITCH_RATE_KP           (3.80000019f)
#define PID_FLIGHT_PITCH_RATE_KI           (0.00899999961f)
#define PID_FLIGHT_PITCH_RATE_KD           (14.0f)
#define PID_FLIGHT_PITCH_RATE_INTEGRAL_MAX (5.5f)
#define PID_FLIGHT_PITCH_RATE_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_ROLL_RATE_KP           (3.80000019f)
#define PID_FLIGHT_ROLL_RATE_KI           (0.00899999961f)
#define PID_FLIGHT_ROLL_RATE_KD           (14.0f)
#define PID_FLIGHT_ROLL_RATE_INTEGRAL_MAX (5.5f)
#define PID_FLIGHT_ROLL_RATE_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_YAW_RATE_REF_RAD_S    (0.0f)
#define PID_FLIGHT_YAW_RATE_KP           (15.0f)
#define PID_FLIGHT_YAW_RATE_KI           (0.0f)
#define PID_FLIGHT_YAW_RATE_KD           (0.0f)
#define PID_FLIGHT_YAW_RATE_INTEGRAL_MAX (5.0f)
#define PID_FLIGHT_YAW_RATE_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_PITCH_RATE_FF (0.0f)
#define PID_FLIGHT_ROLL_RATE_FF  (0.0f)

#define PID_FLIGHT_CTRL_LIMIT_PCT_PITCH (30.0f)
#define PID_FLIGHT_CTRL_LIMIT_PCT_ROLL  (30.0f)
#define PID_FLIGHT_CTRL_LIMIT_PCT_YAW   (15.0f)

/* ---- IMU 角速度低通（内环反馈用；Mahony 仍用 raw gyro）---- */
#define GYRO_LPF_ALPHA (1.0f)

/* ---- 姿态安全保护（超限进 PROTECTED）---- */
#define POSTURE_SAFE_PITCH_MIN_RAD  (-1.5f)
#define POSTURE_SAFE_PITCH_MAX_RAD  (1.5f)
#define POSTURE_SAFE_ROLL_MIN_RAD   (-1.5f)
#define POSTURE_SAFE_ROLL_MAX_RAD   (1.5f)
#define POSTURE_SAFE_GYRO_MAX_RAD_S (50.0f)

/* ---- 定高双环（位置环 + 速度环）---- */
#define ALTITUDE_HOLD_TARGET_MM   (1700u)
#define ALTITUDE_HOLD_DIST_MIN_MM (50u)
#define ALTITUDE_HOLD_DIST_MAX_MM (4000u)
#define ALTITUDE_HOLD_TIMEOUT_MS  (1000u)

#define ALTITUDE_HOLD_VEL_LPF_ALPHA (0.1f)

#define ALTITUDE_HOLD_POS_KP           (0.85f)
#define ALTITUDE_HOLD_POS_KI           (0.0f)
#define ALTITUDE_HOLD_POS_KD           (0.0f)
#define ALTITUDE_HOLD_POS_INTEGRAL_MAX (1.0f)
#define ALTITUDE_HOLD_POS_DLPF_ALPHA   (1.0f)

#define ALTITUDE_HOLD_VEL_KP           (0.016f)
#define ALTITUDE_HOLD_VEL_KI           (0.000299999985f)
#define ALTITUDE_HOLD_VEL_KD           (0.016f)
#define ALTITUDE_HOLD_VEL_INTEGRAL_MAX (15.0f)
#define ALTITUDE_HOLD_VEL_DLPF_ALPHA   (1.0f)
#define ALTITUDE_HOLD_VEL_FF           (0.0f)

#define ALTITUDE_HOLD_OFFSET_LIMIT_PCT (25.0f)
#define ALTITUDE_HOLD_VEL_CMD_LIMIT    (500000.0f)

/* ---- 视觉定点调试开关与空地系统默认模式 ---- */
#define FLIGHT_VISION_POS_ERR_ENABLE (1u)
#define FLIGHT_SYSTEM_MODE_DEFAULT   (2u)
#define FLIGHT_SYSTEM_MODE_FORCE_DEFAULT_ON_BOOT (0u)
/* ---- 位置外环（像素误差 -> 物理速度目标 m/s）---- */
#define PID_FLIGHT_POS_X_KP           (0.007f)
#define PID_FLIGHT_POS_X_KI           (0.0f)
#define PID_FLIGHT_POS_X_KD           (0.0f)
#define PID_FLIGHT_POS_X_INTEGRAL_MAX (1.0f)
#define PID_FLIGHT_POS_X_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_POS_Y_KP           (0.007f)
#define PID_FLIGHT_POS_Y_KI           (0.0f)
#define PID_FLIGHT_POS_Y_KD           (0.0f)
#define PID_FLIGHT_POS_Y_INTEGRAL_MAX (1.0f)
#define PID_FLIGHT_POS_Y_DLPF_ALPHA   (1.0f)

/* ---- 速度内环（物理速度目标 m/s -> 角度修正 rad）---- */
#define PID_FLIGHT_POS_VX_KP           (0.91f)
#define PID_FLIGHT_POS_VX_KI           (0.0f)
#define PID_FLIGHT_POS_VX_KD           (1.6f)
#define PID_FLIGHT_POS_VX_INTEGRAL_MAX (0.1f)
#define PID_FLIGHT_POS_VX_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_POS_VY_KP           (0.91f)
#define PID_FLIGHT_POS_VY_KI           (0.0f)
#define PID_FLIGHT_POS_VY_KD           (1.6f)
#define PID_FLIGHT_POS_VY_INTEGRAL_MAX (0.1f)
#define PID_FLIGHT_POS_VY_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_POS_VEL_CMD_LIMIT   (4.0f)
#define PID_FLIGHT_POS_ANGLE_LIMIT_RAD (1.0f)

/* KF 速度失效降级：速度环周期 9ms，17 tick 覆盖 150ms。 */
#define PID_FLIGHT_KF_INVALID_FREEZE_MS    (150u)
#define PID_FLIGHT_KF_INVALID_FREEZE_TICKS (17u)

/* ---- 姿态补偿（位置误差 errComp = err - K*物理倾角）----
 * 默认值取自当前上板完赛基线，X/Y沿用既有物理轴极性。 */
#define PID_FLIGHT_POS_ATT_COMP_X_GAIN_PX_PER_RAD (180.722222f)
#define PID_FLIGHT_POS_ATT_COMP_Y_GAIN_PX_PER_RAD (-180.722222f)

/* ---- 偏航角度环（^ 朝向对准）---- */
#define PID_FLIGHT_YAW_ANGLE_KP           (5.6f)
#define PID_FLIGHT_YAW_ANGLE_KI           (0.0f)
#define PID_FLIGHT_YAW_ANGLE_KD           (0.0f)
#define PID_FLIGHT_YAW_ANGLE_INTEGRAL_MAX (1.0f)
#define PID_FLIGHT_YAW_ANGLE_DLPF_ALPHA   (1.0f)

#define PID_FLIGHT_YAW_RATE_CMD_LIMIT (3.0f)

/* ---- 运动前馈接口（车辆运动指令 -> 飞机从动）---- */
#define FLIGHT_MOTION_VEL_FF_VX_TO_FWD   (0.396000117f)
#define FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT (0.396000117f)
/* core0 物理右向速度目标与外部 MOTION vy 语义桥接；协议 vy 仍保持右向为正。 */
#define FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT_SIGN (-1.0f)
#define FLIGHT_MOTION_FF_VX_TO_PITCH (0.0294999965f)
#define FLIGHT_MOTION_FF_VY_TO_ROLL  (0.0294999965f)
#define FLIGHT_MOTION_FF_WZ_TO_YAW   (0.456f)
#define FLIGHT_MOTION_FF_VX_DIFF_LIMIT_MPS2 (10.0f)
#define FLIGHT_MOTION_FF_VY_DIFF_LIMIT_MPS2 (10.0f)
#define FLIGHT_MOTION_FF_VX_DIFF_LPF_ALPHA  (0.1f)
#define FLIGHT_MOTION_FF_VY_DIFF_LPF_ALPHA  (0.1f)
/* 底盘转心 -> 飞机期望投影的偏置，前/右为正，wz 偏航时生成切向速度前馈。 */
#define FLIGHT_MOTION_YAW_ORBIT_OFFSET_FWD_M   (0.0f)
#define FLIGHT_MOTION_YAW_ORBIT_OFFSET_RIGHT_M (0.0f)
#define FLIGHT_MOTION_FF_DIFF_DT_MIN_MS     (5u)
#define FLIGHT_LPF_ALPHA_MIN                (0.001f)
#define FLIGHT_LPF_ALPHA_MAX                (1.0f)

#if (PID_FLIGHT_KF_INVALID_FREEZE_TICKS * 9u < PID_FLIGHT_KF_INVALID_FREEZE_MS) || \
    ((PID_FLIGHT_KF_INVALID_FREEZE_TICKS - 1u) * 9u >= PID_FLIGHT_KF_INVALID_FREEZE_MS)
#error "PID_FLIGHT_KF_INVALID_FREEZE_TICKS must equal ceil(FREEZE_MS / 9ms)"
#endif

#endif /* _CONFIG_FLIGHT_CONTROL_DEFAULTS_H_ */
