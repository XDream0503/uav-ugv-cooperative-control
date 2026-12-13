#ifndef _CONFIG_ALTITUDE_TOF_H_
#define _CONFIG_ALTITUDE_TOF_H_

/*
 * core0 定高 ToF 驱动/facade 编译期参数。
 *
 * 板级芯片型号与 L8CX 通信方式选择仍在 boardConfig.h；本头只放被选 ToF
 * 驱动与 altitudeTof facade 消费的采样、轮询、空间融合和时间域创新门控参数。
 */

/* ---- VL53L1X：单区 30Hz 左右 ---- */
#define ALT_TOF_L1X_SAMPLE_MS        (33u)
#define ALT_TOF_L1X_TIMING_BUDGET_US (33000u)
#define ALT_TOF_L1X_IIC_DELAY        (100u)

/* ---- VL53L8CX：4x4@60Hz，驱动内部融合为单一高度 ---- */
#define ALT_TOF_L8CX_FREQUENCY_HZ         (60u)
#define ALT_TOF_L8CX_IIC_DELAY            (50u)
#define ALT_TOF_POLL_PERIOD_MS            (8u)
#define ALT_TOF_L8CX_MIN_VALID_ZONES      (6u)
#define ALT_TOF_L8CX_OUTLIER_ABS_MM       (120u)
#define ALT_TOF_L8CX_OUTLIER_REL_PERMILLE (180u)
#define ALT_TOF_L8CX_HARD_MIN_MM          (30u)
#define ALT_TOF_L8CX_HARD_MAX_MM          (4000u)

/* ---- ToF facade 通用时间域创新门控 ---- */
#define ALT_TOF_INIT_TIMEOUT_MS   (3000u)
#define ALT_TOF_MAX_SPEED_MM_S    (4000u)
#define ALT_TOF_MIN_STEP_MM       (50u)
#define ALT_TOF_HEALTH_TIMEOUT_MS (200u)
#define ALT_TOF_MIN_TILT_COS      (0.80f)

#if (ALT_TOF_INIT_TIMEOUT_MS == 0u)
#error "ALT_TOF_INIT_TIMEOUT_MS must be > 0"
#endif
#if (ALT_TOF_MAX_SPEED_MM_S == 0u)
#error "ALT_TOF_MAX_SPEED_MM_S must be > 0"
#endif
#if (ALT_TOF_MIN_STEP_MM == 0u)
#error "ALT_TOF_MIN_STEP_MM must be > 0"
#endif

#endif /* _CONFIG_ALTITUDE_TOF_H_ */
