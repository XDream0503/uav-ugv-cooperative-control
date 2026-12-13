#ifndef _CONFIG_CORE2_BUILD_H_
#define _CONFIG_CORE2_BUILD_H_

#include <stdint.h>

/*
 * core2 调度时序与编译期模式。
 * 这里的宏不进入 chassisParams/flash，改动需重新编译。
 */

#define SAMPLE_PERIOD_US         (50u)
#define CONTROL_PERIOD_US        (500u)
#define SPEED_LOOP_DIVIDER       (4u)
#define YAW_RATE_LOOP_DIVIDER    (3u)
#define LORA_TICK_DIVIDER        (2u)
#define IPS114_DISPLAY_PERIOD_MS (20u)
#define IPS114_LINE_HEIGHT       (16u)
#define CORE2_IPS114_DISPLAY_DIR IPS114_PORTAIT_180
#define LIGHT_STRIP_SAVE_DELAY_MS (500u)
#define KEY_TICK_DIVIDER         (2u)
#define IMU_TICK_DIVIDER         (2u)

/* RS-485 失链等待阈值：超时后进入模式4本地兜底。 */
#define AG_CAR_RS485_WAIT_MS (2000u)

#define CORE2_BUILD_PRODUCTION (0u)
#define CORE2_BUILD_TUNE       (1u)
#define CORE2_BUILD_MODE       CORE2_BUILD_PRODUCTION

#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE)
#define GLOBAL_PARAM_PERSIST_ENABLE (0u)
#else
#define GLOBAL_PARAM_PERSIST_ENABLE (1u)
#endif

#define MOTOR_TUNE_CASCADE   (0u)
#define MOTOR_TUNE_LORA_TEST (1u)
#define MOTOR_TUNE_CURRENT   (2u)
#define MOTOR_TUNE_OPEN_LOOP (3u)
#define MOTOR_TUNE_MODE      MOTOR_TUNE_CASCADE

#define MOTOR_TUNE_STEP_HIGH       (60.0f)
#define MOTOR_TUNE_STEP_LOW        (20.0f)
#define MOTOR_TUNE_STEP_INTERVAL_S (2.5f)
#define MOTOR_TUNE_OPEN_LOOP_DUTY  (0.15f)
#define MOTOR_TUNE_WHEEL_SELECT    (3u)

#endif /* _CONFIG_CORE2_BUILD_H_ */
