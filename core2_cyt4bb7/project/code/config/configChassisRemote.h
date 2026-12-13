#ifndef _CONFIG_CHASSIS_REMOTE_H_
#define _CONFIG_CHASSIS_REMOTE_H_

/*
 * core2 LoRa 映射、NAV 回放与蜂鸣时长默认值。
 * LoRa V/Wz/死区与 NAV 纠正参数会进入 chassisParams，链路/按键/蜂鸣时长为静态项。
 */

#define LORA_STICK_RANGE      (2000)
#define LORA_STICK_DEADZONE   (80)
#define LORA_V_MAX_MPS        (1.60000014f)
#define LORA_WZ_MAX_RADPS     (7.0f)
#define LORA_VX_INPUT_DIR     (+1.0f)
#define LORA_VY_INPUT_DIR     (+1.0f)
#define LORA_WZ_INPUT_DIR     (+1.0f)
#define LORA_LINK_TIMEOUT_MS  (500u)
#define LORA_KEY_S4_INDEX     (2u)
#define LORA_KEY_S3_INDEX     (3u)
#define LORA_POLL_BYTE_BUDGET (64u)
#define LORA_CHORD_DEBOUNCE_MS        (30u)  /* 模式4本地解锁确认 */
#define LORA_LINKED_CHORD_CONFIRM_MS  (200u) /* 模式2/3联机请求确认 */
#define LORA_CHORD_RELEASE_ARM_MS     (30u)  /* 上电/重连/触发后全松重装 */
#define LORA_CHORD_MIN_FRESH_FRAMES   (3u)   /* 候选必须来自至少3个真实新帧 */

#if (LORA_STICK_DEADZONE >= LORA_STICK_RANGE)
#error "LORA_STICK_DEADZONE must be < LORA_STICK_RANGE (stick mapping divides by their difference)"
#endif
#if (LORA_CHORD_DEBOUNCE_MS == 0u)
#error "LORA_CHORD_DEBOUNCE_MS must be > 0"
#endif
#if (LORA_CHORD_DEBOUNCE_MS > 1000u)
#error "LORA_CHORD_DEBOUNCE_MS must be <= 1000"
#endif
#if (LORA_LINKED_CHORD_CONFIRM_MS < LORA_CHORD_DEBOUNCE_MS)
#error "LORA_LINKED_CHORD_CONFIRM_MS must be >= standalone debounce"
#endif
#if (LORA_CHORD_RELEASE_ARM_MS == 0u)
#error "LORA_CHORD_RELEASE_ARM_MS must be > 0"
#endif
#if (LORA_CHORD_MIN_FRESH_FRAMES < 2u)
#error "LORA_CHORD_MIN_FRESH_FRAMES must be >= 2"
#endif

#define NAV_CORRECTION_KP            (0.05f)
#define NAV_CORRECTION_LIMIT         (8.0f)
#define NAV_ERROR_LIMIT_PULSES       (600.0f)
#define NAV_RAMP_FRAMES              (100u)
#define LORA_INIT_VALID_TICKS        (2000u)
#define LORA_LINK_LOST_DISCARD_TICKS (4000u)

#define BEEP_TICKS_SHORT (200u)
#define BEEP_TICKS_LONG  (600u)

#endif /* _CONFIG_CHASSIS_REMOTE_H_ */
