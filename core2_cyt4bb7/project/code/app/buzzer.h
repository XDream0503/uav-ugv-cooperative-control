#ifndef _BUZZER_H_
#define _BUZZER_H_

#include <stdint.h>

/*
 * core2 蜂鸣器单一所有者库（代飞机鸣叫——无人机无蜂鸣器，借车载 BEEP_PIN=P07_2）。
 *   本模块是 BEEP_PIN 的唯一写者：仅此处 gpio_init/gpio_high/gpio_low。其余模块（loraNavControl
 *   事件确认音、motorControl 失控锁定、core0Loop 模式/命令码）只经下方 API 提交"请求"，绝不直写 BEEP，
 *   消除原先三模块各自直写 + 依赖调用顺序的隐式仲裁与冗余双写竞态。
 *
 *   显式优先级仲裁器（buzzerTick 内单点判定，每拍恰写一次）：
 *     1. runaway（失控锁定，buzzerSetRunaway）：常鸣，最高优先（覆盖一切）。
 *     2. WARN：必需链路/缓降急促告警，不能被操作确认音覆盖。
 *     3. HW_INIT_FAIL：Core2本地显示初始化故障节奏。
 *     4. event：被高优先级覆盖时暂停剩余时长，解除后续播。
 *     5. 其它pattern。
 *   无 runaway/event 且 pattern=SILENT → gpio_low（静默）。
 *
 *   pattern 码值 = CHASSIS_LINK_BUZZER_*（SILENT/1HZ/LONG/3S/WARN/ARMED_IDLE/WAITING/THREE_BEEPS，
 *   core0 takeoffSequencer 产 → core1 中转 RS-485 sysByte → core2 播放）+ core2 本地扩展码
 *   LORA_IDLE(=8，超 sysByte 3-bit，仅 MODE4 本地置、不经传输)。
 *
 *   调用约定（不变量）：所有 API 仅在 cm_7_0 PIT 上下文（pitProcess0 / loraNavControlPit500us）调用，
 *   单上下文 → 内部状态无需 volatile。buzzerInit 在 processInit（ISR 启动前）调，恰一次。
 *   buzzerTick 每 500µs 调恰一次（PRODUCTION 与 TUNE 均调，使失控常鸣两态都生效）。
 */

void buzzerInit(void);                     /* 初始化 BEEP GPIO（唯一所有者）并复位仲裁状态 */
void buzzerSetPattern(uint8_t code);       /* 设模式/命令码(CHASSIS_LINK_BUZZER_*)；码变化即重置节奏相位 */
void buzzerBeepEvent(uint16_t durationTicks); /* 请求一次性事件确认音 N 拍（覆盖 pattern；500µs/拍）*/
void buzzerSetRunaway(uint8_t active);     /* 设失控锁定态（传 motorControlIsRunawayLatched()）：常鸣最高优先 */
void buzzerSetHardwareInitFault(uint8_t active); /* 独立本机故障请求，不与WARN共用pattern码 */
void buzzerTick(void);                     /* 500µs：优先级仲裁后写 BEEP_PIN 恰一次（唯一写者）*/

#define CHASSIS_LINK_BUZZER_HW_INIT_FAIL (9u)

#endif /* _BUZZER_H_ */
