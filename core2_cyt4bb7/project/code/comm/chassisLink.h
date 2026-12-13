#ifndef _CHASSIS_LINK_H_
#define _CHASSIS_LINK_H_

#include <stdint.h>

#include "chassisLinkProtocol.h"
#include "paramSyncGlobal.h"

/*
 * core2 ↔ core1 RS-485 链路层（基于 THVD1450 帧层）
 *
 *   遥测 core2→core1（MSG_TELEMETRY，请求-应答）：编码器正解算实速 vx/vy + 陀螺 yawRate + 状态字。
 *   遥控 core1→core2（MSG_COMMAND，前台解析）：目标 vx/vy(m/s)/wz(rad/s) + 指令字（非遥控模式消费）。
 *
 *   payload[0] = 消息类型；其后为小端 float32 + 状态/指令字节（手填，不用 PackFloats 以容纳类型字节）。
 *   收发经 thvd1450SendBytes / thvd1450ReadFrame（payload 级），半双工 DE 由 THVD1450 自管理。
 */

/* core2 本地扩展码：超出 sysByte 3-bit(0-7) 范围，仅本核 MODE4 直接置(不经 RS-485 传输，core0/core1 不产生此码)。
 * 注意：经 CHASSIS_LINK_SYS_BUZZER_MASK(0x07) 提取的链路码永远 ≤7，不会取到 8，二者无冲突。 */
#define CHASSIS_LINK_BUZZER_LORA_IDLE  (8u) /* 模式4 本地 LoRa 兜底提示：0.5Hz 每 2s 响 150ms(人耳可辨别，非告警) */

/* 解析出的遥控指令（非遥控模式下作为运动指令源） */
typedef struct
{
    float vx;        /* 目标前向速度 m/s */
    float vy;        /* 目标右向速度 m/s */
    float wz;        /* 目标角速度 rad/s */
    uint8_t cmd;     /* 指令位（CHASSIS_LINK_CMD_*） */
    uint8_t sysByte; /* sysByte（CHASSIS_LINK_SYS_*：控制源 + 蜂鸣码，core0 下发覆盖本地源） */
    uint8_t fresh;   /* 1=本次 Poll 收到新指令帧 */
    uint32_t ageMs;  /* 距上次有效指令的毫秒数（超时判链路丢失） */
} chassisLinkCommandStruct;

/* sysByte 解读 helper（供 core0Loop 决策控制源/蜂鸣） */
#define CHASSIS_LINK_CMD_SOURCE_IS_LORA(c)  (((c).sysByte & CHASSIS_LINK_SYS_SOURCE_LORA) ? 1u : 0u)
#define CHASSIS_LINK_CMD_BUZZER(c)          (uint8_t)(((c).sysByte >> CHASSIS_LINK_SYS_BUZZER_SHIFT) & CHASSIS_LINK_SYS_BUZZER_MASK)

void chassisLinkInit(void);

/* 收到有效命令后发送遥测应答：vx/vy(实速 m/s)、yawRate(rad/s)、status 状态位。半双工阻塞发送。 */
void chassisLinkSendTelemetry(float vx, float vy, float yawRate, uint8_t status);

/* 发送 LoRa 遥控值 vx/vy(m/s)/wz(rad/s)(LORA_LINKED 应答, 供 core1→core0 无人机前馈)
 * + remoteTakeoffReq(模式3 LoRa S3+S4 请求)及姿态故障事实。
 * payload 14 字节=[0x03|3×float|flags(bit0=req, bit1=attitude fault)]。
 * 透传控制核按本地参数实际应用的遥控目标值(非实速)。半双工阻塞发送。 */
void chassisLinkSendLoraMotion(float vx, float vy, float wz,
    uint8_t remoteTakeoffReq, uint8_t attitudeFault);

/* 前台轮询：排空 RX、解析 MSG_COMMAND 帧，更新内部遥控指令快照。 */
void chassisLinkPoll(void);

/* 1ms 调用：链路年龄计时（供超时判定）。 */
void chassisLinkTickMs(void);

/* 读取最近一次遥控指令快照（非遥控模式消费）。 */
void chassisLinkGetCommand(chassisLinkCommandStruct* out);

/* 最近一次 chassisLinkPoll 是否收到有效 MSG_COMMAND（请求-应答：core1 发命令作"请求"，
 * core2 据此回一帧应答，避免半双工总线碰撞）。1=本轮收到，0=未收到。 */
uint8_t chassisLinkCommandReceived(void);

/* 485 链路是否活跃（近期收到过 core1 帧，未超时）。 */
uint8_t chassisLinkIsAlive(void);

/* core1 经 RS-485 cmd bit4 转告的"core0 核间链路活"。485 失链时返回 0（不信陈旧位）。
 * 供 core2 等待屏全链路门控（等 core0+core1）+ 全通蜂鸣三声边沿检测。 */
uint8_t chassisLinkGetCore0Alive(void);
uint8_t chassisLinkGetParamGlobalState(paramSyncGlobalState *state);
void chassisLinkSetParamGlobalRequest(const paramSyncGlobalRequest *request,
    uint8_t valid);

#include "configCore2Build.h" /* CORE2_BUILD_MODE */
#if defined(CY_CORE_CM7_0) && (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
/* cm_7_0 生产态镜像实现专用：whileProcess 把 cm_7_1 经共享内存发布的命令快照刷新到本地镜像。
 * 仅在 commToControl.magic 有效时调用。 */
#include "coreDataTransfer.h"
void chassisLinkMirrorApply(const commToControlStruct* s);
void chassisLinkMirrorInvalidate(void);
#endif

#endif /* _CHASSIS_LINK_H_ */
