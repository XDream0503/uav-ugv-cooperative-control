#ifndef _CHASSIS_LINK_H_
#define _CHASSIS_LINK_H_

#include <stdint.h>

#include "chassisLinkProtocol.h"
#include "chassisParamProtocol.h"

typedef struct
{
    float vx;
    float vy;
    float wz;
    uint8_t motionValid;
    uint8_t remoteTakeoffReq;
    uint8_t mode2LoraLandReqPresent;
    uint8_t mode2LoraLandReqLevel;
    uint8_t attitudeFault;
    uint8_t replyType;
    uint8_t status;
} chassisLinkReplyStruct;

/*
 * core1 端 RS-485 链路层（core1 ↔ core2，基于 THVD1450 帧层）。core1 是总线主：
 *   发 MSG_COMMAND(core1→core2)：目标 vx/vy/wz + 指令字(ENABLE/ESTOP/LAUNCH)。
 *   收 MSG_TELEMETRY / MSG_LORA_MOTION(core2→core1)：chassisLinkInternal 单帧解码，core0Loop 前台聚合。
 *
 * 请求-应答：core1 周期发 MSG_COMMAND 作"轮询"，core2 收到有效命令后才回一帧
 *   (REMOTE_485→遥测 / REMOTE_LORA→LoRa 遥控值)，半双工总线串行化、避免碰撞。
 *
 * 协议常量与帧布局须与 core2 chassisLink.h 逐字节同源（SYNC：改一处必同步另一处）。
 * payload[0]=消息类型；其后小端 float32 + 指令/状态字节(手填，不用 PackFloats 以容纳类型字节)。
 */

/* 发送 MSG_COMMAND（15B payload：[0x02|vx(4)|vy(4)|wz(4)|cmd|sysByte]，float32 小端）。
 * sysByte = 控制源位(CHASSIS_LINK_SYS_SOURCE_LORA) | (蜂鸣码<<CHASSIS_LINK_SYS_BUZZER_SHIFT)。
 * 半双工阻塞发送，DE 由 THVD1450 自管理；发完自动切回收以接 core2 的应答帧。 */
void chassisLinkSendCommand(float vx, float vy, float wz, uint8_t cmd, uint8_t sysByte);
void chassisLinkInit(void);
uint8_t chassisLinkPollReply(chassisLinkReplyStruct *out);
uint8_t chassisLinkMotionValid(float vx, float vy, float wz);
uint8_t chassisLinkSendParamRequest(const chassisParamFrame *request);
uint8_t chassisLinkTryReadParamResponse(chassisParamFrame *response);
uint8_t chassisLinkSendParamGlobalState(const paramSyncGlobalState *state);
uint8_t chassisLinkTryReadParamGlobalRequest(paramSyncGlobalRequest *request);

#endif /* _CHASSIS_LINK_H_ */
