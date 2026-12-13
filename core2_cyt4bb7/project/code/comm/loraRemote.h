#ifndef _LORA_REMOTE_H_
#define _LORA_REMOTE_H_

#include <stdint.h>

#include "chassisApplication.h"

/* LoRa3A22 双摇杆遥控适配层
 *
 * 摇杆映射(原始 int16, 中位 0):
 *   joystick[1] (左摇杆上下) -> vx (前后)
 *   joystick[0] (左摇杆左右) -> vy (左右)
 *   joystick[2] (右摇杆左右) -> wz (CCW+/CW-)
 *
 * 按键语义:
 *   key[2] = S4 (左肩)  单按 -> 录制开关
 *   key[3] = S3 (右肩)  单按 -> 回放开关
 *   S3 + S4 同时按下    -> 按 standalone 分流(B6)：脱机(模式4)=切换 解锁<->锁定；
 *                          联机(模式2/3)=发送双肩键请求，上层按系统模式解释
 *
 * 安全约束:
 *   - 链路丢失 (>500ms 无新帧): GetMotion 强制 (0,0,0)，并清除解锁与起飞请求
 *   - 锁定: GetMotion 强制 (0,0,0), 由调用方负责清 PID 状态与停车
 *   - chord 抑制: S3+S4 触发 chord 后, 必须先松开两键才能再产生单按事件
 */
typedef struct
{
    int16_t vxRaw; /* joystick[1]：左摇杆上下 */
    int16_t vyRaw; /* joystick[0]：左摇杆左右，右推为 +vy */
    int16_t wzRaw; /* joystick[2]：右摇杆左右 */
} loraRemoteRawMotionStruct;

/* 按值发布的业务快照，不暴露逐飞驱动类型或 owner 内部对象地址。
 * frameSeq 仅统计本核真实 UART 实现成功接收的帧；cm_7_0 生产镜像不传输该事实，保持 0。 */
typedef struct
{
    int16_t joystick[4];
    uint8_t key[4];
    uint8_t switchKey[4];
    uint32_t frameSeq;
    uint8_t linkAlive;
    uint8_t unlocked;
    uint8_t takeoffReq;
} loraRemoteSnapshotStruct;

typedef struct
{
    float vMaxMps;
    float wzMaxRadps;
    float stickDeadzone;
} loraRemoteParamViewStruct;

chassisMotionCommandStruct loraRemoteMapRawMotion(
    loraRemoteRawMotionStruct raw,
    float vMaxMps,
    float wzMaxRadps,
    float deadzone);

/* 调用一次，完成本模块状态复位；真实 UART 实现初始化 UART1 并启用 RX 中断。 */
void loraRemoteInit(void);
void loraRemoteApplyParams(const loraRemoteParamViewStruct *params);

/* 前台轮询排空 UART1 LoRa FIFO + 逐字节解析。每轮 whileProcess 调一次，常驻。
 * 实现按核分流：cm_7_1 通信核中断驱动 RX（ISR 填 SeekFree 软件缓冲，本函数前台排空解析）；
 * cm_7_0 生产固件=镜像空实现（LoRa 收发已在 cm_7_1）。详见 docs/PINOUT.md 的 Core2 高危执行器端点一节。 */
void loraRemotePoll(void);

/* 必须每 1ms 调用一次(典型由 PIT_CH0 500us /2 分频驱动)
 * 维护链路超时计数与 chord/edge 状态机。standalone：1=模式4 脱机(S3+S4 切换解锁)，
 * 0=联机模式2/3(S3+S4 发送双肩键请求，不锁车)。
 */
void loraRemoteTickMs(uint8_t standalone);

/* 联机双肩键请求电平(保持约700ms，覆盖多次STATUS发布)；模式2走 TELEMETRY status bit4缓降，
 * 模式3走LORA_MOTION flags bit0起飞/缓降。接收端每个高电平只消费一次，低电平重新武装。 */
uint8_t loraRemoteGetRemoteTakeoffReq(void);

/* 链路是否存活 */
uint8_t loraRemoteIsLinkAlive(void);

/* 当前是否解锁 (chord 切换的内部状态) */
uint8_t loraRemoteIsUnlocked(void);

/* 取摇杆解出的运动指令; 锁定或链路丢失返回 (0,0,0) */
chassisMotionCommandStruct loraRemoteGetMotion(void);
chassisMotionCommandStruct loraRemoteGetMotionForGate(uint8_t driveGate);
loraRemoteRawMotionStruct loraRemoteGetRawMotion(void);

/* S4 单按上升沿(一次性消费, 读后自动清零); chord 抑制期间不触发 */
uint8_t loraRemoteRecordEdge(void);

/* S3 单按上升沿(一次性消费, 读后自动清零); chord 抑制期间不触发 */
uint8_t loraRemoteReplayEdge(void);

/* 一次复制同拍业务事实；out 为空时无操作。 */
void loraRemoteGetSnapshot(loraRemoteSnapshotStruct *out);

#include "configCore2Build.h" /* CORE2_BUILD_MODE */
#if defined(CY_CORE_CM7_0) && (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
/* cm_7_0 生产态镜像实现专用：whileProcess 把 cm_7_1 经共享内存发布的 LoRa 解码快照刷新到本地镜像。
 * 仅在 commToControl.magic 有效时调用。单按边沿经 recordSeq/replaySeq 在 apply 内做正增量边沿检测。 */
#include "coreDataTransfer.h"
void loraRemoteMirrorApply(const commToControlStruct* s);
void loraRemoteMirrorInvalidate(void);
#endif

#endif
