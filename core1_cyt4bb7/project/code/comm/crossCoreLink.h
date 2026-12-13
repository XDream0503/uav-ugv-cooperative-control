#ifndef _CROSS_CORE_LINK_H_
#define _CROSS_CORE_LINK_H_

#include <stdint.h>
#include "uartLinkProto.h"

/*
 * crossCoreLink (core1 cm_7_0 端) - 核间单线双向链路
 *
 * 物理: UART_1 / P04 (group0) ↔ core0 P10 / UART_2，4 Mbps，全双工单线双向。
 *   - RX: 收core0状态、位姿与事务KVM帧；合法帧刷新core0存活计时。
 *   - TX: 周期发 HEARTBEAT 帧(前台, 200ms) 给 core0 作存活信标。
 *
 * 替代原 uartLinkTest 的 RESPONDER 角色(已移除)。
 * RX 在 ISR 仅取字节喂解析器(轻量); 写共享内存(含 DCache)/发送均在前台 Poll, 绝不进 ISR。
 *
 * 链路状态由 crossCoreLinkGetStatus() 一次返回同拍快照，供调用方作断联保护(>600ms 无帧→断联)。
 */

void crossCoreLinkInit(void);         /* 配 UART_1 + 开 RX 中断 + 复位状态 */
void crossCoreLinkPit1ms(void);       /* 1ms tick: 心跳分频 + core0 存活超时计数(ISR 安全) */
void crossCoreLinkPoll(void);         /* 前台: 排空 RX 队列→写共享内存; 发心跳 */
void crossCoreLinkRxIrqHandler(void); /* UART_1 RX 中断: 仅取一字节喂解析器 */

typedef struct
{
    uint8_t core0Alive;
    uint8_t core0StatusValid;
    uint8_t core0SafetyState;
    uint8_t core0Launched;
    uint8_t systemMode;
    uint8_t rgbIntent;
    uint8_t altReached;
    uint8_t buzzer;
} crossCoreLinkStatusStruct;

typedef struct
{
    uint8_t core2LinkLost;
    uint8_t core2AttitudeFault;
    uint8_t requiredVisionFault;
    uint8_t faultSource;
    uint8_t faultClass;
    uint8_t mode2LoraLandReq;
    uint16_t beaconCount;
    uint8_t beaconSearching;
    uint8_t beaconSearchTimedOut;
    uint8_t beaconStateValid;
} crossCoreLinkLocalFactsStruct;

void crossCoreLinkGetStatus(crossCoreLinkStatusStruct *out);
/* CORE0_STATUS在初始化/超时/序号回退后重新建立时返回一次1；调用方据此撤销
 * MOTION发送priming，使下一次非零请求先发送显式零fence。 */
uint8_t crossCoreLinkTakeCore0PeerRearm(void);
void crossCoreLinkPublishLocalFacts(const crossCoreLinkLocalFactsStruct *facts);
uint8_t crossCoreLinkSendParamRequest(const uartLinkFrameStruct *request);
uint8_t crossCoreLinkTakeParamResponse(uartLinkFrameStruct *response);
void crossCoreLinkPublishParamGlobalState(const paramSyncGlobalState *state);
uint8_t crossCoreLinkTakeParamGlobalRequest(paramSyncGlobalRequest *request);

/* core0 飞控安全态字节(经 CORE0_STATUS 帧透传, 与 core0 pidFlightController.h safetyStateEnum 同值):
 *   0=DISARMED, 1=CLOSED_LOOP, 2=PROTECTED, 0xFE=ARMING, 0xFF=IMUFAIL。
 * UNKNOWN=0xFD(与任一真实值不同且≠DISARMED)，表示"尚未收到有效 CORE0_STATUS 或 core0 已断链"。 */
#define CCL_CORE0_SAFETY_DISARMED (0x00u)
#define CCL_CORE0_SAFETY_UNKNOWN  (0xFDu)

/* fail-closed 地面态判据(供 cm_7_0 断链信标视觉调试 gate):
 *   IsCore0StatusValid() = 已收到过 CORE0_STATUS 且 core0 链路在线(断链即失效; 重连未收新帧前不为真)。
 *   GetCore0SafetyState() = 最近 CORE0_STATUS 的 safetyState 字节; status invalid 时返回 UNKNOWN(≠DISARMED)，
 *     保证 invalid 时绝不返回 DISARMED，杜绝断链/刚重连误判为地面态。 */
/* 1=core0 飞控已发车(最近 CORE0_STATUS 的 LAUNCHED 位)。供 cm_7_0 中转为 RS-485 cmd LAUNCH 给 core2。
 * CORE0_STATUS invalid(断链/刚重连未收新状态帧)时返回 0，fail-closed 判未发车。 */
/* 取 core0 下发的空地系统控制(最近 CORE0_STATUS 的 sysCtrl/buzzer)，供 cm_7_0 设 core2 控制源/中转蜂鸣/门控。
 * CORE0_STATUS invalid 时均返回 0(未设/不蜂鸣/未到顶)，避免复用断链前镜像。 */
/* 前台发送 MOTION 帧给 core0: vx/vy/wz(float 透传, 来自 core2 RS-485 LoRa 遥控值, 供无人机前馈)
 * + remoteTakeoffReq(模式3 车 LoRa S3+S4 请求, core0 按 TKO 阶段解释为起飞或缓降)。 */
void crossCoreLinkSendMotion(float vx, float vy, float wz, uint8_t remoteTakeoffReq);

/* 设置模式2 LoRa 双肩键缓降请求位(core0Loop 前台按 TELEMETRY status bit4 + 模式/链路门控刷新)。
 * 经 STATUS 帧 linkFlags bit2 上报 core0；core0 只解释为 manualLandRequest，不请求起飞。 */
/* 设置 RS-485↔core2 断联位(core0Loop 前台每轮按 core1Core2Alive() 调)。与心跳同周期经 STATUS 帧
 * linkFlags bit1 上报 core0(常发, 不受 MOTION 门控)，供 core0 landingSupervisor 聚合缓降。 */
#endif /* _CROSS_CORE_LINK_H_ */
