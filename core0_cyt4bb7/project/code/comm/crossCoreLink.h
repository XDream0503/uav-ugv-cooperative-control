#ifndef _CROSS_CORE_LINK_H_
#define _CROSS_CORE_LINK_H_

#include <stdint.h>
#include "paramSyncGlobal.h"

typedef struct
{
    uint32_t motionSeq;
    uint32_t statusSeq;
    uint32_t beaconStateSeq;
    uint32_t core1Seq;
    uint16_t motionAgeMs;
    uint16_t statusAgeMs;
    uint16_t core1AgeMs;
    uint16_t beaconCount;
    uint8_t mode3RequestLevel;
    uint8_t mode3RequestValid;
    uint8_t mode2RequestLevel;
    uint8_t mode2RequestValid;
    uint8_t statusValid;
    uint8_t core2AttitudeFault;
    uint8_t beaconSearching;
    uint8_t beaconSearchTimedOut;
    uint8_t beaconStateValid;
} crossCoreFlightFactsSnapshotStruct;

/*
 * crossCoreLink (core0 cm_7_0 端) - 核间单线双向链路 控制端
 *
 * 物理: UART_2 / P10 (group0) ↔ core1 P04 / UART_1，4 Mbps，全双工单线双向。
 *   - TX: 周期发 HEARTBEAT/状态/位姿，并通过事务KVM帧路由按键。
 *   - RX: 收 core1 心跳/状态 → 维护 core1 存活计时(断联检测)。
 *
 * 全部收发在前台 whileProcess(crossCoreLinkPoll), 绝不进 400Hz 飞控 PIT ISR。
 * crossCoreLinkPit1ms 仅做心跳分频 + 存活超时计数(轻量, 可入 1ms ISR)。
 * RX 在 UART_2 中断仅取一字节喂解析器(轻量)。
 *
 */

void crossCoreLinkInit(void);         /* 配 UART_2 + 开 RX 中断 + 复位状态 */
void crossCoreLinkPit1ms(void);       /* 1ms tick: 心跳分频 + core1 存活超时计数 */
void crossCoreLinkPoll(void);         /* 前台: 排空 RX → 维护存活; 发待发按键事件 + 心跳 */
void crossCoreLinkRxIrqHandler(void); /* UART_2 RX 中断: 仅取一字节喂解析器 */

/* cm_7_1 菜单前台快照路由意图；cm_7_0 负责周期 CONTROL 与单在途 EVENT 重试。 */
void crossCoreLinkSetKvmRoute(uint32_t routeSession, uint32_t routeEpoch,
    uint8_t target, uint32_t eventSeq, uint8_t keyId,
    uint8_t keyState, uint8_t eventPending);

/* 设置 core0 飞控状态(供 core1 RGB 状态灯): safetyState/armProgress/statusFlags(UART_LINK_C0_FLAG_*)。
 * 与心跳同周期经 CORE0_STATUS 帧发给 core1。前台调用。 */
void crossCoreLinkSetCore0Status(uint8_t safetyState, uint8_t armProgress, uint8_t statusFlags);

/* 设置 CORE0_STATUS 的 sysCtrl(空地系统模式/RGB意图/到顶, UART_LINK_SYS_* 打包) + buzzer(蜂鸣模式码,
 * UART_LINK_BUZZER_*)。空地系统模式下发 + 起飞 RGB/蜂鸣编排 + 到顶车禁动门控用。前台每拍调。 */
void crossCoreLinkSetSysControl(uint8_t sysCtrl, uint8_t buzzer);

uint8_t crossCoreLinkIsCore1Alive(void); /* 1=core1 链路在线(心跳未超时) */

/* 取 core1 转发来的运动前馈 vx/vy/wz(MOTION 帧, 来自 core2 LoRa 遥控值)。
 * 返回 1=有效(近期收到且未超时), 0=超时/无(调用方应喂零, 防遥控失联失控)。 */
/* 取 MOTION 最新值与本地接收序号。
 * rxSeq 仅在 core0 本地每收一帧 MOTION 后自增，不改变线协议；调用方用它区分"新帧"与"旧值仍未超时"。 */
uint8_t crossCoreLinkGetMotionSnapshot(float *vx, float *vy, float *wz, uint32_t *rxSeq);

/* 热重连事务：前台owner清陈旧运动值/请求并返回当前接收序列基线；不重置UART、parser或session。 */
uint32_t crossCoreLinkFenceMotion(void);

/* 取模式3 车 LoRa S3+S4 请求电平(MOTION 帧 flags bit0; 超时返回 0)。
 * core0Loop 以低电平重装、每个高电平只消费一次，并按 TKO 阶段解释为起飞或缓降。 */
/* 取 core1 经 STATUS 帧上报的 RS-485↔core2 断联位(最近一帧原值; 200ms 周期刷新)。
 * 仅core1在线时有意义；Coordinator仍须以!crossCoreLinkIsCore1Alive()兜底core1自身断联。 */
uint8_t crossCoreLinkGetCore2LinkLost(void);

/* 取Core1经STATUS bit3上报的通用必需视觉故障事实（
 * plan缺失/停更均fail-closed）。C1/C3/C4永久必需，不再受相机数量模式门控。 */
uint8_t crossCoreLinkGetRequiredVisionFault(uint8_t *source, uint8_t *faultClass);

/* 起降Coordinator一次性读取的链路业务事实；各来源保留独立seq/age/valid。 */
void crossCoreLinkGetFlightFactsSnapshot(crossCoreFlightFactsSnapshotStruct *out);

/* Core1全核参数协调状态；独立于控制STATUS/linkFlags，新鲜度失效时返回0。 */
uint8_t crossCoreLinkGetParamGlobalState(paramSyncGlobalState *out);

#endif /* _CROSS_CORE_LINK_H_ */
