#include "crossCoreLink.h"

#include <string.h>

#include "zf_driver_uart.h"

static uint8_t crossCoreLinkIsCore0Alive(void);
static void crossCoreLinkSetMode2LoraLandReq(uint8_t req);
static void crossCoreLinkSetCore2LinkLost(uint8_t lost);

#include "uartLinkProto.h"
#include "coreDataTransfer.h"
#include "pinMap.h" /* 核间 UART 编号/引脚单一真相源 */

/*
 * crossCoreLink core1 cm_7_0 端实现。单线双向(UART_1/P04 ↔ core0 P10)。
 * 收状态/位姿/KVM帧并写共享内存；周期发心跳，维护core0存活超时。
 */

#define CCL_UART_NUM    (LINK_GROUP0_UART_NUM)
#define CCL_UART_TX_PIN (LINK_GROUP0_UART_TX_PIN)
#define CCL_UART_RX_PIN (LINK_GROUP0_UART_RX_PIN)
#define CCL_BAUDRATE    (UART_LINK_BAUDRATE)
#if UART_LINK_BAUDRATE != 4000000u
#error "Core0-Core1 link baud contract requires 4 Mbps"
#endif
#define CCL_RX_QUEUE_SIZE        (16u)
#define CCL_HEARTBEAT_MS         (200u) /* 心跳发送周期 */
#define CCL_LINK_LOST_MS         (600u) /* 无 core0 帧超时判断断联(3 个心跳周期) */
#define CCL_CORE0_STATUS_LOST_MS (600u)
#define CCL_PARAM_GLOBAL_STATE_TX_MS (50u)

typedef struct
{
    uartLinkParserStruct parser;
    uartLinkFrameStruct rxQueue[CCL_RX_QUEUE_SIZE];
    volatile uint8_t rxHead;
    volatile uint8_t rxTail;
    volatile uint8_t rxCount;
    volatile uint8_t initReadyFlag;
    volatile uint32_t tickMs;
    volatile uint32_t lastRxTickMs;
    uint32_t lastHeartbeatTickMs;
    volatile uint8_t linkPrimed;
    volatile uint8_t core0ControlActive; /* core0 心跳携带: 1=core0 远程模式正操控 core1 */
    volatile uint8_t core0StatusFlags;   /* 最近 CORE0_STATUS 的 statusFlags(含 LAUNCHED 位), 供 cm_7_0 取发车态 */
    volatile uint8_t core0SysCtrl;       /* 最近 CORE0_STATUS 的 sysCtrl(系统模式/RGB意图/到顶), 供 cm_7_0 取 */
    volatile uint8_t core0Buzzer;        /* 最近 CORE0_STATUS 的蜂鸣模式码, 供 cm_7_0 中转 RS-485 */
    volatile uint8_t core0SafetyState;   /* 最近 CORE0_STATUS 的 safetyState 字节, 供 cm_7_0 判 core0 地面态(断链视觉调试 gate) */
    volatile uint8_t core0StatusValid;   /* 1=已收到过 CORE0_STATUS(断链 Poll 清 0), fail-closed 地面态判据基 */
    uint32_t lastCore0StatusTickMs;
    uint8_t core0StatusWirePrimed;
    uint8_t core0StatusWireSeq;
    uint8_t core0StatusRearmRequired;
    uint8_t core0PeerRearmPending;
    uint8_t heartbeatSequence;
    uint8_t motionSequence; /* MOTION 帧序号(转发给 core0 的运动前馈) */
    uint8_t statusSequence; /* STATUS 帧序号(周期上报 core2 断联位给 core0, 与心跳同周期发) */
    uint8_t kvmStatusSequence;
    uint32_t kvmIngressSeq;
    uint8_t kvmIngressBatchFlags;
    core1KvmStatusStruct lastSentKvmStatus;
    uint8_t lastSentKvmStatusValid;
    uint8_t core2LinkLost;      /* RS-485↔core2 断联位(core0Loop 前台 set, cclSendStatus 读发); 全前台单上下文 */
    uint8_t core2AttitudeFault; /* Core2姿态诊断故障；独立于链路和ESTOP */
    uint8_t requiredVisionFault;
    uint8_t faultSource;
    uint8_t faultClass;
    uint32_t producerBootSession;
    uint8_t statusDirty;
    uint8_t mode2LoraLandReq; /* 模式2 LoRa 双肩键缓降请求位；STATUS linkFlags bit2 上报 core0 */
    uint16_t beaconCount;
    uint8_t beaconSearching;
    uint8_t beaconSearchTimedOut;
    uint8_t beaconStateValid;
    uint32_t poseSeq32; /* 已写入 poseRegion 的 CORE0_POSE 接收计数 */
    uint32_t rxFrameCount;
    uint32_t rxErrorCount;
    uartLinkFrameStruct paramResponse;
    uint8_t paramResponsePending;
    uint8_t paramTxSequence;
    paramSyncGlobalRequest paramGlobalRequest;
    paramSyncGlobalState paramGlobalState;
    uint32_t lastParamGlobalStateTickMs;
    volatile uint8_t paramGlobalRequestPending;
    uint8_t paramGlobalStateValid;
    uint8_t paramGlobalStateDirty;
    uint8_t paramGlobalTxSequence;
} crossCoreLinkStateStruct;

static crossCoreLinkStateStruct cclState;
__no_init static uint32_t cclBootCounterRetained;
__no_init static uint32_t cclBootCounterInverseRetained;

static uint32_t cclNextBootSession(void)
{
    uint32_t value = cclBootCounterRetained;
    if ((value == 0u) || (cclBootCounterInverseRetained != ~value)) value = 0u;
    value++;
    if (value == 0u) value = 1u;
    cclBootCounterRetained = value;
    cclBootCounterInverseRetained = ~value;
    return value;
}

static uint8_t cclWireSeqAdvanced(uint8_t sequence, uint8_t previous)
{
    uint8_t delta = (uint8_t) (sequence - previous);
    return (uint8_t) ((delta != 0u) && (delta < 128u));
}

static uint8_t cclCore0StatusSemanticValid(const uartLinkFrameStruct *frame)
{
    uint8_t launched;
    uint8_t altReached;
    uint8_t mode;
    uint8_t rgb;
    if (frame == 0) return 0u;
    if (!((frame->safetyState <= 2u) || (frame->safetyState == 0xFEu) ||
            (frame->safetyState == 0xFFu))) return 0u;
    if (frame->armProgress > 100u) return 0u;
    if ((frame->statusFlags & (uint8_t) ~0x1Fu) != 0u) return 0u;
    if (frame->buzzer > UART_LINK_BUZZER_THREE_BEEPS) return 0u;
    mode = (uint8_t) (frame->sysCtrl & UART_LINK_SYS_MODE_MASK);
    rgb = (uint8_t) ((frame->sysCtrl >> UART_LINK_SYS_RGB_SHIFT) & UART_LINK_SYS_RGB_MASK);
    if ((mode > UART_LINK_SYS_MODE_LORA_FWD) || (rgb > UART_LINK_RGB_DISCONNECT_WARN)) return 0u;
    launched = (frame->statusFlags & UART_LINK_C0_FLAG_LAUNCHED) ? 1u : 0u;
    altReached = (frame->sysCtrl & UART_LINK_SYS_ALT_REACHED) ? 1u : 0u;
    if (launched != (uint8_t) (frame->safetyState == 1u)) return 0u;
    if ((altReached != 0u) && (launched == 0u)) return 0u;
    return 1u;
}

static uint8_t cclCore0StatusIsSafeRearm(const uartLinkFrameStruct *frame)
{
    return (uint8_t) ((frame != 0) &&
                      (frame->safetyState != 1u) &&
                      ((frame->statusFlags & UART_LINK_C0_FLAG_LAUNCHED) == 0u) &&
                      ((frame->sysCtrl & UART_LINK_SYS_ALT_REACHED) == 0u));
}

static void cclInvalidateCore0Status(uint8_t requireSafeRearm)
{
    keyEventToMenuStruct ev;
    cclState.core0StatusValid = 0u;
    cclState.core0StatusFlags = 0u;
    cclState.core0SysCtrl = 0u;
    cclState.core0Buzzer = 0u;
    cclState.core0SafetyState = CCL_CORE0_SAFETY_UNKNOWN;
    if (requireSafeRearm != 0u) cclState.core0StatusRearmRequired = 1u;
    coreDataReadKeyEvent(&ev);
    if (ev.ready == CORE1_DATA_READY_MAGIC)
    {
        ev.core0SafetyState = CCL_CORE0_SAFETY_UNKNOWN;
        ev.core0ArmProgress = 0u;
        ev.core0StatusFlags = 0u;
        ev.core0StatusValid = 0u;
        ev.core0SystemMode = 0u;
        ev.core0RgbIntent = 0u;
        ev.core0AltReached = 0u;
        coreDataWriteKeyEvent(&ev);
    }
}

static uint8_t cclNextIndex(uint8_t index)
{
    index++;
    if (index >= CCL_RX_QUEUE_SIZE) index = 0u;
    return index;
}

/* ISR 上下文: 解析一字节, 成帧则入队(丢弃溢出)。仅轻量, 不做 DCache/共享内存。 */
static void cclHandleByte(uint8_t data)
{
    uartLinkFrameStruct frame;
    uartLinkProtoStatusEnum status = uartLinkProtoInputByte(&cclState.parser, data, &frame);

    if (UART_LINK_PROTO_STATUS_FRAME_READY != status)
    {
        if (UART_LINK_PROTO_STATUS_CHECK_ERROR == status || UART_LINK_PROTO_STATUS_TAIL_ERROR == status || UART_LINK_PROTO_STATUS_TYPE_ERROR == status)
        {
            cclState.rxErrorCount++;
        }
        return;
    }

    if (UART_LINK_TYPE_PARAM_GLOBAL_REQUEST == frame.type)
    {
        cclState.paramGlobalRequest = frame.paramGlobalRequest;
        cclState.paramGlobalRequestPending = 1u;
        return;
    }
    if (UART_LINK_TYPE_PARAM_GLOBAL_STATE == frame.type)
    {
        cclState.rxErrorCount++;
        return;
    }

    /* 收到任意控制域合法帧才视为 core0 在线；参数域不为控制链续鲜。 */
    cclState.lastRxTickMs = cclState.tickMs;
    cclState.linkPrimed = 1u;

    /* 心跳帧 value 携带 core0 操控态(1=远程模式正操控 core1)。心跳不入队列,
     * 仅更新 controlActive(ISR 内单字节写, 原子); 队列放需前台处理的状态/位姿/KVM帧。 */
    if (UART_LINK_TYPE_HEARTBEAT == frame.type)
    {
        cclState.core0ControlActive = (frame.value != 0u) ? 1u : 0u;
        return;
    }

    if (cclState.rxCount >= CCL_RX_QUEUE_SIZE)
    {
        /* 队列满: 丢最旧, 保最新(按键事件最新优先)。
         * 本函数在 UART ISR 上下文; rxCount-- 与下方 ++ 净零, 同核无同级中断抢占
         * (PIT ISR 不碰本队列), 故无需原子化。 */
        cclState.rxHead = cclNextIndex(cclState.rxHead);
        cclState.rxCount--;
    }
    cclState.rxQueue[cclState.rxTail] = frame;
    cclState.rxTail = cclNextIndex(cclState.rxTail);
    cclState.rxCount++;
    cclState.rxFrameCount++;
}

static uint8_t cclPopFrame(uartLinkFrameStruct *frame)
{
    uint8_t got = 0u;
    uart_rx_interrupt(CCL_UART_NUM, 0u);
    if (cclState.rxCount > 0u)
    {
        *frame = cclState.rxQueue[cclState.rxHead];
        cclState.rxHead = cclNextIndex(cclState.rxHead);
        cclState.rxCount--;
        got = 1u;
    }
    uart_rx_interrupt(CCL_UART_NUM, 1u);
    return got;
}

static void cclEncodeWriteAdvance(const uartLinkFrameStruct *frame,
    uint8_t *buffer, uint8_t frameLength, uint8_t *sequence)
{
    if (UART_LINK_PROTO_STATUS_OK == uartLinkProtoEncode(frame, buffer, frameLength))
    {
        uart_write_buffer(CCL_UART_NUM, buffer, frameLength);
        (*sequence)++;
    }
}

static void cclSendHeartbeat(void)
{
    uint8_t buffer[UART_LINK_FRAME_LENGTH];
    uartLinkFrameStruct frame;
    frame.type = UART_LINK_TYPE_HEARTBEAT;
    frame.sequence = cclState.heartbeatSequence;
    frame.value = (uint8_t) (cclState.heartbeatSequence ^ 0xA5u);
    cclEncodeWriteAdvance(&frame, buffer, UART_LINK_FRAME_LENGTH,
        &cclState.heartbeatSequence);
}

static void cclSendParamGlobalState(void)
{
    uint8_t buffer[UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_STATE];
    uartLinkFrameStruct frame;
    if (cclState.paramGlobalStateValid == 0u) return;
    memset(&frame, 0, sizeof(frame));
    frame.type = UART_LINK_TYPE_PARAM_GLOBAL_STATE;
    frame.sequence = cclState.paramGlobalTxSequence++;
    frame.paramGlobalState = cclState.paramGlobalState;
    if (uartLinkProtoEncode(&frame, buffer, sizeof(buffer)) == UART_LINK_PROTO_STATUS_OK)
        uart_write_buffer(CCL_UART_NUM, buffer, sizeof(buffer));
    cclState.lastParamGlobalStateTickMs = cclState.tickMs;
    cclState.paramGlobalStateDirty = 0u;
}

/* 发 STATUS 帧(14 字节)给 core0: 上报 core2断联(bit1)、模式2调试缓降请求(bit2)及通用必需
 * 视觉故障事实(bit3，Core0始终消费)。与心跳同周期(前台 200ms)，
 * 常发不受MOTION帧gotMotion门控影响；beaconCount与寻灯状态来自cm_7_1现有plan共享快照。 */
static void cclSendStatus(void)
{
    uint8_t buffer[UART_LINK_FRAME_LENGTH_STATUS];
    uartLinkFrameStruct frame;
    frame.type = UART_LINK_TYPE_STATUS;
    frame.sequence = cclState.statusSequence;
    frame.beaconCount = cclState.beaconCount;
    frame.linkFlags = UART_LINK_STATUS_FLAG_LINK_OK; /* core1 在发即认为核间链路在线 */
    frame.faultSource = cclState.faultSource;
    frame.faultClass = cclState.faultClass;
    frame.producerBootSession = cclState.producerBootSession;
    if (cclState.core2LinkLost)
    {
        frame.linkFlags |= UART_LINK_STATUS_FLAG_CORE2_LOST;
    }
    if (cclState.core2AttitudeFault)
    {
        frame.linkFlags |= UART_LINK_STATUS_FLAG_CORE2_ATTITUDE_FAULT;
    }
    if (cclState.mode2LoraLandReq)
    {
        frame.linkFlags |= UART_LINK_STATUS_FLAG_MODE2_LORA_LAND_REQ;
    }
    if (cclState.requiredVisionFault)
    {
        frame.linkFlags |= UART_LINK_STATUS_FLAG_REQUIRED_VISION_FAULT;
    }
    if (cclState.beaconSearching)
        frame.linkFlags |= UART_LINK_STATUS_FLAG_BEACON_SEARCHING;
    if (cclState.beaconSearchTimedOut)
        frame.linkFlags |= UART_LINK_STATUS_FLAG_BEACON_SEARCH_TIMEOUT;
    if (cclState.beaconStateValid)
        frame.linkFlags |= UART_LINK_STATUS_FLAG_BEACON_VALID;
    cclEncodeWriteAdvance(&frame, buffer, UART_LINK_FRAME_LENGTH_STATUS,
        &cclState.statusSequence);
    cclState.statusDirty = 0u;
}

static void cclSendKvmStatus(const core1KvmStatusStruct *status)
{
    uint8_t buffer[UART_LINK_FRAME_LENGTH_KVM_STATUS];
    uartLinkFrameStruct frame;
    if ((status == 0) || (status->magic != CORE1_DATA_READY_MAGIC)) return;
    frame.type = UART_LINK_TYPE_KVM_STATUS;
    frame.sequence = cclState.kvmStatusSequence;
    frame.kvmTargetSession = status->targetSession;
    frame.kvmRouteSession = status->routeSession;
    frame.kvmRouteEpoch = status->routeEpoch;
    frame.kvmEventSeq = status->ackEventSeq;
    frame.kvmTarget = status->target;
    frame.kvmActiveTarget = status->activeTarget;
    frame.kvmMenuStates = status->menuStates;
    frame.kvmFlags = status->flags;
    frame.kvmAckResult = status->ackResult;
    frame.kvmCore3AgeMs = status->core3AgeMs;
    cclEncodeWriteAdvance(&frame, buffer, UART_LINK_FRAME_LENGTH_KVM_STATUS,
        &cclState.kvmStatusSequence);
    cclState.lastSentKvmStatus = *status;
    cclState.lastSentKvmStatusValid = 1u;
}

static uint8_t cclKvmStatusSemanticChanged(const core1KvmStatusStruct *status)
{
    const core1KvmStatusStruct *last = &cclState.lastSentKvmStatus;
    if ((status == 0) || (status->magic != CORE1_DATA_READY_MAGIC)) return 0u;
    if (cclState.lastSentKvmStatusValid == 0u) return 1u;
    return (uint8_t) ((status->targetSession != last->targetSession) ||
                      (status->routeSession != last->routeSession) ||
                      (status->routeEpoch != last->routeEpoch) ||
                      (status->ackEventSeq != last->ackEventSeq) ||
                      (status->target != last->target) ||
                      (status->activeTarget != last->activeTarget) ||
                      (status->menuStates != last->menuStates) ||
                      (status->flags != last->flags) ||
                      (status->ackResult != last->ackResult));
}

static void cclHandleKvmIngress(const uartLinkFrameStruct *frame)
{
    core1KvmIngressStruct ingress;
    coreDataReadKvmIngress(&ingress);
    if (ingress.magic != CORE1_DATA_READY_MAGIC)
    {
        memset(&ingress, 0, sizeof(ingress));
        ingress.magic = CORE1_DATA_READY_MAGIC;
    }
    if ((ingress.routeSession != frame->kvmRouteSession) ||
        (ingress.routeEpoch != frame->kvmRouteEpoch) ||
        (ingress.target != frame->kvmTarget))
    {
        ingress.flags = 0u;
        ingress.eventSeq = 0u;
        cclState.kvmIngressBatchFlags = 0u;
    }
    if (frame->type == UART_LINK_TYPE_KVM_CONTROL)
    {
        ingress.targetSession = frame->kvmTargetSession;
        ingress.routeSession = frame->kvmRouteSession;
        ingress.routeEpoch = frame->kvmRouteEpoch;
        ingress.leaseMs = frame->kvmLeaseMs;
        ingress.target = frame->kvmTarget;
        cclState.kvmIngressBatchFlags |= CORE1_KVM_INGRESS_CONTROL_VALID;
    }
    else
    {
        ingress.targetSession = frame->kvmTargetSession;
        ingress.routeSession = frame->kvmRouteSession;
        ingress.routeEpoch = frame->kvmRouteEpoch;
        ingress.eventSeq = frame->kvmEventSeq;
        ingress.target = frame->kvmTarget;
        ingress.keyId = frame->kvmKeyId;
        ingress.keyState = frame->kvmKeyState;
        cclState.kvmIngressBatchFlags |= (CORE1_KVM_INGRESS_EVENT_VALID |
                                          CORE1_KVM_INGRESS_EVENT_EDGE);
    }
    ingress.flags = (uint8_t) ((ingress.flags & CORE1_KVM_INGRESS_EVENT_VALID) |
                               cclState.kvmIngressBatchFlags);
    ingress.updateSeq = ++cclState.kvmIngressSeq;
    coreDataWriteKvmIngress(&ingress);
}

/* 处理一帧: CORE0_STATUS更新 core0 飞控状态(供 RGB 灯)。
 * 均 RMW(读出共享区→改本帧相关字段→写回), cm_7_0 单写, 保留其他字段不被互相清零。 */
static void cclHandleFrame(const uartLinkFrameStruct *frame)
{
    keyEventToMenuStruct ev;
    uint8_t statusWasRearming = 0u;
    if (frame->type == UART_LINK_TYPE_PARAM_RESPONSE)
    {
        cclState.paramResponse = *frame;
        cclState.paramResponsePending = 1u;
        return;
    }
    if ((frame->type == UART_LINK_TYPE_KVM_CONTROL) ||
        (frame->type == UART_LINK_TYPE_KVM_EVENT))
    {
        cclHandleKvmIngress(frame);
        return;
    }
    if (UART_LINK_TYPE_CORE0_STATUS == frame->type)
    {
        statusWasRearming = cclState.core0StatusRearmRequired;
        if (cclCore0StatusSemanticValid(frame) == 0u)
        {
            /* 语义非法帧撤销业务事实，后续只能由安全非发车帧重建序列基线。 */
            if ((cclState.core0StatusValid != 0u) ||
                (cclState.core0SafetyState != CCL_CORE0_SAFETY_UNKNOWN))
            {
                cclInvalidateCore0Status(1u);
            }
            else
            {
                cclState.core0StatusRearmRequired = 1u;
            }
            cclState.rxErrorCount++;
            return;
        }
        if (cclState.core0StatusRearmRequired != 0u)
        {
            /* 单消息静默超时但wire序列仍连续时，允许前进的新帧在飞行中恢复。
             * 只有重复/旧seq或对端重启回退时，才要求安全未发车帧重建基线。 */
            uint8_t forward = (uint8_t) ((cclState.core0StatusWirePrimed != 0u) &&
                                         (cclWireSeqAdvanced(frame->sequence, cclState.core0StatusWireSeq) != 0u));
            if ((forward == 0u) && (cclCore0StatusIsSafeRearm(frame) == 0u)) return;
        }
        else if ((cclState.core0StatusWirePrimed != 0u) &&
                 (cclWireSeqAdvanced(frame->sequence, cclState.core0StatusWireSeq) == 0u))
        {
            return;
        }
    }
    coreDataReadKeyEvent(&ev);
    if (ev.ready != CORE1_DATA_READY_MAGIC)
    {
        /* 上电首帧前共享区可能未握手: 用零值起底 + 置 ready, 防 __no_init 垃圾。 */
        ev.linkUp = 1u;
        ev.controlActive = 0u;
        ev.core0SafetyState = 0u;
        ev.core0ArmProgress = 0u;
        ev.core0StatusFlags = 0u;
        ev.core0StatusValid = 0u;
        ev.core0SystemMode = 0u;
        ev.core0RgbIntent = 0u;
        ev.core2LinkLost = cclState.core2LinkLost;
        ev.core0AltReached = 0u;
        for (uint8_t i = 0u; i < sizeof(ev.padding); i++) ev.padding[i] = 0u;
        ev.ready = CORE1_DATA_READY_MAGIC;
    }

    if (UART_LINK_TYPE_CORE0_STATUS == frame->type)
    {
        ev.core0SafetyState = frame->safetyState;
        ev.core0ArmProgress = frame->armProgress;
        ev.core0StatusFlags = frame->statusFlags;
        ev.core0StatusValid = 1u;
        ev.core0SystemMode = (uint8_t) (frame->sysCtrl & UART_LINK_SYS_MODE_MASK);
        ev.core0RgbIntent = (uint8_t) ((frame->sysCtrl >> UART_LINK_SYS_RGB_SHIFT) & UART_LINK_SYS_RGB_MASK);
        ev.core0AltReached = ((frame->sysCtrl & UART_LINK_SYS_ALT_REACHED) != 0u) ? 1u : 0u;
        ev.linkUp = 1u; /* 收到 core0 帧即在线 */
        coreDataWriteKeyEvent(&ev);
        /* 本地镜像供 cm_7_0 取: 发车态(LAUNCHED) / 系统模式 / 到顶 / 蜂鸣码 / 安全态 */
        cclState.core0StatusFlags = frame->statusFlags;
        cclState.core0SysCtrl = frame->sysCtrl;
        cclState.core0Buzzer = frame->buzzer;
        cclState.core0SafetyState = frame->safetyState;
        cclState.core0StatusValid = 1u; /* 收到有效 CORE0_STATUS: 地面态判据置有效(断链 Poll 会清回 0) */
        cclState.lastCore0StatusTickMs = cclState.tickMs;
        cclState.core0StatusWireSeq = frame->sequence;
        cclState.core0StatusWirePrimed = 1u;
        cclState.core0StatusRearmRequired = 0u;
        if (statusWasRearming != 0u)
            cclState.core0PeerRearmPending = 1u;
    }
    else if (UART_LINK_TYPE_CORE0_POSE == frame->type)
    {
        core0PoseToVisionStruct pose;
        coreDataReadCore0Pose(&pose);
        if (pose.magic != CORE1_C0POSE_READY_MAGIC)
        {
            pose.seq32 = 0u;
            pose.padding[0] = 0u;
            pose.padding[1] = 0u;
            pose.padding[2] = 0u;
        }
        cclState.poseSeq32++;
        pose.magic = CORE1_C0POSE_READY_MAGIC;
        pose.seq32 = cclState.poseSeq32;
        pose.poseEpoch = frame->poseEpoch;
        pose.confidenceQ8 = frame->poseConfidenceQ8;
        pose.flags = frame->poseFlags;
        pose.uartSeq = frame->sequence;
        pose.xQ8 = frame->poseXQ8;
        pose.yQ8 = frame->poseYQ8;
        pose.orientationRad = frame->poseOrientationRad;
        coreDataWriteCore0Pose(&pose);
    }
    /* 其他帧(心跳)在 cclHandleByte 已处理, 不入此函数 */
}

void crossCoreLinkInit(void)
{
    cclState.rxHead = 0u;
    cclState.rxTail = 0u;
    cclState.rxCount = 0u;
    cclState.tickMs = 0u;
    cclState.lastRxTickMs = 0u;
    cclState.lastHeartbeatTickMs = 0u;
    cclState.linkPrimed = 0u;
    cclState.heartbeatSequence = 0u;
    cclState.motionSequence = 0u;
    cclState.statusSequence = 0u;
    cclState.producerBootSession = cclNextBootSession();
    cclState.kvmStatusSequence = 0u;
    cclState.kvmIngressSeq = 0u;
    cclState.core2LinkLost = 0u; /* 上电默认未失联; core0Loop 每轮按 RS-485 存活刷新 */
    cclState.requiredVisionFault = 1u;
    cclState.faultSource = REQUIRED_VISION_SOURCE_CORE1;
    cclState.faultClass = REQUIRED_VISION_FAULT_LINK;
    cclState.statusDirty = 1u;
    cclState.mode2LoraLandReq = 0u;
    cclState.beaconCount = 0u;
    cclState.beaconSearching = 0u;
    cclState.beaconSearchTimedOut = 0u;
    cclState.beaconStateValid = 0u;
    cclState.poseSeq32 = 0u;
    cclState.rxFrameCount = 0u;
    cclState.rxErrorCount = 0u;
    cclState.paramResponsePending = 0u;
    cclState.paramTxSequence = 0u;
    memset(&cclState.paramGlobalRequest, 0, sizeof(cclState.paramGlobalRequest));
    memset(&cclState.paramGlobalState, 0, sizeof(cclState.paramGlobalState));
    cclState.paramGlobalRequestPending = 0u;
    cclState.paramGlobalStateValid = 0u;
    cclState.paramGlobalStateDirty = 0u;
    cclState.paramGlobalTxSequence = 0u;
    cclState.lastParamGlobalStateTickMs = 0u;
    cclState.core0ControlActive = 0u;
    cclState.core0StatusFlags = 0u;
    cclState.core0SysCtrl = 0u;
    cclState.core0Buzzer = 0u;
    cclState.core0SafetyState = CCL_CORE0_SAFETY_UNKNOWN; /* 未收 CORE0_STATUS 前非 DISARMED(fail-closed) */
    cclState.core0StatusValid = 0u;
    cclState.lastCore0StatusTickMs = 0u;
    cclState.core0StatusWirePrimed = 0u;
    cclState.core0StatusWireSeq = 0u;
    cclState.core0StatusRearmRequired = 1u;
    cclState.core0PeerRearmPending = 0u;
    uartLinkProtoInit(&cclState.parser);

    uart_init(CCL_UART_NUM, CCL_BAUDRATE, CCL_UART_TX_PIN, CCL_UART_RX_PIN);
    uart_rx_interrupt(CCL_UART_NUM, 1u);

    /* 上电先写一帧共享内存(linkUp=0)，让菜单核握手 ready 有效。 */
    {
        keyEventToMenuStruct ev;
        ev.linkUp = 0u;
        ev.controlActive = 0u;
        ev.ready = CORE1_DATA_READY_MAGIC;
        ev.core0SafetyState = 0u;
        ev.core0ArmProgress = 0u;
        ev.core0StatusFlags = 0u;
        ev.core0StatusValid = 0u;
        ev.core0SystemMode = 0u;
        ev.core0RgbIntent = 0u;
        ev.core2LinkLost = 0u;
        ev.core0AltReached = 0u;
        for (uint8_t i = 0u; i < sizeof(ev.padding); i++) ev.padding[i] = 0u;
        coreDataWriteKeyEvent(&ev);
    }

    {
        core0PoseToVisionStruct pose;
        pose.magic = CORE1_C0POSE_READY_MAGIC;
        pose.seq32 = 0u;
        pose.poseEpoch = 0u;
        pose.confidenceQ8 = 0u;
        pose.flags = 0u;
        pose.uartSeq = 0u;
        pose.xQ8 = 0u;
        pose.yQ8 = 0u;
        pose.orientationRad = 0.0f;
        pose.padding[0] = 0u;
        pose.padding[1] = 0u;
        pose.padding[2] = 0u;
        coreDataWriteCore0Pose(&pose);
    }

    {
        core1KvmIngressStruct ingress;
        memset(&ingress, 0, sizeof(ingress));
        ingress.magic = CORE1_DATA_READY_MAGIC;
        coreDataWriteKvmIngress(&ingress);
    }

    cclState.initReadyFlag = 1u;
}

void crossCoreLinkPit1ms(void)
{
    if (!cclState.initReadyFlag) return;

    cclState.tickMs++;
}

void crossCoreLinkPoll(void)
{
    core1KvmStatusStruct kvmStatus;
    uint8_t kvmStatusValid;
    uint8_t kvmStatusSent = 0u;
    if (!cclState.initReadyFlag) return;

    uartLinkFrameStruct frame;
    uint8_t linkAlive = crossCoreLinkIsCore0Alive();

    /* EVENT保持到cm7_1按事件身份消费；CONTROL仍只代表本次Poll的新租约事实。 */
    cclState.kvmIngressBatchFlags = 0u;
    while (cclPopFrame(&frame))
    {
        cclHandleFrame(&frame);
    }
    linkAlive = crossCoreLinkIsCore0Alive();

    /* fail-closed: core0 断链即作废 CORE0_STATUS 派生态。
     * 重连后 core0StatusValid 保持 0，直到新 CORE0_STATUS 帧到达才重新置 1，
     * 杜绝"刚重连未收状态帧却沿用断链前发车/模式/蜂鸣/安全态"。 */
    if ((!crossCoreLinkIsCore0Alive() ||
            ((cclState.core0StatusValid != 0u) &&
                ((uint32_t) (cclState.tickMs - cclState.lastCore0StatusTickMs) >= CCL_CORE0_STATUS_LOST_MS))) &&
        ((cclState.core0StatusValid != 0u) ||
            (cclState.core0SafetyState != CCL_CORE0_SAFETY_UNKNOWN)))
    {
        cclInvalidateCore0Status(1u);
    }

    /* 链路存活态/操控态变化时刷新共享内存(linkUp + controlActive), 让菜单核及时感知。
     * 断联时 controlActive 强制为 0；共享区 cm_7_0 单写/cm_7_1 单读。 */
    {
        uint8_t ctrl = (linkAlive && cclState.core0ControlActive) ? 1u : 0u;
        keyEventToMenuStruct ev;
        coreDataReadKeyEvent(&ev);
        if (ev.ready == CORE1_DATA_READY_MAGIC && (ev.linkUp != linkAlive || ev.controlActive != ctrl ||
                                                      ev.core2LinkLost != cclState.core2LinkLost))
        {
            ev.linkUp = linkAlive;
            ev.controlActive = ctrl;
            ev.core2LinkLost = cclState.core2LinkLost;
            coreDataWriteKeyEvent(&ev);
        }
    }

    kvmStatusValid = coreDataTryReadKvmStatus(&kvmStatus);
    if ((kvmStatusValid != 0u) && (cclKvmStatusSemanticChanged(&kvmStatus) != 0u))
    {
        cclSendKvmStatus(&kvmStatus);
        kvmStatusSent = 1u;
    }

    if (cclState.statusDirty != 0u) cclSendStatus();
    if ((uint32_t) (cclState.tickMs - cclState.lastHeartbeatTickMs) >= CCL_HEARTBEAT_MS)
    {
        cclState.lastHeartbeatTickMs = cclState.tickMs;
        cclSendHeartbeat();
        cclSendStatus(); /* 与心跳同周期上报 core2 断联位给 core0(常发, 不受 MOTION 门控) */
        if ((kvmStatusValid != 0u) && (kvmStatusSent == 0u))
        {
            cclSendKvmStatus(&kvmStatus);
        }
    }
    if ((cclState.paramGlobalStateValid != 0u) &&
        ((cclState.paramGlobalStateDirty != 0u) ||
         ((uint32_t) (cclState.tickMs - cclState.lastParamGlobalStateTickMs) >=
             CCL_PARAM_GLOBAL_STATE_TX_MS)))
        cclSendParamGlobalState();
}

void crossCoreLinkRxIrqHandler(void)
{
    uint8_t data;
    if (uart_query_byte(CCL_UART_NUM, &data))
    {
        cclHandleByte(data);
    }
}

uint8_t crossCoreLinkSendParamRequest(const uartLinkFrameStruct *request)
{
    uint8_t buffer[UART_LINK_FRAME_LENGTH_KVM_STATUS];
    uartLinkFrameStruct frame;
    if (request == NULL || request->paramLength > UART_LINK_PARAM_DATA_BYTES)
        return 0u;
    frame = *request;
    frame.type = UART_LINK_TYPE_PARAM_REQUEST;
    frame.sequence = cclState.paramTxSequence++;
    if (uartLinkProtoEncode(&frame, buffer, sizeof(buffer)) != UART_LINK_PROTO_STATUS_OK)
        return 0u;
    uart_write_buffer(CCL_UART_NUM, buffer, sizeof(buffer));
    return 1u;
}

uint8_t crossCoreLinkTakeParamResponse(uartLinkFrameStruct *response)
{
    if (response == NULL || !cclState.paramResponsePending) return 0u;
    *response = cclState.paramResponse;
    cclState.paramResponsePending = 0u;
    return 1u;
}

void crossCoreLinkPublishParamGlobalState(const paramSyncGlobalState *state)
{
    if ((state == 0) || (paramSyncGlobalStateIsValid(state) == 0u)) return;
    cclState.paramGlobalState = *state;
    cclState.paramGlobalStateValid = 1u;
    cclState.paramGlobalStateDirty = 1u;
}

uint8_t crossCoreLinkTakeParamGlobalRequest(paramSyncGlobalRequest *request)
{
    uint8_t valid = 0u;
    if (request == 0) return 0u;
    uart_rx_interrupt(CCL_UART_NUM, 0u);
    if (cclState.paramGlobalRequestPending == 0u)
    {
        uart_rx_interrupt(CCL_UART_NUM, 1u);
        return 0u;
    }
    if (paramSyncGlobalRequestIsValid(&cclState.paramGlobalRequest) == 0u)
    {
        cclState.paramGlobalRequestPending = 0u;
    }
    else
    {
        *request = cclState.paramGlobalRequest;
        cclState.paramGlobalRequestPending = 0u;
        valid = 1u;
    }
    uart_rx_interrupt(CCL_UART_NUM, 1u);
    return valid;
}

void crossCoreLinkSendMotion(float vx, float vy, float wz, uint8_t remoteTakeoffReq)
{
    uint8_t buffer[UART_LINK_FRAME_LENGTH_MOTION];
    uartLinkFrameStruct frame;
    if (!cclState.initReadyFlag) return;
    frame.type = UART_LINK_TYPE_MOTION;
    frame.sequence = cclState.motionSequence;
    frame.motionVx = vx;
    frame.motionVy = vy;
    frame.motionWz = wz;
    /* flags bit0=remoteTakeoffReq：模式3 车 LoRa S3+S4 请求中转给 core0，由 core0 按阶段解释。 */
    frame.motionFlags = remoteTakeoffReq ? UART_LINK_MOTION_FLAG_TAKEOFF_REQ : 0u;
    frame.producerBootSession = cclState.producerBootSession;
    cclEncodeWriteAdvance(&frame, buffer, UART_LINK_FRAME_LENGTH_MOTION,
        &cclState.motionSequence);
}

static uint8_t crossCoreLinkIsCore0Alive(void)
{
    return (cclState.linkPrimed &&
               (uint32_t) (cclState.tickMs - cclState.lastRxTickMs) < CCL_LINK_LOST_MS)
               ? 1u
               : 0u;
}

/* 设置模式2 LoRa 双肩键缓降请求位。该位与 MOTION flags bit0 解耦：
 * 模式2只经 STATUS bit2 转发给 core0 进入缓降，绝不触发起飞时序。 */
static void crossCoreLinkSetMode2LoraLandReq(uint8_t req)
{
    cclState.mode2LoraLandReq = req ? 1u : 0u;
}

/* 设置 RS-485↔core2 断联位(core0Loop 前台每轮按 core1Core2Alive() 调)。
 * cclSendStatus 与心跳同周期(200ms)把此位经 STATUS 帧 linkFlags bit1 上报 core0 供缓降聚合。 */
static void crossCoreLinkSetCore2LinkLost(uint8_t lost)
{
    uint8_t val = lost ? 1u : 0u;
    if (cclState.core2LinkLost != val)
    {
        keyEventToMenuStruct ev;
        cclState.core2LinkLost = val;
        coreDataReadKeyEvent(&ev);
        if (ev.ready == CORE1_DATA_READY_MAGIC)
        {
            ev.core2LinkLost = val;
            coreDataWriteKeyEvent(&ev);
        }
    }
}

/* 设置通用必需视觉故障事实。调用方合并物理链路、协议、相机、配置、标定与plan ready/新鲜度门；
 * 本owner只缓存并随固定14B STATUS bit3发送，Core0始终解释。 */
void crossCoreLinkGetStatus(crossCoreLinkStatusStruct *out)
{
    uint32_t now;
    uint32_t lastRx;
    uint8_t alive;
    uint8_t statusValid;
    uint8_t sysCtrl;
    if (out == NULL) return;

    /* 单次捕获存活时基与状态字，避免恰逢600ms边沿时由多个碎 getter
     * 拼出跨时刻组合。状态字段只由本前台 Poll 提交，tick/lastRx 为32位原子读。 */
    now = cclState.tickMs;
    lastRx = cclState.lastRxTickMs;
    alive = (uint8_t) ((cclState.linkPrimed != 0u) &&
                       ((uint32_t) (now - lastRx) < CCL_LINK_LOST_MS));
    statusValid = (uint8_t) ((alive != 0u) &&
                             (cclState.core0StatusValid != 0u) &&
                             ((uint32_t) (now - cclState.lastCore0StatusTickMs) < CCL_CORE0_STATUS_LOST_MS));
    sysCtrl = cclState.core0SysCtrl;

    out->core0Alive = alive;
    out->core0StatusValid = statusValid;
    out->core0SafetyState = (statusValid != 0u) ? cclState.core0SafetyState : CCL_CORE0_SAFETY_UNKNOWN;
    out->core0Launched = (uint8_t) ((statusValid != 0u) &&
                                    ((cclState.core0StatusFlags & UART_LINK_C0_FLAG_LAUNCHED) != 0u));
    out->systemMode = (statusValid != 0u) ? (uint8_t) (sysCtrl & UART_LINK_SYS_MODE_MASK) : 0u;
    out->rgbIntent = (statusValid != 0u) ? (uint8_t) ((sysCtrl >> UART_LINK_SYS_RGB_SHIFT) & UART_LINK_SYS_RGB_MASK) : 0u;
    out->altReached = (uint8_t) ((statusValid != 0u) &&
                                 ((sysCtrl & UART_LINK_SYS_ALT_REACHED) != 0u));
    out->buzzer = (statusValid != 0u) ? cclState.core0Buzzer : 0u;
}

uint8_t crossCoreLinkTakeCore0PeerRearm(void)
{
    uint8_t pending = cclState.core0PeerRearmPending;
    cclState.core0PeerRearmPending = 0u;
    return pending;
}

void crossCoreLinkPublishLocalFacts(const crossCoreLinkLocalFactsStruct *facts)
{
    uint8_t active;
    uint8_t source;
    uint8_t faultClass;
    if (facts == NULL) return;
    crossCoreLinkSetCore2LinkLost(facts->core2LinkLost);
    active = facts->core2AttitudeFault ? 1u : 0u;
    if (cclState.core2AttitudeFault != active)
    {
        cclState.core2AttitudeFault = active;
        cclState.statusDirty = 1u;
    }
    active = facts->requiredVisionFault ? 1u : 0u;
    source = active ? facts->faultSource : REQUIRED_VISION_SOURCE_NONE;
    faultClass = active ? facts->faultClass : REQUIRED_VISION_FAULT_NONE;
    if ((cclState.requiredVisionFault != active) ||
        (cclState.faultSource != source) ||
        (cclState.faultClass != faultClass))
    {
        cclState.requiredVisionFault = active;
        cclState.faultSource = source;
        cclState.faultClass = faultClass;
        cclState.statusDirty = 1u;
    }
    crossCoreLinkSetMode2LoraLandReq(facts->mode2LoraLandReq);
    cclState.beaconCount = facts->beaconCount;
    cclState.beaconSearching = facts->beaconSearching ? 1u : 0u;
    cclState.beaconSearchTimedOut = facts->beaconSearchTimedOut ? 1u : 0u;
    cclState.beaconStateValid = facts->beaconStateValid ? 1u : 0u;
}
