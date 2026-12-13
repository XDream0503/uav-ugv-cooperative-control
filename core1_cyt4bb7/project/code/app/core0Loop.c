#include "core0Loop.h"

#include <math.h>
#include <string.h>

#include "zf_driver_pit.h"

#include "crossCoreLink.h"
#include "uartLinkProto.h"     /* UART_LINK_SYS_MODE_*(系统模式线值，决定下发 core2 控制源) */
#include "chassisLink.h"       /* RS-485 协议常量(MSG/cmd 位) + chassisLinkSendCommand(core1 作总线主发命令) */
#include "coreDataTransfer.h"  /* planToLinkStruct/coreDataReadPlan */
#include "core1MotionTxFence.h"
#include "core1TakeoffEpochIdentity.h"
#include "paramSyncGateway.h"
#include "paramSyncPlatformPolicy.h"

typedef char core1_buzzer_bridge_value_assert[(UART_LINK_BUZZER_SILENT == CHASSIS_LINK_BUZZER_SILENT && UART_LINK_BUZZER_1HZ == CHASSIS_LINK_BUZZER_1HZ && UART_LINK_BUZZER_LONG == CHASSIS_LINK_BUZZER_LONG && UART_LINK_BUZZER_3S == CHASSIS_LINK_BUZZER_3S && UART_LINK_BUZZER_WARN == CHASSIS_LINK_BUZZER_WARN && UART_LINK_BUZZER_ARMED_IDLE == CHASSIS_LINK_BUZZER_ARMED_IDLE && UART_LINK_BUZZER_WAITING == CHASSIS_LINK_BUZZER_WAITING && UART_LINK_BUZZER_THREE_BEEPS == CHASSIS_LINK_BUZZER_THREE_BEEPS) ? 1 : -1];
typedef char core1_takeoff_flag_bridge_value_assert[(UART_LINK_MOTION_FLAG_TAKEOFF_REQ == CHASSIS_LINK_LORA_FLAG_TAKEOFF_REQ) ? 1 : -1];

/* core1 作 RS-485 总线主：固定周期发 MSG_COMMAND 作"请求"，core2 收到后才回一帧应答
 * (半双工串行化, 避免碰撞)。周期取 10ms：命令(~1.56ms)+core2 应答(~1.56ms) 往返 <4ms，
 * 10ms 周期留足余量；core2 链路超时 500ms，10ms 远快于超时, 保活无忧。 */
#define RS485_COMMAND_PERIOD_MS (10u)

/* core2 链路断联判据(core1 测): RS-485 应答静默超此时长 → 判 core2 断联, 经 STATUS 帧上报 core0 缓降。
 * core1 每 10ms 轮询、core2 收到命令即应答, 500ms(50 次轮询无应答)足够稳健, 远快于飞行缓降时间尺度。
 * 注: core0 链路丢时 core1 仍发 ESTOP 命令(仍轮询), core2 仍应答 → 不会被误判为 core2 断联。 */
#define AG_CORE1_RS485_LOST_MS (500u)

/* core2 的 LoRa 双肩键请求保持约700ms。core1 仅在短时无 TELEMETRY 时保留最近置位，
 * 以覆盖 STATUS 200ms 周期；收到清零 TELEMETRY、模式切走或 core2 失链立即清零。 */
#define MODE2_LORA_LAND_REQ_STALE_MS (300u)

typedef struct
{
    volatile uint32_t loopMs;
    uint32_t rs485LastCommandMs;
    uint32_t rs485LastReplyMs;
    uint32_t mode2LoraLandReqLastMs;
    uint32_t rs485CommandRequestMs;
    uint32_t planLastSeq;
    uint32_t planProducerBootGeneration;
    uint32_t planLastUpdateMs;
    planToLinkStruct lastGoodPlan;
    volatile uint8_t initReady;
    uint8_t rs485ReplyPrimed;
    uint8_t mode2LoraLandReqPrimed;
    uint8_t mode2LoraLandReqLevel;
    uint8_t mode2LoraLandReqPublished;
    uint8_t core2AttitudeFaultLevel;
    uint8_t rs485CommandReplyOutstanding;
    uint8_t planSeqPrimed;
    uint8_t lastGoodPlanValid;
    uint8_t mode2MotionNonzeroSent;
    uint8_t mode2MotionGateReady;
    core1MotionTxFenceState motionTxFence;
    core1TakeoffEpochIdentityState takeoffEpochIdentity;
    core1ParamSyncObserverBridgeCache observerParamBridge[2];
} core0RuntimeContextStruct;

static core0RuntimeContextStruct runtimeContext;

#define initReadyFlag                runtimeContext.initReady
#define rs485LastCommandMs           runtimeContext.rs485LastCommandMs
#define rs485LastReplyMs             runtimeContext.rs485LastReplyMs
#define mode2LoraLandReqLastMs       runtimeContext.mode2LoraLandReqLastMs
#define rs485ReplyPrimed             runtimeContext.rs485ReplyPrimed
#define mode2LoraLandReqPrimed       runtimeContext.mode2LoraLandReqPrimed
#define runtimeMode2LoraLandReqLevel runtimeContext.mode2LoraLandReqLevel
#define mode2LoraLandReqPublished    runtimeContext.mode2LoraLandReqPublished
#define planLastSeq                  runtimeContext.planLastSeq
#define planLastUpdateMs             runtimeContext.planLastUpdateMs
#define planSeqPrimed                runtimeContext.planSeqPrimed
#define loopMs                       runtimeContext.loopMs

static void core1ResetMotionTxFence(void)
{
    core1MotionTxFenceReset(&runtimeContext.motionTxFence);
    runtimeContext.mode2MotionNonzeroSent = 0u;
}

static uint8_t core1SendMotionWithZeroFence(float vx, float vy, float wz, uint8_t flags)
{
    core1MotionTxFenceFrame frame;
    uint8_t requestSent = core1MotionTxFencePrepare(
        &runtimeContext.motionTxFence, loopMs, vx, vy, wz, flags, &frame);
    crossCoreLinkSendMotion(frame.vx, frame.vy, frame.wz, frame.flags);
    return requestSent;
}
#define REQUIRED_VISION_PLAN_STALE_MS (600u) /* cm_7_1 plan 停更时无法证明必需视觉安全，fail-closed */

/* core2 是否在线(RS-485 应答未超时)。供经 crossCoreLink STATUS 帧上报 core0 断联聚合缓降。 */
static uint8_t core1Core2Alive(void)
{
    return (rs485ReplyPrimed &&
               (uint32_t) (loopMs - rs485LastReplyMs) < AG_CORE1_RS485_LOST_MS)
               ? 1u
               : 0u;
}

static uint16_t core1AgeMs(uint8_t primed, uint32_t lastMs, uint16_t limit)
{
    uint32_t age = primed ? (uint32_t) (loopMs - lastMs) : (uint32_t) limit;
    return (age < (uint32_t) limit) ? (uint16_t) age : limit;
}

void processInit(void)
{
    memset(runtimeContext.observerParamBridge, 0,
        sizeof(runtimeContext.observerParamBridge));
    paramSyncGatewayInit();
    /* 核间单线双向链路(UART_1/P04 ↔ core0 P10): 收 core0 透传按键→共享内存, 周期发心跳。
     * 替代原 uartLinkTest RESPONDER(已移除)。 */
    crossCoreLinkInit();
    /* RS-485(UART_4/P14, THVD1450): 收 core2 LoRa 遥控值, 中转给 core0 做无人机前馈。 */
    chassisLinkInit();
    pit_ms_init(PIT_CH0, 1u);
    initReadyFlag = 1u;
}

void pitProcess0(void)
{
    if (!initReadyFlag)
    {
        return;
    }

    crossCoreLinkPit1ms();

    loopMs++; /* 自由 ms 计时，供链路静默与请求年龄计算。 */

    /* 周期与静默年龄都由单调 loopMs 派生，ISR 不再与前台竞争清零标志。 */
}

void whileProcess(void)
{
    planToLinkStruct plan;
    planToLinkStruct sampledPlan;
    crossCoreLinkStatusStruct linkBeforePoll;
    crossCoreLinkStatusStruct linkAfterPoll;
    crossCoreLinkLocalFactsStruct localFacts;
    uint8_t requiredVisionFault = 0u;
    uint8_t visionFaultSource = REQUIRED_VISION_SOURCE_NONE;
    uint8_t visionFaultClass = REQUIRED_VISION_FAULT_NONE;
    float loraReplyVx = 0.0f;
    float loraReplyVy = 0.0f;
    float loraReplyWz = 0.0f;
    uint8_t loraReplyValid = 0u;
    uint8_t remoteTakeoffReq = 0u;
    uint8_t mode2MotionGateReady = 0u;
    uint8_t takeoffIdentityReady;
    uint8_t rs485CommandSent = 0u;
    core1TakeoffEpochIdentityInput takeoffIdentityInput;

    if (!initReadyFlag)
    {
        paramSyncGatewayPoll(loopMs);
        return;
    }

    /* planRegion 本轮只读一次：既供 Core3 必需链路安全事实，也供 10ms RS-485 派发，避免同拍多次
     * invalidate/read 得到不同快照。读取碰撞与重复/旧seq保持last-good；只有wrap-aware新seq更新缓存和时间戳。 */
    if ((coreDataReadPlan(&sampledPlan) != 0u) &&
        (sampledPlan.magic == CORE1_PLAN_READY_MAGIC) &&
        (sampledPlan.producerBootGeneration != 0u))
    {
        if ((planSeqPrimed == 0u) ||
            (sampledPlan.producerBootGeneration != runtimeContext.planProducerBootGeneration) ||
            ((int32_t) (sampledPlan.seq - planLastSeq) > 0))
        {
            if (sampledPlan.producerBootGeneration != runtimeContext.planProducerBootGeneration)
            {
                memset(&runtimeContext.lastGoodPlan, 0, sizeof(runtimeContext.lastGoodPlan));
                runtimeContext.lastGoodPlanValid = 0u;
                runtimeContext.mode2MotionGateReady = 0u;
                core1ResetMotionTxFence();
                runtimeContext.planProducerBootGeneration = sampledPlan.producerBootGeneration;
            }
            runtimeContext.lastGoodPlan = sampledPlan;
            runtimeContext.lastGoodPlanValid = 1u;
            planLastSeq = sampledPlan.seq;
            planLastUpdateMs = loopMs;
            planSeqPrimed = 1u;
        }
    }
    if (runtimeContext.lastGoodPlanValid != 0u)
    {
        plan = runtimeContext.lastGoodPlan;
    }
    else
    {
        memset(&plan, 0, sizeof(plan));
    }
    crossCoreLinkGetStatus(&linkBeforePoll);
    /* STATUS bit3始终携带通用必需视觉故障事实。plan身份无效或停更时本核无法证明安全，
     * fail-closed置1；有效plan持续刷新该事实。 */
    if ((plan.magic != CORE1_PLAN_READY_MAGIC) ||
        (core1AgeMs(planSeqPrimed, planLastUpdateMs, REQUIRED_VISION_PLAN_STALE_MS) >=
            REQUIRED_VISION_PLAN_STALE_MS))
    {
        requiredVisionFault = 1u;
        visionFaultSource = REQUIRED_VISION_SOURCE_CORE1;
        visionFaultClass = REQUIRED_VISION_FAULT_BRIDGE;
    }
    else if (plan.requiredVisionFault != 0u)
    {
        requiredVisionFault = 1u;
        visionFaultSource = plan.faultSource;
        visionFaultClass = plan.faultClass;
    }

    /* 先排空上一条RS-485请求的Core2应答，再冻结并发布本拍本地事实。旧实现先发STATUS、
     * 后消费清零TELEMETRY，恰逢200ms发送点时会把上一拍M2高电平多发一帧。 */
    {
        uint8_t mode = linkBeforePoll.systemMode;
        chassisLinkReplyStruct decoded;
        while (chassisLinkPollReply(&decoded) != 0u)
        {
            runtimeContext.rs485CommandReplyOutstanding = 0u;
            rs485LastReplyMs = loopMs;
            rs485ReplyPrimed = 1u;
            runtimeContext.core2AttitudeFaultLevel = decoded.attitudeFault;
            if (decoded.motionValid)
            {
                loraReplyVx = decoded.vx;
                loraReplyVy = decoded.vy;
                loraReplyWz = decoded.wz;
                loraReplyValid = 1u;
            }
            if (decoded.remoteTakeoffReq != 0u)
            {
                remoteTakeoffReq = 1u;
            }
            if (decoded.mode2LoraLandReqPresent != 0u)
            {
                if (decoded.mode2LoraLandReqLevel != 0u)
                {
                    runtimeMode2LoraLandReqLevel = 1u;
                    mode2LoraLandReqLastMs = loopMs;
                    mode2LoraLandReqPrimed = 1u;
                }
                else
                {
                    runtimeMode2LoraLandReqLevel = 0u;
                    mode2LoraLandReqPrimed = 0u;
                }
            }
        }
        {
            uint8_t core2Alive = core1Core2Alive();
            if ((mode != UART_LINK_SYS_MODE_RS485_AUTO) || !core2Alive ||
                (core1AgeMs(mode2LoraLandReqPrimed, mode2LoraLandReqLastMs,
                     MODE2_LORA_LAND_REQ_STALE_MS) >= MODE2_LORA_LAND_REQ_STALE_MS))
            {
                runtimeMode2LoraLandReqLevel = 0u;
                if ((mode != UART_LINK_SYS_MODE_RS485_AUTO) || !core2Alive)
                {
                    mode2LoraLandReqPrimed = 0u;
                }
            }
            mode2LoraLandReqPublished = (uint8_t) ((mode == UART_LINK_SYS_MODE_RS485_AUTO) && core2Alive &&
                                                   (runtimeMode2LoraLandReqLevel != 0u));
        }
    }

    /* 上报 core2 链路存活给 crossCoreLink：经 STATUS 帧(与心跳同周期 200ms 常发)转发 core0，
     * core0 landingSupervisor 聚合 (!core1Alive || core2Lost) → 任一断联缓降。每轮刷新，发由 Poll 节流。 */
    localFacts.core2LinkLost = core1Core2Alive() ? 0u : 1u;
    localFacts.core2AttitudeFault = localFacts.core2LinkLost ? 0u : runtimeContext.core2AttitudeFaultLevel;
    localFacts.requiredVisionFault = requiredVisionFault;
    localFacts.faultSource = visionFaultSource;
    localFacts.faultClass = visionFaultClass;
    localFacts.mode2LoraLandReq = mode2LoraLandReqPublished;
    localFacts.beaconStateValid = (uint8_t) ((plan.magic == CORE1_PLAN_READY_MAGIC) &&
                                             planSeqPrimed && (plan.planTimeoutMs != 0u) &&
                                             (core1AgeMs(planSeqPrimed, planLastUpdateMs, 0xFFFFu) < plan.planTimeoutMs));
    localFacts.beaconCount = localFacts.beaconStateValid ? plan.beaconCount : 0u;
    localFacts.beaconSearching = localFacts.beaconStateValid ? plan.beaconSearching : 0u;
    localFacts.beaconSearchTimedOut = localFacts.beaconStateValid ? plan.beaconSearchTimedOut : 0u;
    crossCoreLinkPublishLocalFacts(&localFacts);

    crossCoreLinkPoll();
    if (crossCoreLinkTakeCore0PeerRearm() != 0u)
    {
        core1ResetMotionTxFence();
    }
    crossCoreLinkGetStatus(&linkAfterPoll);
    /* 本拍唯一一次plan采样和两条安全链路的RX排空均已完成。网关复用
     * 最新last-good与停车事实，避免读碰撞清桥或沿用上一拍状态接收请求。 */
    paramSyncGatewayPoll(loopMs);
    if (linkAfterPoll.core0Alive == 0u)
    {
        /* 物理失链期间不发送MOTION，并撤销发送身份。重连后的第一次真实请求
         * 必经core1SendMotionWithZeroFence先发零，闭合Core0超时后的rearm契约。 */
        core1ResetMotionTxFence();
    }

    /* 模式2每个飞行episode必须观察到cm_7_1发布的新
     * (producerBootGeneration,takeoffMotionEpoch)元组和新鲜解锁plan。
     * producer重启时即使epoch数值与旧代碰撞，新代身份仍可在自身安全门解锁后恢复；
     * STATUS空窗及飞行中altReached短暂撤销只归零，不重登记活动episode基线。 */
    memset(&takeoffIdentityInput, 0, sizeof(takeoffIdentityInput));
    takeoffIdentityInput.planIdentityValid = (uint8_t) (plan.magic == CORE1_PLAN_READY_MAGIC &&
                                                        plan.producerBootGeneration != 0u);
    takeoffIdentityInput.planProducerGeneration =
        plan.producerBootGeneration;
    takeoffIdentityInput.planEpoch = plan.takeoffMotionEpoch;
    takeoffIdentityInput.core0StatusUsable = (uint8_t) (linkAfterPoll.core0Alive != 0u &&
                                                        linkAfterPoll.core0StatusValid != 0u);
    takeoffIdentityInput.mode2Active = (uint8_t) (linkAfterPoll.systemMode == UART_LINK_SYS_MODE_RS485_AUTO);
    takeoffIdentityInput.launched = linkAfterPoll.core0Launched;
    takeoffIdentityInput.altReached = linkAfterPoll.altReached;
    takeoffIdentityReady = core1TakeoffEpochIdentityStep(
        &runtimeContext.takeoffEpochIdentity, &takeoffIdentityInput);
    mode2MotionGateReady = (uint8_t) (takeoffIdentityReady != 0u &&
                                      plan.magic == CORE1_PLAN_READY_MAGIC &&
                                      core1PlanMotionSemanticsValid(&plan) != 0u &&
                                      plan.dispatchEnable != 0u && plan.motionUnlocked != 0u &&
                                      plan.takeoffMotionEpoch != 0u &&
                                      core1AgeMs(planSeqPrimed, planLastUpdateMs, 0xFFFFu) < plan.planTimeoutMs &&
                                      chassisLinkMotionValid(plan.vx, plan.vy, plan.wz));
    runtimeContext.mode2MotionGateReady = mode2MotionGateReady;

    /* RS-485 总线主: 周期发 MSG_COMMAND(请求), 驱动 core2 回应答帧。命令携带发车门控位 + sysByte:
     *   core0 链路活 → ENABLE; core0 已发车(闭环) → LAUNCH; core0 链路丢 → ESTOP(车停)。
     *   sysByte: 控制源按 core0 系统模式(模式3→LoRa, 模式1/2/未设→485, 覆盖 core2 本地源) + 中转 core0 蜂鸣码。
     *   运动 vx/vy/wz: 模式2(RS485自主)且 cm_7_1 规划新鲜有效时取 planRegion；模式1/3/未设保持零速。
     * 先发命令再 Poll 收 core2 应答(本轮发完即切回收, 应答多在后续 whileProcess 轮次收到)。 */
    if ((uint32_t) (loopMs - rs485LastCommandMs) >= RS485_COMMAND_PERIOD_MS &&
        paramSyncGatewayCore2ReplyTurnaroundActive(loopMs) == 0u)
    {
        uint8_t cmd = 0u;
        uint8_t sysByte = 0u;
        uint8_t buzzer;
        uint8_t mode = linkAfterPoll.systemMode;
        float vx = 0.0f, vy = 0.0f, wz = 0.0f; /* 下发 core2 的运动量, 默认零速 */
        rs485LastCommandMs = loopMs;
        if (linkAfterPoll.core0Alive &&
            linkAfterPoll.core0StatusValid)
        {
            cmd |= CHASSIS_LINK_CMD_ENABLE;
            cmd |= CHASSIS_LINK_CMD_CORE0_ALIVE; /* 转告 core2：core0 核间链路活（供 core2 等待屏全链路门控 + 全通蜂鸣三声） */
            /* 车发车门控接飞机到顶信号：飞机已发车(闭环) 且 自动起飞时序已到巡航高(altReached)
             * 才置 LAUNCH。到顶前 altReached=0 → 车禁主动移动，避免起飞期(等待/爬高)车先动撞系留机。 */
            if (linkAfterPoll.core0Launched && linkAfterPoll.altReached &&
                (mode != UART_LINK_SYS_MODE_RS485_AUTO ||
                    mode2MotionGateReady != 0u))
            {
                cmd |= CHASSIS_LINK_CMD_LAUNCH;
            }
        }
        else
        {
            cmd |= CHASSIS_LINK_CMD_ESTOP; /* core0 链路丢 → 命令车急停/等待 */
        }
        /* 控制源: core0 系统模式 3(LoRa 转发) → LoRa, 其余(车不动/RS-485自主/未设) → RS-485。 */
        if (mode == UART_LINK_SYS_MODE_LORA_FWD)
        {
            sysByte |= CHASSIS_LINK_SYS_SOURCE_LORA;
        }
        /* 中转 core0 蜂鸣模式码(uartLinkProto 与 chassisLink BUZZER_* 同值)给 core2 代鸣。 */
        buzzer = (uint8_t) (linkAfterPoll.buzzer & CHASSIS_LINK_SYS_BUZZER_MASK);
        sysByte |= (uint8_t) (buzzer << CHASSIS_LINK_SYS_BUZZER_SHIFT);

        /* 运动来源: 仅"模式2(RS485自主) + 规划新鲜有效 + 派发开关开 + 三轴有效"才用 cm_7_1 规划值; 否则零速。
         * 派发总开关/超时改运行时(随 planToLinkStruct 跨核传来, 无编译期宏)。模式1(车不动)/模式3(LoRa转发)
         * 恒零速——模式3 车用本地 LoRa, 不消费此 vx/vy/wz。Core1 beaconNavigator 负责规划幅值/斜率/Min/TD;
         * Core2 仍按车体物理边界钳位并做麦轮归一化。非法(NaN/Inf/越界) plan fail-closed 归零。 */
        if (mode == UART_LINK_SYS_MODE_RS485_AUTO && mode2MotionGateReady != 0u)
        {
            (void) core1PlanExtractMotion(&plan, &vx, &vy, &wz);
        }
        chassisLinkSendCommand(vx, vy, wz, cmd, sysByte);
        runtimeContext.rs485CommandRequestMs = loopMs;
        runtimeContext.rs485CommandReplyOutstanding = 1u;
        rs485CommandSent = 1u;

        /* 抄送 core0 飞控前馈：模式2非零值实时发送；非零→零、规划失效或退出模式2时
         * 只发一次显式零边沿，稳态零不周期续鲜。首次/静默300ms后的真实值先经过零fence，
         * 下一拍再发送非零。模式3 LoRa→MOTION在下方应答块处理，与此按模式互斥。 */
        if (linkAfterPoll.core0Alive && mode == UART_LINK_SYS_MODE_RS485_AUTO &&
            (vx != 0.0f || vy != 0.0f || wz != 0.0f))
        {
            runtimeContext.mode2MotionNonzeroSent =
                core1SendMotionWithZeroFence(vx, vy, wz, 0u);
        }
        else if (runtimeContext.mode2MotionNonzeroSent != 0u)
        {
            (void) core1SendMotionWithZeroFence(0.0f, 0.0f, 0.0f, 0u);
            runtimeContext.mode2MotionNonzeroSent = 0u;
        }
    }

    /* 参数事务只能占用本拍未发送控制命令的RS-485空隙；命令/心跳始终优先。 */
    paramSyncGatewayServiceExternal(loopMs, (uint8_t) (
        rs485CommandSent == 0u &&
        (runtimeContext.rs485CommandReplyOutstanding == 0u ||
         (uint32_t) (loopMs - runtimeContext.rs485CommandRequestMs) >=
            PARAM_SYNC_GATEWAY_RS485_REPLY_GUARD_MS) &&
        (uint32_t) (loopMs - rs485LastCommandMs) +
            PARAM_SYNC_GATEWAY_RS485_REPLY_GUARD_MS <
            RS485_COMMAND_PERIOD_MS));

    /* 仅在收到有效运动帧时发MOTION。应答已在本拍发布STATUS事实前排空；这里等待
     * crossCoreLinkPoll更新Core0链路身份后再决定是否转发，保持重连zero-fence契约。 */
    if ((loraReplyValid != 0u) &&
        (linkAfterPoll.core0Alive != 0u) &&
        (linkAfterPoll.systemMode == UART_LINK_SYS_MODE_LORA_FWD))
    {
        (void) core1SendMotionWithZeroFence(
            loraReplyVx, loraReplyVy, loraReplyWz, remoteTakeoffReq);
    }

}

uint8_t paramSyncGatewayPlatformTargetMask(void)
{
    crossCoreLinkStatusStruct link;
    uint8_t mask = 0u;
    crossCoreLinkGetStatus(&link);
    if (initReadyFlag != 0u) mask |= 0x02u;
    if (link.core0Alive && link.core0StatusValid) mask |= 0x01u;
    if (core1Core2Alive()) mask |= 0x04u;
    if (core1ParamSyncObserverBridgeReady(
            &runtimeContext.observerParamBridge[0], loopMs) != 0u)
        mask |= 0x08u;
    if (core1ParamSyncObserverBridgeReady(
            &runtimeContext.observerParamBridge[1], loopMs) != 0u)
        mask |= 0x10u;
    return mask;
}

void paramSyncGatewayPlatformPoll(uint32_t nowMs)
{
    core1ParamObserverBridgeStruct bridge;
    uint8_t i;
    for (i = 0u; i < 2u; i++)
    {
        core1ParamSyncObserverBridgeCache *cache =
            &runtimeContext.observerParamBridge[i];
        uint8_t source = (uint8_t) (i + 3u);
        uint8_t bridgeRead = 0u;
        bridgeRead = coreDataTryReadParamObserverBridge(source, &bridge);
        core1ParamSyncObserverBridgePoll(cache,
            bridgeRead != 0u ? &bridge : 0, nowMs);
    }
}
