#include "core0Loop.h"

#include <stdint.h>
#include <string.h>

#include "zf_driver_pit.h"
#include "zf_device_mt9v03x.h"

#include "motor.h"
#include "IMU.h"
#include "pidFlightController.h"
#include "altitudeHold.h"
#include "flightSequenceCoordinator.h"
#include "modeFlight.h"
#include "opticalFlow.h"
#include "velocityEstimator.h"
#include "configFlightControlDefaults.h"
#include "configAltitudeTof.h"
#include "configVelocityEstimator.h"
#include "commonDef.h"
#include "factFreshness.h"
#include "coreDataTransfer.h"
#include "flightParams.h"
#include "crossCoreLink.h"
#include "uartLinkProto.h" /* UART_LINK_C0_FLAG_* 状态位 + UART_LINK_SYS_MODE_* 空地模式线值 */

/*
 * core0 cm_7_0 飞控主循环（定高飞控）
 *   PIT_CH0 1ms   : IMU + 安全状态机（消费发车指令）
 *   PIT_CH1 1ms   : PID 级联控制 + 混控 + 电机输出
 *   主循环        : VL53L8CX 定高 + 读视觉误差 + 参数热重载 + 共享内存收发
 *
 * 取消急停：cm_7_0 不再读物理按键。发车/恢复/清空/调参全部由 cm_7_1 菜单经
 *   共享内存第三区 paramToFlight 下发：
 *     - cmdLaunchSeq/cmdStandbySeq 边沿 → Coordinator解释后向modeFlight发布轻量请求
 *     - paramSeq 变化       → 非 CLOSED_LOOP 态热重载 flightParams + applyParams
 *     - cmdClearSeq 边沿    → 同 paramSeq（参数已在 params 内回默认）
 *
 * 跨核初始化时序：cm_7_0 从 ESC arming 阶段开始发布 startupStateValid 启动快照，
 *   最终初始化完成后才置 cm70Ready 并发布健康汇总；必须等到 cm_7_1 视觉 cm71Ready 后才允许
 *   安全状态机运行（controlAllowed=1），确保两核就绪。
 */

#define VISION_STALE_TIMEOUT_MS (3000u) /* 视觉误差陈旧阈值：超过则弃用旧误差（相机/视觉核卡死降级） */
#define CHEVRON_FACT_STALE_TIMEOUT_MS (200u)
typedef struct
{
    volatile uint8_t initReady;
    volatile uint8_t controlAllowed;
    volatile uint16_t visionStaleMs;
    volatile uint16_t targetLostMs;
    volatile uint32_t startupInitMs;
    volatile uint32_t loopMs;
    uint32_t lastParamSeq;
    uint32_t lastCmdLaunchSeq;
    uint32_t lastCmdStandbySeq;
    uint32_t lastCmdClearSeq;
    uint32_t lastBootEpoch;
    uint8_t paramHandshakeDone;
    uint8_t paramApplyPending;
    uint32_t pendingParamSeq;
    uint32_t pendingBootEpoch;
    uint32_t lastVisionSeq;
    uint8_t systemPhase;
    uint8_t standalone;
    uint8_t motionFenceWaiting;
    uint8_t latchedFaultReason;
    uint8_t lastSafetyStateForFault;
    uint8_t faultAckSuppressActive;
    uint8_t previousSystemPhase;
    uint32_t lastChevronSeq;
    uint32_t lastChevronAgeTickMs;
    uint16_t chevronAgeMs;
    uint8_t chevronSeqPrimed;
    uint32_t readyStableStartMs;
    uint32_t motionFenceSeq;
    uint32_t readyBeepUntilMs;
    uint8_t imuReady;
    uint8_t initFailedMask;
    visionToFlightStruct visionRx;
    flightToVisionStruct flightTx;
    paramToFlightStruct paramRx;
    visionDebugToFlightStruct chevronFacts;
    flightParamsStruct params;
} core0RuntimeContextStruct;

static core0RuntimeContextStruct runtimeContext;

#define CORE0_INITIAL_LINK_WAIT_MS    (2000u)
#define CORE0_REJOIN_STABLE_MS         (2000u)

#define initReadyFlag          runtimeContext.initReady
#define controlAllowed         runtimeContext.controlAllowed
#define visionStaleMs          runtimeContext.visionStaleMs
#define targetLostMs           runtimeContext.targetLostMs
#define startupInitMs          runtimeContext.startupInitMs
#define loopMs                 runtimeContext.loopMs
#define lastParamSeq           runtimeContext.lastParamSeq
#define lastCmdLaunchSeq       runtimeContext.lastCmdLaunchSeq
#define lastCmdStandbySeq      runtimeContext.lastCmdStandbySeq
#define lastCmdClearSeq        runtimeContext.lastCmdClearSeq
#define lastBootEpoch          runtimeContext.lastBootEpoch
#define paramHandshakeDone     runtimeContext.paramHandshakeDone
#define paramApplyPending      runtimeContext.paramApplyPending
#define pendingParamSeq        runtimeContext.pendingParamSeq
#define pendingBootEpoch       runtimeContext.pendingBootEpoch
#define lastVisionSeq          runtimeContext.lastVisionSeq
#define visionRx               runtimeContext.visionRx
#define flightTx               runtimeContext.flightTx
#define paramRx                runtimeContext.paramRx
#define runtimeParams          runtimeContext.params
#define imuReady               runtimeContext.imuReady
#define faultReasonLatch       runtimeContext.latchedFaultReason
#define lastSafetyStateForFault runtimeContext.lastSafetyStateForFault
#define faultAckSuppressActive runtimeContext.faultAckSuppressActive

/* C1/C3/C4均为必需视觉；Core1自身断链由既有主链路保护独立覆盖，
 * 这里把远端通用source/class事实并入发车门和运行中缓降。 */
static uint8_t requiredVisionFault(uint8_t *source, uint8_t *faultClass)
{
    if (!crossCoreLinkIsCore1Alive())
    {
        if (source != NULL) *source = 2u;
        if (faultClass != NULL) *faultClass = 2u;
        return 1u;
    }
    return crossCoreLinkGetRequiredVisionFault(source, faultClass);
}

static uint8_t anyRequiredLinkLost(void)
{
    return (uint8_t) (!crossCoreLinkIsCore1Alive() ||
        crossCoreLinkGetCore2LinkLost() || requiredVisionFault(NULL, NULL));
}

static void core0FaultLatch(uint8_t reason)
{
    if ((reason != CORE0_FAULT_REASON_NONE) &&
        (faultAckSuppressActive == 0u) &&
        (faultReasonLatch == CORE0_FAULT_REASON_NONE))
    {
        if (reason == CORE0_FAULT_REASON_REQUIRED_VISION)
        {
            uint8_t source = 0u;
            uint8_t faultClass = 0u;
            (void) crossCoreLinkGetRequiredVisionFault(&source, &faultClass);
            faultReasonLatch = CORE0_FAULT_REASON_VISION(source, faultClass);
        }
        else faultReasonLatch = reason;
    }
}

static uint8_t sequenceNewer(uint32_t value, uint32_t baseline)
{
    return (uint8_t) ((value != baseline) && ((int32_t) (value - baseline) > 0));
}

/* LoRa组合键是电平传输、事件消费。只有连续新鲜的真实低电平才能重新武装；
 * 链路陈旧、Core2失联合成低值和模式切换均不得把同一次物理按压拆成两次事件。 */
static void core0RuntimeUpdateSystemPhase(void)
{
    uint8_t ready = (uint8_t) ((controlAllowed != 0u) &&
        (anyRequiredLinkLost() == 0u));
    if ((runtimeContext.systemPhase == CORE_UX_PHASE_REJOIN) &&
        (runtimeContext.standalone == 0u))
    {
        if (pidFlightControllerMotionBarrierPending() == 0u)
        {
            runtimeContext.systemPhase = CORE_UX_PHASE_HOME;
            runtimeContext.readyBeepUntilMs = loopMs + 700u;
        }
        return;
    }
    if (runtimeContext.systemPhase == CORE_UX_PHASE_LINK_WAIT)
    {
        if (ready != 0u)
        {
            runtimeContext.systemPhase = CORE_UX_PHASE_HOME;
            runtimeContext.standalone = 0u;
            runtimeContext.readyBeepUntilMs = loopMs + 700u;
        }
        else if (loopMs >= CORE0_INITIAL_LINK_WAIT_MS)
        {
            runtimeContext.systemPhase = CORE_UX_PHASE_STANDALONE;
            runtimeContext.standalone = 1u;
        }
        return;
    }
    if (runtimeContext.standalone == 0u)
    {
        if (ready == 0u)
        {
            runtimeContext.systemPhase = CORE_UX_PHASE_STANDALONE;
            runtimeContext.standalone = 1u;
            runtimeContext.readyStableStartMs = 0u;
            runtimeContext.motionFenceSeq = crossCoreLinkFenceMotion();
            runtimeContext.motionFenceWaiting = 1u;
        }
        return;
    }
    if (ready == 0u)
    {
        runtimeContext.systemPhase = CORE_UX_PHASE_STANDALONE;
        runtimeContext.readyStableStartMs = 0u;
        return;
    }
    if (runtimeContext.readyStableStartMs == 0u)
        runtimeContext.readyStableStartMs = loopMs;
    runtimeContext.systemPhase = CORE_UX_PHASE_REJOIN;
    if ((uint32_t) (loopMs - runtimeContext.readyStableStartMs) >= CORE0_REJOIN_STABLE_MS)
    {
        runtimeContext.motionFenceSeq = crossCoreLinkFenceMotion();
        runtimeContext.motionFenceWaiting = 1u;
        pidFlightControllerRequestMotionBarrier(1u);
        runtimeContext.standalone = 0u;
        runtimeContext.readyStableStartMs = 0u;
        runtimeContext.systemPhase = CORE_UX_PHASE_REJOIN;
    }
}

/* 相机模式是独立安全控制量：参数整包在 CLOSED_LOOP 延后时，它仍在合法 seq/epoch 边沿即时生效。 */
static uint8_t applyFlightParamsSnapshot(const paramToFlightStruct* src)
{
    if (!modeFlightTryBeginConfigUpdate()) return 0u;
    (void) flightParamsCommit(&src->params);
    flightParamsGetActive(&runtimeParams);
    pidFlightControllerApplyParams();
    altitudeHoldApplyParams();
    IMUApplyParams();
    modeFlightApplyParams();
    flightSequenceApplyParams();
    paramApplyPending = 0u;
    pendingParamSeq = src->paramSeq;
    pendingBootEpoch = src->cm71BootEpoch;
    modeFlightEndConfigUpdate();
    return 1u;
}

static void markFlightParamsPending(const paramToFlightStruct* src)
{
    paramApplyPending = 1u;
    pendingParamSeq = src->paramSeq;
    pendingBootEpoch = src->cm71BootEpoch;
}

/* ESC arming 进度回调：arming 阻塞期间持续把进度写共享内存，cm_7_1 据此画进度条。
 * 启动阶段 safetyState 约定值的单一真相源在 coreDataTransfer.h。 */
static void armProgressPublish(uint8_t progress)
{
    flightTx.safetyState = FLIGHT_SAFETY_ARMING;
    flightTx.armProgress = progress;
    flightTx.tofHealthy = 0u;
    flightTx.startupStateValid = 1u;
    coreDataWriteFlightToVision(&flightTx);
}

/* ESC arming完成后才进入ToF循环初始化。每轮完整初始化前发布启动阶段。 */
static void tofInitPublish(void)
{
    flightTx.safetyState = FLIGHT_SAFETY_TOF_INIT;
    flightTx.armProgress = 0u;
    flightTx.tofHealthy = 0u;
    flightTx.startupStateValid = 1u;
    coreDataWriteFlightToVision(&flightTx);
}

/* ============================================================
 * processInit
 * ============================================================ */
void processInit(void)
{
    runtimeContext.systemPhase = CORE_UX_PHASE_LINK_WAIT;
    runtimeContext.standalone = 0u;
    runtimeContext.readyStableStartMs = 0u;
    runtimeContext.motionFenceWaiting = 0u;
    faultAckSuppressActive = 0u;
    runtimeContext.previousSystemPhase = CORE_UX_PHASE_LINK_WAIT;
    runtimeContext.lastChevronSeq = 0u;
    runtimeContext.lastChevronAgeTickMs = loopMs;
    runtimeContext.chevronAgeMs = 0xFFFFu;
    runtimeContext.chevronSeqPrimed = 0u;
    memset(&runtimeContext.chevronFacts, 0, sizeof(runtimeContext.chevronFacts));
    runtimeContext.initFailedMask = 0u;
    startupInitMs = 0u;
    imuReady = 0u;
    /* 飞控参数 RAM 镜像必须最先加载：IMUInit(gyroLpf)/pidFlightControllerInit/
     * altitudeHoldInit 均依赖 flightParams 默认值。Phase 5 后由 cm_7_1 经共享
     * 内存覆盖，但上电首帧先用 configFlightControlDefaults.h 默认值兜底。 */
    flightParamsLoadDefaults(&runtimeParams);
    flightParamsSetInitial(&runtimeParams);
    flightParamsGetActive(&runtimeParams);
    modeFlightApplyParams();

    memset(&flightTx, 0, sizeof(flightTx));

    /* PIT_CH0 在 initReady 前只提供启动毫秒计数，不运行飞控或外设周期逻辑。 */
    pit_ms_init(PIT_CH0, 1u);

    /* 电调优先：motorInit先把四路PWM驱动到950us确定停机态，
     * 再阻塞完成arming。ToF重试不得占用PWM引脚未初始化的上电窗口。 */
    motorInit(&armProgressPublish); /* 阻塞 ~5s arming，回调持续把进度写共享内存供 cm_7_1 画进度条 */

    {
        uint32_t tofInitStartMs = startupInitMs;
        uint8_t tofReady = 0u;

        do
        {
            /* altitudeHoldInit 每轮都会进入 tofL8cxInit，并通过LPN（代码沿用XSHUT宏名）完整复位。 */
            tofInitPublish();
            tofReady = altitudeHoldInit();
            if (tofReady != 0u) break;
        }
        while ((uint32_t) (startupInitMs - tofInitStartMs) < ALT_TOF_INIT_TIMEOUT_MS);

        if (tofReady == 0u) runtimeContext.initFailedMask |= CORE0_INIT_FAIL_TOF;
    }

    {
        uint8_t imuResult = IMUInit();
        if (imuResult)
        {
            /* IMU 失败：电机保持停机，但不中断前台链路/共享状态服务。 */
            motorStopAll();
            runtimeContext.initFailedMask |= CORE0_INIT_FAIL_IMU;
        }
        else imuReady = 1u;
    }

    pidFlightControllerApplyParams();
    pidFlightControllerInit();
    flightSequenceInit(0u);
    if (opticalFlowInit() == 0u) runtimeContext.initFailedMask |= CORE0_INIT_FAIL_OPTICAL_FLOW;
    velocityEstimatorInit();  /* IMU+光流双轴速度估计器（KF 反馈已接水平速度内环） */

    /* 核间链路(UART_2/P10 ↔ core1 P04): 发按键事件透传 core1 + 双向心跳。
     * 收发在前台 whileProcess, 心跳分频/存活计数在 pitProcess0(轻量), 不扰 400Hz 飞控。 */
    crossCoreLinkInit();

    /* 初始化共享内存发送区并标记 cm_7_0 就绪（握手） */
    memset(&flightTx, 0, sizeof(flightTx));
    flightTx.cm70Ready = CORE_DATA_READY_MAGIC;
    flightTx.initFailedMask = runtimeContext.initFailedMask;
    coreDataWriteFlightToVision(&flightTx);

    pit_us_init(PIT_CH1, 1000u);

    initReadyFlag = 1u;
}

/* ============================================================
 * pitProcess0 — 1ms：IMU + 安全状态机
 * ============================================================ */
void pitProcess0(void)
{
    if (!initReadyFlag)
    {
        startupInitMs++;
        return;
    }

    if (imuReady != 0u)
    {
        IMUUpdate();
        velocityEstimatorPredictTick(); /* IMU 去重力+水平投影+双轴速度预测（1ms） */
    }
    altitudeHoldTickMs(); /* ToF 失活看门狗（运行期拔线降级） */
    loopMs++; /* 自由ms计时：Coordinator按无符号差值计算wrap-safe dt。 */

    /* 视觉新鲜度看门狗：1ms 累加，whileProcess 收到新 visionSeq 时清零 */
    if (visionStaleMs < 0xFFFFu) visionStaleMs++;

    /* 目标丢失保持窗口：1ms 累加，whileProcess 收到有效目标时清零 */
    if (targetLostMs < 0xFFFFu) targetLostMs++;

    /* 仅在跨核握手通过后运行硬安全状态机；前台Coordinator只发布轻量请求标志。 */
    if ((controlAllowed != 0u) && (imuReady != 0u))
    {
        modeFlightSafetyTick();
    }

    /* 核间链路心跳分频 + core1 存活超时计数(仅计数+置标志, 轻量, 不发送/不阻塞)。 */
    crossCoreLinkPit1ms();
}

/* ============================================================
 * pitProcess1 — 1ms：控制环
 * ============================================================ */
void pitProcess1(void)
{
    if (!initReadyFlag) return;

    if (imuReady != 0u) pidFlightControllerTick();
}

/* ============================================================
 * whileProcess — 主循环：定高 + 跨核握手 + 共享内存收发
 * ============================================================ */
void whileProcess(void)
{
    flightSequenceFactsStruct sequenceFacts;
    flightSequenceOutputStruct sequenceOutput;
    crossCoreFlightFactsSnapshotStruct linkFacts;
    visionDebugToFlightStruct chevronFacts;
    velocityEstimatorSnapshotStruct velocitySnapshot;
    pidFlightGuidanceCommandStruct guidance;
    uint8_t launchCommandEdge = 0u;
    uint8_t standbyCommandEdge = 0u;
    float motionVx = 0.0f;
    float motionVy = 0.0f;
    float motionWz = 0.0f;
    uint32_t motionSeq = 0u;
    uint32_t chevronElapsedMs;
    uint8_t motionFresh = 0u;
    flightSafetySnapshotStruct safety;
    pidFlightSnapshotStruct pidSnapshot;
    altitudeHoldSnapshotStruct altitudeSnapshot;
    if (!initReadyFlag) return;
    /* 先排空UART并更新存活事实，再解释任何远端请求或运动量。 */
    crossCoreLinkPoll();
    modeFlightGetSnapshot(&safety);
    pidFlightControllerGetSnapshot(&pidSnapshot);
    altitudeHoldGetSnapshot(&altitudeSnapshot);

    /* 跨核握手：等待 cm_7_1 视觉就绪后放行控制 */
    if (!controlAllowed)
    {
        coreDataReadVisionToFlight(&visionRx);
        if ((visionRx.cm71Ready == CORE_DATA_READY_MAGIC) && (imuReady != 0u))
        {
            controlAllowed = 1u;
        }
    }

    /* 参数区轮询：热重载 + 发车/清空指令（cm_7_1 菜单下发） */
    if (coreDataReadParamToFlight(&paramRx) != 0u)
    {
        if (!paramHandshakeDone)
        {
            /* 首次握手：以 cm_7_1 持久化参数为准；闭环态只挂起参数 apply。 */
            paramHandshakeDone = 1u;
            lastParamSeq = paramRx.paramSeq;
            lastCmdClearSeq = paramRx.cmdClearSeq;
            lastCmdLaunchSeq = paramRx.cmdLaunchSeq; /* 忽略上电前的陈旧发车计数 */
            lastCmdStandbySeq = paramRx.cmdStandbySeq; /* 忽略上电前的陈旧回待机计数 */
            lastBootEpoch = paramRx.cm71BootEpoch;
            if (!applyFlightParamsSnapshot(&paramRx))
            {
                markFlightParamsPending(&paramRx);
            }
        }
        else if (paramRx.cm71BootEpoch != lastBootEpoch ||
                 paramRx.paramSeq < lastParamSeq ||
                 paramRx.cmdLaunchSeq < lastCmdLaunchSeq ||
                 paramRx.cmdStandbySeq < lastCmdStandbySeq ||
                 paramRx.cmdClearSeq < lastCmdClearSeq)
        {
            /* 对端(cm_7_1)复位检测——双判据，任一成立即视为复位：
             *   (1) cm71BootEpoch 变化（cm_7_1 由共享区上一帧 epoch+1 派生，单调递增）；
             *   (2) 任一 seq 相对 last 回退（确定性兜底：cm_7_1 复位后 seq 从 N 跌回 0，
             *       单调计数器永不正常回退，故 seq<last 必为复位）。
             * 复位时只重同步基线并挂起参数apply，绝不合成发车/回待机边沿，
             * 杜绝把计数器回退误判成"未操作的发车/回待机"。等真实 K5/菜单操作再增量。 */
            lastBootEpoch = paramRx.cm71BootEpoch;
            lastParamSeq = paramRx.paramSeq;
            lastCmdClearSeq = paramRx.cmdClearSeq;
            lastCmdLaunchSeq = paramRx.cmdLaunchSeq;
            lastCmdStandbySeq = paramRx.cmdStandbySeq;
            runtimeContext.chevronSeqPrimed = 0u;
            runtimeContext.chevronAgeMs = 0xFFFFu;
            markFlightParamsPending(&paramRx);
        }
        else
        {
            /* 参数热重载：闭环态只记录待应用，退出闭环后再套用最新快照。 */
            if (paramRx.paramSeq != lastParamSeq || paramRx.cmdClearSeq != lastCmdClearSeq)
            {
                lastParamSeq = paramRx.paramSeq;
                lastCmdClearSeq = paramRx.cmdClearSeq;
                if (!applyFlightParamsSnapshot(&paramRx))
                {
                    markFlightParamsPending(&paramRx);
                }
            }

            /* 发车指令边沿：置 pending，ISR 安全状态机消费 */
            if (paramRx.cmdLaunchSeq != lastCmdLaunchSeq)
            {
                lastCmdLaunchSeq = paramRx.cmdLaunchSeq;
                launchCommandEdge = 1u;
            }

            /* 回待机指令边沿：飞行中 K5 长按下发，置 disarm pending 让 ISR 安全状态机停机 */
            if (paramRx.cmdStandbySeq != lastCmdStandbySeq)
            {
                lastCmdStandbySeq = paramRx.cmdStandbySeq;
                standbyCommandEdge = 1u;
            }
        }

        if (paramApplyPending &&
            paramRx.paramSeq == pendingParamSeq &&
            paramRx.cm71BootEpoch == pendingBootEpoch)
        {
            (void) applyFlightParamsSnapshot(&paramRx);
        }

        /* KVM 路由与事件仅在前台快照给链路 owner；UART 重试/ACK 不进入 ISR。 */
        crossCoreLinkSetKvmRoute(paramRx.cm71BootEpoch,
            paramRx.kvmRouteEpoch,
            paramRx.kvmTarget,
            paramRx.kvmEventSeq,
            paramRx.kvmKeyId,
            paramRx.kvmKeyState,
            (uint8_t) (paramRx.kvmFlags & 1u));
    }

    /* 参数/命令处理可能跨过 PIT_CH0 状态转换；控制源与缓降决策使用就近安全快照。 */
    modeFlightGetSnapshot(&safety);
    if ((lastSafetyStateForFault == (uint8_t) SAFETY_STATE_CLOSED_LOOP) &&
        (safety.state == SAFETY_STATE_PROTECTED))
    {
        core0FaultLatch(CORE0_FAULT_REASON_PROTECT_ATTITUDE);
    }
    if ((faultAckSuppressActive != 0u) &&
        (lastSafetyStateForFault != (uint8_t) SAFETY_STATE_CLOSED_LOOP) &&
        (safety.state == SAFETY_STATE_CLOSED_LOOP))
    {
        /* 新的闭环飞行episode重新武装故障页；只抑制已ACK的上一事件。 */
        faultAckSuppressActive = 0u;
    }
    lastSafetyStateForFault = (uint8_t) safety.state;
    core0RuntimeUpdateSystemPhase();

    /* 先刷新视觉/MOTION/链路事实，再由唯一Coordinator解释触发、推进阶段并执行最终仲裁。 */
    coreDataReadVisionToFlight(&visionRx);
    if (visionRx.visionSeq != lastVisionSeq)
    {
        lastVisionSeq = visionRx.visionSeq;
        visionStaleMs = 0u;
    }
    if (visionRx.visionTargetValid != 0u) targetLostMs = 0u;
    chevronElapsedMs = loopMs - runtimeContext.lastChevronAgeTickMs;
    runtimeContext.lastChevronAgeTickMs = loopMs;
    runtimeContext.chevronAgeMs = factFreshnessAdvanceAgeU16(
        runtimeContext.chevronAgeMs, chevronElapsedMs);
    (void) coreDataTryReadVisionDebugToFlight(&runtimeContext.chevronFacts);
    chevronFacts = runtimeContext.chevronFacts;
    if ((chevronFacts.magic == CORE_DATA_READY_MAGIC) &&
        (factFreshnessAcceptSeq(&runtimeContext.chevronSeqPrimed,
            &runtimeContext.lastChevronSeq, chevronFacts.seq) != 0u))
    {
        runtimeContext.chevronAgeMs = 0u;
    }
    crossCoreLinkGetFlightFactsSnapshot(&linkFacts);
    motionFresh = crossCoreLinkGetMotionSnapshot(&motionVx, &motionVy, &motionWz, &motionSeq);
    if ((motionFresh != 0u) && (runtimeContext.motionFenceWaiting != 0u))
    {
        if (sequenceNewer(motionSeq, runtimeContext.motionFenceSeq) != 0u)
            runtimeContext.motionFenceWaiting = 0u;
        else motionFresh = 0u;
    }
    velocityEstimatorGetSnapshot(&velocitySnapshot);

    memset(&sequenceFacts, 0, sizeof(sequenceFacts));
    sequenceFacts.nowMs = loopMs;
    sequenceFacts.callerCycleSeq = loopMs;
    sequenceFacts.safety = safety;
    sequenceFacts.initialized = initReadyFlag;
    sequenceFacts.controlReady = (uint8_t) (controlAllowed && imuReady);
    sequenceFacts.systemMode = runtimeParams.systemMode;
    sequenceFacts.systemPhase = runtimeContext.systemPhase;
    sequenceFacts.standalone = runtimeContext.standalone;
    sequenceFacts.paramsValid = 1u;
    sequenceFacts.readyBeepActive = ((int32_t) (runtimeContext.readyBeepUntilMs - loopMs) > 0) ? 1u : 0u;
    sequenceFacts.k5LaunchEdge = launchCommandEdge;
    sequenceFacts.k5StandbyEdge = standbyCommandEdge;
    sequenceFacts.faultLatched = (faultReasonLatch != CORE0_FAULT_REASON_NONE) ? 1u : 0u;
    sequenceFacts.rejoinEdge = (uint8_t) ((runtimeContext.previousSystemPhase != CORE_UX_PHASE_REJOIN) &&
        (runtimeContext.systemPhase == CORE_UX_PHASE_REJOIN));
    runtimeContext.previousSystemPhase = runtimeContext.systemPhase;
    sequenceFacts.mode3RequestValid = linkFacts.mode3RequestValid;
    sequenceFacts.mode3RequestLevel = linkFacts.mode3RequestLevel;
    sequenceFacts.mode3RequestAgeMs = linkFacts.motionAgeMs;
    sequenceFacts.mode3RequestSeq = linkFacts.motionSeq;
    sequenceFacts.mode2RequestValid = linkFacts.mode2RequestValid;
    sequenceFacts.mode2RequestLevel = linkFacts.mode2RequestLevel;
    sequenceFacts.mode2RequestAgeMs = linkFacts.statusAgeMs;
    sequenceFacts.mode2RequestSeq = linkFacts.statusSeq;
    sequenceFacts.core1Online = crossCoreLinkIsCore1Alive();
    sequenceFacts.core1FactValid = initReadyFlag;
    sequenceFacts.core2FactValid = linkFacts.statusValid;
    sequenceFacts.requiredVisionFactValid = linkFacts.statusValid;
    sequenceFacts.core2LinkLost = crossCoreLinkGetCore2LinkLost();
    sequenceFacts.core2AttitudeFault = linkFacts.core2AttitudeFault;
    sequenceFacts.requiredVisionFault = crossCoreLinkGetRequiredVisionFault(
        &sequenceFacts.visionFaultSource, &sequenceFacts.visionFaultClass);
    sequenceFacts.core1AgeMs = linkFacts.core1AgeMs;
    sequenceFacts.core2AgeMs = linkFacts.statusAgeMs;
    sequenceFacts.requiredVisionAgeMs = linkFacts.statusAgeMs;
    sequenceFacts.linkSeq = linkFacts.statusSeq;
    sequenceFacts.core1Seq = linkFacts.core1Seq;
    sequenceFacts.core2Seq = linkFacts.statusSeq;
    sequenceFacts.requiredVisionSeq = linkFacts.statusSeq;
    sequenceFacts.altitude = altitudeSnapshot;
    sequenceFacts.visionErrX = visionRx.visionErrX;
    sequenceFacts.visionErrY = visionRx.visionErrY;
    sequenceFacts.visionYawErr = visionRx.visionYawErr;
    sequenceFacts.visionTargetValid = visionRx.visionTargetValid;
    sequenceFacts.visionFrameValid = (visionStaleMs < VISION_STALE_TIMEOUT_MS) ? 1u : 0u;
    sequenceFacts.visionAgeMs = visionStaleMs;
    sequenceFacts.targetLostAgeMs = targetLostMs;
    sequenceFacts.visionSeq = visionRx.visionSeq;
    sequenceFacts.chevronX = chevronFacts.filteredCenterX;
    sequenceFacts.chevronY = chevronFacts.filteredCenterY;
    sequenceFacts.chevronOrientationRad = chevronFacts.orientation;
    sequenceFacts.chevronOrientationConfidence = chevronFacts.orientationConfidence;
    sequenceFacts.chevronPositionValid = (uint8_t) (chevronFacts.magic == CORE_DATA_READY_MAGIC &&
        runtimeContext.chevronAgeMs < CHEVRON_FACT_STALE_TIMEOUT_MS &&
        chevronFacts.trackingState == 2u && chevronFacts.targetLost == 0u &&
        chevronFacts.filteredCenterX >= 0.0f &&
        chevronFacts.filteredCenterX <= (float) (MT9V03X_W - 1u) &&
        chevronFacts.filteredCenterY >= 0.0f &&
        chevronFacts.filteredCenterY <= (float) (MT9V03X_H - 1u));
    sequenceFacts.chevronOrientationValid = (uint8_t) (sequenceFacts.chevronPositionValid &&
        chevronFacts.orientProtectState == 0u &&
        chevronFacts.orientation >= -3.1415927f && chevronFacts.orientation <= 3.1415927f &&
        chevronFacts.orientationConfidence >= 0.0f && chevronFacts.orientationConfidence <= 1.0f);
    sequenceFacts.chevronAgeMs = runtimeContext.chevronAgeMs;
    sequenceFacts.chevronSeq = chevronFacts.seq;
    sequenceFacts.beaconCount = linkFacts.beaconCount;
    sequenceFacts.beaconAny = (linkFacts.beaconCount != 0u) ? 1u : 0u;
    sequenceFacts.beaconSearching = linkFacts.beaconSearching;
    sequenceFacts.beaconSearchTimedOut = linkFacts.beaconSearchTimedOut;
    sequenceFacts.beaconStateValid = linkFacts.beaconStateValid;
    sequenceFacts.beaconStateAgeMs = linkFacts.statusAgeMs;
    sequenceFacts.beaconStateSeq = linkFacts.beaconStateSeq;
    sequenceFacts.motionVx = motionVx;
    sequenceFacts.motionVy = motionVy;
    sequenceFacts.motionWz = motionWz;
    sequenceFacts.motionValid = motionFresh;
    sequenceFacts.motionFenceOpen = runtimeContext.motionFenceWaiting ? 0u : 1u;
    sequenceFacts.motionAgeMs = linkFacts.motionAgeMs;
    sequenceFacts.motionSeq = motionSeq;
    sequenceFacts.kfVelocityFwdMps = velocitySnapshot.velocityFwd;
    sequenceFacts.kfVelocityRightMps = velocitySnapshot.velocityRight;
    sequenceFacts.kfVelocityValid = velocitySnapshot.valid;

    flightSequenceStep(&sequenceFacts, &sequenceOutput);
    altitudeSnapshot = sequenceOutput.altitude;
    if (sequenceOutput.acknowledgeFault != 0u)
    {
        faultReasonLatch = CORE0_FAULT_REASON_NONE;
        faultAckSuppressActive = 1u;
    }
    if (sequenceOutput.primaryReason != CORE0_FAULT_REASON_NONE)
        core0FaultLatch(sequenceOutput.primaryReason);
    if (sequenceOutput.requestLaunch != 0u) modeFlightRequestLaunch();
    if (sequenceOutput.requestDisarm != 0u) modeFlightRequestDisarm();
    if ((faultAckSuppressActive != 0u) &&
        (safety.state == SAFETY_STATE_DISARMED) &&
        (sequenceOutput.landingActive == 0u) &&
        (altitudeSnapshot.failsafeStage == ALTITUDE_FAILSAFE_NORMAL))
        faultAckSuppressActive = 0u;

    velocityEstimatorUpdate((uint8_t) (
        altitudeSnapshot.failsafeStage == ALTITUDE_FAILSAFE_HOLD &&
        sequenceOutput.altReached != 0u && sequenceOutput.landingActive == 0u &&
        safety.state == SAFETY_STATE_CLOSED_LOOP));
    velocityEstimatorGetSnapshot(&velocitySnapshot);
    memset(&guidance, 0, sizeof(guidance));
    guidance.visionErrX = sequenceOutput.visionErrX;
    guidance.visionErrY = sequenceOutput.visionErrY;
    guidance.visionYawErr = sequenceOutput.visionYawErr;
    guidance.visionValid = sequenceOutput.visionValid;
    guidance.visionHeld = sequenceOutput.visionHeld;
    guidance.kfVelFwd = velocitySnapshot.velocityFwd;
    guidance.kfVelRight = velocitySnapshot.velocityRight;
    guidance.kfVelValid = velocitySnapshot.valid;
    guidance.ffVelFwd = sequenceOutput.bodyVelocityFwdMps;
    guidance.ffVelRight = sequenceOutput.bodyVelocityRightMps;
    guidance.ffPitch = sequenceOutput.pitchFeedforwardRad;
    guidance.ffRoll = sequenceOutput.rollFeedforwardRad;
    guidance.ffYawRate = sequenceOutput.yawRateRadS;
    pidFlightControllerSetGuidanceCommand(&guidance);
    flightTx.velX = velocitySnapshot.velocityFwd;
    flightTx.velY = velocitySnapshot.velocityRight;
    flightTx.velValid = velocitySnapshot.valid;

    /* 写飞控调试数据供 cm_7_1 显示 */
    pidFlightControllerGetSnapshot(&pidSnapshot);
    modeFlightGetSnapshot(&safety);
    altitudeHoldGetSnapshot(&altitudeSnapshot);
    {
        imuSnapshotStruct imu;
        IMUGetSnapshot(&imu);
        flightTx.pitch = imu.physicalPitch;
        flightTx.roll = imu.physicalRoll;
        flightTx.yaw = imu.yaw;
    }
    flightTx.altMm = (float) altitudeSnapshot.distanceMm;
    flightTx.baseThr = pidSnapshot.baseThrottlePct;
    flightTx.motorPct[0] = pidSnapshot.motorPct[0];
    flightTx.motorPct[1] = pidSnapshot.motorPct[1];
    flightTx.motorPct[2] = pidSnapshot.motorPct[2];
    flightTx.motorPct[3] = pidSnapshot.motorPct[3];
    flightTx.safetyState = (imuReady != 0u) ? (uint8_t) safety.state : FLIGHT_SAFETY_IMUFAIL;
    flightTx.armProgress = motorArmProgress;
    flightTx.tofHealthy = altitudeHoldIsHealthy();
    flightTx.cm70Ready = CORE_DATA_READY_MAGIC;
    {
        uint8_t core1Alive = crossCoreLinkIsCore1Alive();
        flightTx.core1LinkUp = core1Alive; /* 远程菜单: core1 链路存活回报 cm_7_1(断联保护/禁发车) */
        flightTx.core2LinkLost = core1Alive ? crossCoreLinkGetCore2LinkLost() : 1u;
        flightTx.requiredVisionFault = requiredVisionFault(NULL, NULL);
        flightTx.systemPhase = runtimeContext.systemPhase;
        flightTx.primaryReason = !core1Alive ? 1u :
            (flightTx.core2LinkLost ? 2u :
             (linkFacts.core2AttitudeFault ? 4u :
              (flightTx.requiredVisionFault ? 3u : 0u)));
        flightTx.initFailedMask = runtimeContext.initFailedMask;
        flightTx.latchedFaultReason = faultReasonLatch;
    }
    coreDataWriteFlightToVision(&flightTx);

    /* RGB 状态灯: 打包 core0 飞控状态经 CORE0_STATUS 帧发 core1(crossCoreLinkPoll 前台发送)。
     * safetyState/armProgress 直接用上面已填的 flightTx; statusFlags 按位汇总 4 个健康维度。
     * cm70Ready 恒置位(cm_7_0 运行到此即已就绪)。 */
    {
        uint8_t c0Flags = UART_LINK_C0_FLAG_CM70_READY;
        if (flightTx.velValid) c0Flags |= UART_LINK_C0_FLAG_VEL_VALID;
        if (visionRx.visionTargetValid) c0Flags |= UART_LINK_C0_FLAG_TARGET_VALID;
        if (flightTx.tofHealthy) c0Flags |= UART_LINK_C0_FLAG_TOF_HEALTHY;
        /* 飞控进入闭环=已发车：经 CORE0_STATUS 状态位传 core1，由 core1 中转为 RS-485 cmd LAUNCH 给 core2。
         * 电平语义：闭环期间持续置位，解除闭环(落地/急停回 DISARM)即清零，车随之停发车。 */
        if (safety.state == SAFETY_STATE_CLOSED_LOOP) c0Flags |= UART_LINK_C0_FLAG_LAUNCHED;
        crossCoreLinkSetCore0Status(flightTx.safetyState, flightTx.armProgress, c0Flags);

        /* 空地系统下发 core1（CORE0_STATUS sysCtrl + buzzer）：
         *   sysCtrl bit0-1 = systemMode（core1 据此选 core2 控制源 485/LoRa）；
         *   sysCtrl bit2-4 = 起飞时序 rgbIntent（core1 rgbAnimator 自演动画）；
         *   sysCtrl bit5   = altReached（到顶；core1 据此放行车发车 LAUNCH）；
         *   sysCtrl bit6/7 = padding，恒为0；
         *   buzzer 字节    = 起飞时序蜂鸣模式码（core1 中转 core2 buzzer 库 pattern 层播放）。
         * 每拍填真值：core1 据此门控车发车(LAUNCH = launched && altReached)。altReached表示
         * 本架次已获得CRUISE资格且尚未进入RAMP/正式缓降，不等价于每拍ToF健康；WAIT/RAMP为0，
         * CRUISE后的短时ToF HOLD保持1。 */
        {
            uint8_t sysCtrl = (uint8_t) (runtimeParams.systemMode & UART_LINK_SYS_MODE_MASK);
            sysCtrl |= (uint8_t) ((sequenceOutput.rgbIntent & UART_LINK_SYS_RGB_MASK) <<
                UART_LINK_SYS_RGB_SHIFT);
            if (sequenceOutput.altReached) sysCtrl |= UART_LINK_SYS_ALT_REACHED;
            crossCoreLinkSetSysControl(sysCtrl, sequenceOutput.buzzerPattern);
        }
    }

}
