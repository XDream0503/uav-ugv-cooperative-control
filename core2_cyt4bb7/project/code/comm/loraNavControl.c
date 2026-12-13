#include "loraNavControl.h"

#include "buzzer.h"          /* buzzerBeepEvent：事件确认音改经单一所有者蜂鸣器库提交，不再直写 BEEP */
#include "chassisApplication.h"
#include "commonDef.h"
#include "configChassisRemote.h"
#include "configCore2Build.h"
#include "loraRemote.h"
#include "motorControl.h"
#include "pinMap.h"
#include "zf_driver_gpio.h"
#include "zf_common_interrupt.h" /* snapshot 发布代数内存屏障 */

typedef struct
{
    wheelSpeedStruct baseTargetSpeed;
    float wz;
    int32_t flAccum;
    int32_t frAccum;
    int32_t blAccum;
    int32_t brAccum;
} loraNavControlFrameStruct;

typedef struct
{
    loraNavControlFrameStruct frames[LORA_NAV_MAX_FRAMES];
    loraNavControlSnapshotStruct status;
    uint8_t speedLoopDividerCount;
    uint8_t yawRateLoopDividerCount;
    uint8_t loraTickDividerCount;
    uint8_t lockPrevUnlocked;
    uint8_t linkInitReady;
    uint16_t linkAliveTickCount;
    uint16_t linkLostTickCount;
    float correctionKp;
    float correctionLimit;
    float errorLimitPulses;
    float loraVMaxMps;
    float loraWzMaxRadps;
} loraNavControlContextStruct;

static loraNavControlContextStruct loraNavContext = {0};
static volatile loraNavControlSnapshotStruct loraNavPublished = {.state = LORA_NAV_IDLE};
static volatile uint32_t loraNavPublishGeneration = 0u;

static const chassisMotionCommandStruct NAV_ZERO_COMMAND = {0.0f, 0.0f, 0.0f};

static void loraNavControlPublish(void);

/* 对称限幅薄包装：复用 commonDef.h::clampSym（消除重复实现）。
 * 保留为函数而非内联宏，保证调用点只求值一次。 */
static float navClampFloat(float value, float limit)
{
    return clampSym(value, limit);
}

static float navRampScale(uint16_t index, uint16_t count)
{
    uint16_t remaining;
    float startScale = 1.0f;
    float endScale = 1.0f;

    if (NAV_RAMP_FRAMES == 0u)
    {
        return 1.0f;
    }

    if (index < NAV_RAMP_FRAMES)
    {
        startScale = (float) (index + 1u) / (float) NAV_RAMP_FRAMES;
    }

    remaining = count - index;
    if (remaining < NAV_RAMP_FRAMES)
    {
        endScale = (float) remaining / (float) NAV_RAMP_FRAMES;
    }

    return (startScale < endScale) ? startScale : endScale;
}

static void navResetActualAccum(void)
{
    loraNavContext.status.flActualAccum = 0;
    loraNavContext.status.frActualAccum = 0;
    loraNavContext.status.blActualAccum = 0;
    loraNavContext.status.brActualAccum = 0;
    loraNavContext.status.flError = 0.0f;
    loraNavContext.status.frError = 0.0f;
    loraNavContext.status.blError = 0.0f;
    loraNavContext.status.brError = 0.0f;
}

static void navStopMotion(loraNavControlStateEnum nextState)
{
    loraNavContext.speedLoopDividerCount = 0u;
    loraNavContext.yawRateLoopDividerCount = 0u;
    chassisApplicationSetYawRateEnable(0u);
    chassisApplicationStop();
    motorControlStopAll();
    loraNavContext.status.state = nextState;
}

static uint8_t navIsManualDriveState(loraNavControlStateEnum state)
{
    return (state == LORA_NAV_IDLE || state == LORA_NAV_READY || state == LORA_NAV_DONE) ? 1u : 0u;
}

static uint8_t navShouldRunOutput(loraNavControlStateEnum state)
{
    return (navIsManualDriveState(state) || state == LORA_NAV_RECORDING || state == LORA_NAV_REPLAYING) ? 1u : 0u;
}

static void navStartRecording(void)
{
    loraNavContext.status.frameCount = 0u;
    loraNavContext.status.frameIndex = 0u;
    navResetActualAccum();
    motorControlStopAll();
    loraNavContext.yawRateLoopDividerCount = 0u;
    chassisApplicationSetYawRateEnable(1u);
    loraNavContext.status.state = LORA_NAV_RECORDING;
    buzzerBeepEvent(BEEP_TICKS_SHORT);
}

static void navFinishRecording(void)
{
    if (loraNavContext.status.frameCount == 0u)
    {
        navStopMotion(LORA_NAV_IDLE);
    }
    else
    {
        navStopMotion(LORA_NAV_READY);
        buzzerBeepEvent(BEEP_TICKS_LONG);
    }
}

static void navStartReplay(void)
{
    if (loraNavContext.status.frameCount == 0u)
    {
        navStopMotion(LORA_NAV_ERROR);
        buzzerBeepEvent(BEEP_TICKS_LONG);
        return;
    }

    loraNavContext.status.frameIndex = 0u;
    navResetActualAccum();
    motorControlStopAll();
    /* 回放保留录制基准轮速/编码器纠偏，并由当前姿态环独占旋转修正。 */
    chassisApplicationSetYawRateEnable(1u);
    loraNavContext.yawRateLoopDividerCount = 0u;
    loraNavContext.status.state = LORA_NAV_REPLAYING;
    buzzerBeepEvent(BEEP_TICKS_SHORT);
}

static void navAccumulateEncoder(encoderDataStruct encoderData)
{
    loraNavContext.status.flActualAccum += encoderData.flCount;
    loraNavContext.status.frActualAccum += encoderData.frCount;
    loraNavContext.status.blActualAccum += encoderData.blCount;
    loraNavContext.status.brActualAccum += encoderData.brCount;
}

static void navRecordFrame(void)
{
    uint16_t frameIndex = loraNavContext.status.frameCount;
    chassisApplicationSnapshotStruct snapshot;

    if (frameIndex >= LORA_NAV_MAX_FRAMES)
    {
        navFinishRecording();
        return;
    }

    chassisApplicationGetSnapshot(&snapshot);
    loraNavContext.frames[frameIndex].baseTargetSpeed = snapshot.baseWheelSpeed;
    loraNavContext.frames[frameIndex].wz = snapshot.targetCommand.wz;
    loraNavContext.frames[frameIndex].flAccum = loraNavContext.status.flActualAccum;
    loraNavContext.frames[frameIndex].frAccum = loraNavContext.status.frActualAccum;
    loraNavContext.frames[frameIndex].blAccum = loraNavContext.status.blActualAccum;
    loraNavContext.frames[frameIndex].brAccum = loraNavContext.status.brActualAccum;
    loraNavContext.status.frameCount = frameIndex + 1u;
}

static void navApplyReplayFrame(void)
{
    uint16_t frameIndex = loraNavContext.status.frameIndex;
    const loraNavControlFrameStruct* frame;
    wheelSpeedStruct baseTargetSpeed;
    wheelSpeedStruct encoderCorrection;
    chassisMotionCommandStruct replayCommand;
    float rampScale;
    float errorLimit = loraNavContext.errorLimitPulses;
    float correctionKp = loraNavContext.correctionKp;
    float correctionLimit = loraNavContext.correctionLimit;
    float rotationProjection;

    if (frameIndex >= loraNavContext.status.frameCount)
    {
        navStopMotion(LORA_NAV_DONE);
        buzzerBeepEvent(BEEP_TICKS_LONG);
        return;
    }

    frame = &loraNavContext.frames[frameIndex];
    loraNavContext.status.flError = (float) (frame->flAccum - loraNavContext.status.flActualAccum);
    loraNavContext.status.frError = (float) (frame->frAccum - loraNavContext.status.frActualAccum);
    loraNavContext.status.blError = (float) (frame->blAccum - loraNavContext.status.blActualAccum);
    loraNavContext.status.brError = (float) (frame->brAccum - loraNavContext.status.brActualAccum);

    /* 历史yaw修正属于旋转owner：先从累计误差中剔除旋转模态，再判错和纠偏。 */
    rotationProjection = (-loraNavContext.status.flError +
        loraNavContext.status.frError - loraNavContext.status.blError +
        loraNavContext.status.brError) * 0.25f;
    loraNavContext.status.flError += rotationProjection;
    loraNavContext.status.frError -= rotationProjection;
    loraNavContext.status.blError += rotationProjection;
    loraNavContext.status.brError -= rotationProjection;

    if (absf(loraNavContext.status.flError) > errorLimit ||
        absf(loraNavContext.status.frError) > errorLimit ||
        absf(loraNavContext.status.blError) > errorLimit ||
        absf(loraNavContext.status.brError) > errorLimit)
    {
        navStopMotion(LORA_NAV_ERROR);
        buzzerBeepEvent(BEEP_TICKS_LONG);
        return;
    }

    rampScale = navRampScale(frameIndex, loraNavContext.status.frameCount);
    baseTargetSpeed.fl = frame->baseTargetSpeed.fl * rampScale;
    baseTargetSpeed.fr = frame->baseTargetSpeed.fr * rampScale;
    baseTargetSpeed.bl = frame->baseTargetSpeed.bl * rampScale;
    baseTargetSpeed.br = frame->baseTargetSpeed.br * rampScale;
    encoderCorrection.fl = navClampFloat(
        correctionKp * loraNavContext.status.flError, correctionLimit);
    encoderCorrection.fr = navClampFloat(
        correctionKp * loraNavContext.status.frError, correctionLimit);
    encoderCorrection.bl = navClampFloat(
        correctionKp * loraNavContext.status.blError, correctionLimit);
    encoderCorrection.br = navClampFloat(
        correctionKp * loraNavContext.status.brError, correctionLimit);

    replayCommand.vx = 0.0f;
    replayCommand.vy = 0.0f;
    replayCommand.wz = frame->wz * rampScale;
    chassisApplicationSetMotionCommand(replayCommand);
    loraNavContext.yawRateLoopDividerCount++;
    if (loraNavContext.yawRateLoopDividerCount >= YAW_RATE_LOOP_DIVIDER)
    {
        loraNavContext.yawRateLoopDividerCount = 0u;
        chassisApplicationYawRateTick();
    }
    chassisApplicationApplyReplayWheelTarget(
        baseTargetSpeed,
        encoderCorrection,
        replayCommand.wz);
    loraNavContext.status.frameIndex = frameIndex + 1u;
}

static void navApplyRemoteCommand(void)
{
    chassisMotionCommandStruct cmd;
    /* 上层已完成模式3/模式4 driveGate；这里按 loraRemote owner 缓存的窄配置映射 raw 摇杆。 */
    cmd = loraRemoteGetMotionForGate(1u);
    chassisApplicationSetMotionCommand(cmd);

    /* 角速度环 6ms 节拍（YAW_RATE_LOOP_DIVIDER） */
    loraNavContext.yawRateLoopDividerCount++;
    if (loraNavContext.yawRateLoopDividerCount >= YAW_RATE_LOOP_DIVIDER)
    {
        loraNavContext.yawRateLoopDividerCount = 0u;
        chassisApplicationYawRateTick();
    }

    chassisApplicationApplyCommandWithLimit(
        cmd,
        loraNavContext.loraVMaxMps,
        loraNavContext.loraWzMaxRadps);
}

static void navDrainPendingEdges(void)
{
    /* 链路未就绪 / 锁定 / 链路丢失 期间, 把残留的单按事件丢弃, 防止恢复后误触发 */
    (void) loraRemoteRecordEdge();
    (void) loraRemoteReplayEdge();
}

void loraNavControlInit(void)
{
    const loraRemoteParamViewStruct remoteParams = {
        LORA_V_MAX_MPS, LORA_WZ_MAX_RADPS, (float) LORA_STICK_DEADZONE};
    const loraNavControlParamViewStruct navParams = {
        NAV_CORRECTION_KP, NAV_CORRECTION_LIMIT, NAV_ERROR_LIMIT_PULSES,
        LORA_V_MAX_MPS, LORA_WZ_MAX_RADPS};

    loraRemoteInit();
    loraRemoteApplyParams(&remoteParams);
    loraNavControlApplyParams(&navParams);

    loraNavContext.speedLoopDividerCount = 0u;
    loraNavContext.yawRateLoopDividerCount = 0u;
    loraNavContext.loraTickDividerCount = 0u;
    loraNavContext.lockPrevUnlocked = 0u;
    loraNavContext.linkInitReady = 0u;
    loraNavContext.linkAliveTickCount = 0u;
    loraNavContext.linkLostTickCount = 0u;
    loraNavContext.status.frameCount = 0u;
    loraNavContext.status.frameIndex = 0u;
    navResetActualAccum();
    chassisApplicationSetYawRateEnable(0u);
    loraNavContext.status.state = LORA_NAV_IDLE;
    loraNavContext.status.seq = 0u;
    loraNavContext.status.valid = 1u;
    loraNavControlPublish();
}

void loraNavControlAbortSession(void)
{
    loraNavContext.status.frameCount = 0u;
    loraNavContext.status.frameIndex = 0u;
    loraNavContext.linkAliveTickCount = 0u;
    loraNavContext.linkLostTickCount = 0u;
    loraNavContext.lockPrevUnlocked = 0u;
    navResetActualAccum();
    navDrainPendingEdges();
    loraNavContext.status.state = LORA_NAV_IDLE;
    loraNavControlPublish();
}

void loraNavControlApplyParams(const loraNavControlParamViewStruct *params)
{
    if (params == 0) return;
    loraNavContext.correctionKp = params->correctionKp;
    loraNavContext.correctionLimit = params->correctionLimit;
    loraNavContext.errorLimitPulses = params->errorLimitPulses;
    loraNavContext.loraVMaxMps = params->loraVMaxMps;
    loraNavContext.loraWzMaxRadps = params->loraWzMaxRadps;
}

void loraNavControlPit500us(uint8_t standalone, uint8_t launchGate)
{
    uint8_t isUnlocked;
    uint8_t linkAlive;

    /* 1ms LoRa tick: 消费帧 + chord/edge 状态机。standalone 传给 chord 分流(模式4 解锁 / 模式3 阶段请求)。 */
    loraNavContext.loraTickDividerCount++;
    if (loraNavContext.loraTickDividerCount >= LORA_TICK_DIVIDER)
    {
        loraNavContext.loraTickDividerCount = 0u;
        loraRemoteTickMs(standalone);
    }

    linkAlive = loraRemoteIsLinkAlive();

    /* 启动初始过滤: 链路连续保持 ~1s 才允许进入正常工作流;
     * 必须先于锁定检查执行 -- 上电默认锁定, 若 gated 在 isUnlocked 之后,
     * linkAliveTickCount 会一直停在 0, 用户解锁后才开始计 1s,
     * 期间首次 S3/S4 单按会被 navDrainPendingEdges 静默吞掉
     */
    if (!loraNavContext.linkInitReady)
    {
        if (linkAlive)
        {
            if (loraNavContext.linkAliveTickCount < LORA_INIT_VALID_TICKS)
            {
                loraNavContext.linkAliveTickCount++;
                if (loraNavContext.linkAliveTickCount >= LORA_INIT_VALID_TICKS)
                {
                    loraNavContext.linkInitReady = 1u;
                }
            }
        }
        else
        {
            loraNavContext.linkAliveTickCount = 0u;
        }
        loraNavContext.speedLoopDividerCount = 0u;
        chassisApplicationSetYawRateEnable(0u);
        motorControlStopAll();
        navDrainPendingEdges();
        loraNavControlPublish();
        return;
    }

    /* 驱动门控（"unlocked"=允许跑）按模式分流(B6)：
     *   模式4(脱机 standalone)：本地 S3+S4 解锁状态(原义)；
     *   模式3(联机非 standalone)：飞机到顶门控 launchGate(=core1 下发 LAUNCH 位=飞机已发车&&到顶)——
     *     飞机起飞爬高期 launchGate=0 → 车锁定不动，到巡航高后 =1 → 车可驾驶(车禁动直到飞机到顶)。
     * 边沿切换均触发长鸣; 锁定 = 急停。 */
    isUnlocked = standalone ? loraRemoteIsUnlocked() : launchGate;
    if (isUnlocked != loraNavContext.lockPrevUnlocked)
    {
        buzzerBeepEvent(BEEP_TICKS_LONG);
        if (!isUnlocked)
        {
            navStopMotion(LORA_NAV_IDLE);
        }
        loraNavContext.lockPrevUnlocked = isUnlocked;
    }

    if (!isUnlocked)
    {
        loraNavContext.speedLoopDividerCount = 0u;
        chassisApplicationSetYawRateEnable(0u);
        motorControlStopAll();
        navDrainPendingEdges();
        loraNavControlPublish();
        return;
    }

    /* 链路丢失: 强制零速, 保留录制 / 回放进度; 录制中连续断 >2s 后丢弃缓冲 */
    if (!linkAlive)
    {
        if (loraNavContext.linkLostTickCount < LORA_LINK_LOST_DISCARD_TICKS)
        {
            loraNavContext.linkLostTickCount++;
            if (loraNavContext.linkLostTickCount >= LORA_LINK_LOST_DISCARD_TICKS &&
                loraNavContext.status.state == LORA_NAV_RECORDING)
            {
                navStopMotion(LORA_NAV_IDLE);
                loraNavContext.status.frameCount = 0u;
                buzzerBeepEvent(BEEP_TICKS_LONG);
            }
        }
        chassisApplicationSetYawRateEnable(0u);
        chassisApplicationApplyCommandWithLimit(
            NAV_ZERO_COMMAND,
            loraNavContext.loraVMaxMps,
            loraNavContext.loraWzMaxRadps);
        loraNavContext.speedLoopDividerCount = 0u;
        motorControlStopAll();
        navDrainPendingEdges();
        loraNavControlPublish();
        return;
    }
    loraNavContext.linkLostTickCount = 0u;

    /* S4 单按上升沿: 录制开关 (chord 抑制后才会到达此处) */
    if (loraRemoteRecordEdge())
    {
        if (loraNavContext.status.state == LORA_NAV_RECORDING)
        {
            navFinishRecording();
        }
        else if (loraNavContext.status.state != LORA_NAV_ERROR)
        {
            navStartRecording();
        }
        /* ERROR为故障闭锁态：消费按键但保持停车，只有新的owner/授权流程可退出。 */
    }

    /* S3 单按上升沿: 回放开关 */
    if (loraRemoteReplayEdge())
    {
        if (loraNavContext.status.state == LORA_NAV_REPLAYING)
        {
            navStopMotion(LORA_NAV_DONE);
            buzzerBeepEvent(BEEP_TICKS_LONG);
        }
        else if (loraNavContext.status.state == LORA_NAV_READY ||
                 loraNavContext.status.state == LORA_NAV_DONE)
        {
            navStartReplay();
        }
    }

    /* 速度环 @ 2ms */
    loraNavContext.speedLoopDividerCount++;
    if (loraNavContext.speedLoopDividerCount >= SPEED_LOOP_DIVIDER)
    {
        chassisApplicationSnapshotStruct snapshot;

        loraNavContext.speedLoopDividerCount = 0u;
        chassisApplicationUpdateFeedback();
        chassisApplicationGetSnapshot(&snapshot);
        navAccumulateEncoder(snapshot.encoderData);

        if (loraNavContext.status.state == LORA_NAV_RECORDING)
        {
            chassisApplicationSetYawRateEnable(1u);
            navApplyRemoteCommand();
            navRecordFrame();
            motorControlSpeedTick();
        }
        else if (loraNavContext.status.state == LORA_NAV_REPLAYING)
        {
            navApplyReplayFrame();
            if (loraNavContext.status.state == LORA_NAV_REPLAYING)
            {
                motorControlSpeedTick();
            }
        }
        else if (navIsManualDriveState(loraNavContext.status.state))
        {
            chassisApplicationSetYawRateEnable(1u);
            navApplyRemoteCommand();
            motorControlSpeedTick();
        }
        else
        {
            chassisApplicationSetYawRateEnable(0u);
            motorControlStopAll();
        }
    }

    if (navShouldRunOutput(loraNavContext.status.state))
    {
        motorControlCurrentTick();
        motorControlOutput();
    }
    loraNavControlPublish();
}

void loraNavControlWhile(void)
{
    /* LoRa 帧消费与 chord/edge 状态机由 PIT 内部 loraRemoteTickMs 完成,
     * 调试与 LCD 刷新由 core0Loop 顶层标志位驱动, 此处无周期前台任务
     */
}

void loraNavControlGetSnapshot(loraNavControlSnapshotStruct *out)
{
    uint8_t retry;

    if (out == 0)
    {
        return;
    }

    for (retry = 0u; retry < 3u; retry++)
    {
        uint32_t before = loraNavPublishGeneration;
        loraNavControlSnapshotStruct snapshot;

        __DMB();
        snapshot = loraNavPublished;
        __DMB();
        if (((before & 1u) == 0u) && (before == loraNavPublishGeneration))
        {
            *out = snapshot;
            return;
        }
    }

    {
        const loraNavControlSnapshotStruct empty = {.state = LORA_NAV_IDLE};
        *out = empty;
    }
}

static void loraNavControlPublish(void)
{
    loraNavControlSnapshotStruct snapshot = loraNavContext.status;

    snapshot.seq++;
    snapshot.valid = 1u;
    loraNavContext.status.seq = snapshot.seq;
    loraNavContext.status.valid = snapshot.valid;
    loraNavPublishGeneration++;
    __DMB();
    loraNavPublished = snapshot;
    __DMB();
    loraNavPublishGeneration++;
}
