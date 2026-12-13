#include "motorControl.h"

#include "commonDef.h"
#include "configChassisPidDefaults.h"
#include "configChassisPhysical.h"
#include "currentSense.h"
#include "motor.h"
#include "PID.h"
#include "lowPassFilter.h"
#include "zf_common_interrupt.h" /* __get_PRIMASK/__disable_irq/__set_PRIMASK（失控解锁临界区）*/

typedef struct
{
    float targetSpeed;
    float feedbackSpeed;
    float targetCurrent;
    float feedbackCurrent;
    float motorOutput;
    PID speedPid;
    PID currentPid;
    LowPassFilterData speedFeedbackLpf;
} motorControlWheelDataStruct;

typedef struct
{
    motorControlWheelDataStruct fl;
    motorControlWheelDataStruct fr;
    motorControlWheelDataStruct bl;
    motorControlWheelDataStruct br;
    volatile uint8_t runawayLatched;
    uint16_t runawaySatCount[4];
    uint32_t snapshotSeq;
    uint8_t snapshotPublishDivider;
} motorControlContextStruct;

static motorControlContextStruct motorControlContext = {
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, {0}, {0}, {0}},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, {0}, {0}, {0}},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, {0}, {0}, {0}},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, {0}, {0}, {0}},
    0u,
    {0u, 0u, 0u, 0u},
    0u,
    0u};
static volatile motorControlSnapshotStruct motorControlPublished = {
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    0u, 0u, 0u};
static volatile uint32_t motorControlPublishGeneration = 0u;

/* 失控保护状态（motorControlOutput 内 ISR 维护；IsRunawayLatched 前台可读）：
 * 任一轮 motorOutput 持续饱和达 MOTOR_RUNAWAY_TICKS → latched 持久锁定。
 * 解锁路径：复位/重上电后的静态初值，或 motorControlClearRunaway(运行时人工解锁，菜单 K5 长按)。
 * latched 被前台查询、motorControlOutput(500µs ISR) 改写，故该成员保持 volatile；
 * 计数仅在 ISR 或关中断解锁路径内访问。 */

static void motorControlInitWheel(
    motorControlWheelDataStruct* wheel,
    float speedKp,
    float speedKi,
    float speedKd,
    float speedIntegralMax,
    float currentKp,
    float currentKi,
    float currentKd,
    float currentIntegralMax);
static void motorControlResetWheel(motorControlWheelDataStruct* wheel);
static void motorControlSpeedTickWheel(motorControlWheelDataStruct* wheel);
static void motorControlCurrentTickWheel(motorControlWheelDataStruct* wheel);
static void motorControlUpdateSpeedFeedbackWheel(motorControlWheelDataStruct* wheel, int16_t encoderCount);
static void motorControlPublish(void);
static void motorControlPublishThrottled(void);
static void motorControlPublishWheel(
    volatile motorControlWheelSnapshotStruct *out,
    const motorControlWheelDataStruct *wheel);
static void motorControlReadPublishedWheel(
    motorControlWheelSnapshotStruct *out,
    const volatile motorControlWheelSnapshotStruct *published);
static uint32_t motorControlCommandLock(void);
static void motorControlCommandUnlock(uint32_t irqWasEnabled);

void motorControlInit(void)
{
    const motorControlParamViewStruct params = {
        {MOTOR_CONTROL_FL_SPEED_KP, MOTOR_CONTROL_FR_SPEED_KP, MOTOR_CONTROL_BL_SPEED_KP, MOTOR_CONTROL_BR_SPEED_KP},
        {MOTOR_CONTROL_FL_SPEED_KI, MOTOR_CONTROL_FR_SPEED_KI, MOTOR_CONTROL_BL_SPEED_KI, MOTOR_CONTROL_BR_SPEED_KI},
        {MOTOR_CONTROL_FL_SPEED_KD, MOTOR_CONTROL_FR_SPEED_KD, MOTOR_CONTROL_BL_SPEED_KD, MOTOR_CONTROL_BR_SPEED_KD},
        MOTOR_CONTROL_SPEED_PID_INTEGRAL_MAX,
        {MOTOR_CONTROL_FL_CURRENT_KP, MOTOR_CONTROL_FR_CURRENT_KP, MOTOR_CONTROL_BL_CURRENT_KP, MOTOR_CONTROL_BR_CURRENT_KP},
        {MOTOR_CONTROL_FL_CURRENT_KI, MOTOR_CONTROL_FR_CURRENT_KI, MOTOR_CONTROL_BL_CURRENT_KI, MOTOR_CONTROL_BR_CURRENT_KI},
        {MOTOR_CONTROL_FL_CURRENT_KD, MOTOR_CONTROL_FR_CURRENT_KD, MOTOR_CONTROL_BL_CURRENT_KD, MOTOR_CONTROL_BR_CURRENT_KD},
        MOTOR_CONTROL_CURRENT_PID_INTEGRAL_MAX};
    motorControlApplyParams(&params);
}

void motorControlApplyParams(const motorControlParamViewStruct *params)
{
    if (params == 0) return;
    motorControlInitWheel(
        &motorControlContext.fl,
        params->speedKp[0], params->speedKi[0], params->speedKd[0],
        params->speedIntegralMax,
        params->currentKp[0], params->currentKi[0], params->currentKd[0],
        params->currentIntegralMax);
    motorControlInitWheel(
        &motorControlContext.fr,
        params->speedKp[1], params->speedKi[1], params->speedKd[1],
        params->speedIntegralMax,
        params->currentKp[1], params->currentKi[1], params->currentKd[1],
        params->currentIntegralMax);
    motorControlInitWheel(
        &motorControlContext.bl,
        params->speedKp[2], params->speedKi[2], params->speedKd[2],
        params->speedIntegralMax,
        params->currentKp[2], params->currentKi[2], params->currentKd[2],
        params->currentIntegralMax);
    motorControlInitWheel(
        &motorControlContext.br,
        params->speedKp[3], params->speedKi[3], params->speedKd[3],
        params->speedIntegralMax,
        params->currentKp[3], params->currentKi[3], params->currentKd[3],
        params->currentIntegralMax);

    /* 参数热重建不解除持久失控锁定；复位/重上电依靠静态初值清 0，运行时只能 K5 人工解锁。 */
    motorControlContext.runawaySatCount[0] = 0u;
    motorControlContext.runawaySatCount[1] = 0u;
    motorControlContext.runawaySatCount[2] = 0u;
    motorControlContext.runawaySatCount[3] = 0u;

    motorControlStopAll();
}

void motorControlStopAll(void)
{
    motorControlResetWheel(&motorControlContext.fl);
    motorControlResetWheel(&motorControlContext.fr);
    motorControlResetWheel(&motorControlContext.bl);
    motorControlResetWheel(&motorControlContext.br);
    motorStopAll();
    motorControlPublishThrottled();
}

/* 调参专用：复位除 selected 外所有轮的控制态（PID 累加器清零 + 目标/输出归零 = 空闲自由），只保留选中轮闭环。
 * 防非选中轮零目标极限环震颤（见 motorControl.h 说明）。每输出拍调用，PWM 由后续 motorControlOutput 写 0。
 * 只清控制态、**不动 feedbackSpeed/feedbackCurrent**（保留传感器反馈供 16ch 遥测显示非选中轮真实量）。 */
void motorControlStopWheelExcept(uint8_t selected)
{
    motorControlWheelDataStruct* wheels[4] = {
        &motorControlContext.fl,
        &motorControlContext.fr,
        &motorControlContext.bl,
        &motorControlContext.br};
    uint8_t sel = (uint8_t) (selected & 0x03u);
    uint8_t i;

    for (i = 0u; i < 4u; i++)
    {
        if (i != sel)
        {
            wheels[i]->targetSpeed = 0.0f;
            wheels[i]->targetCurrent = 0.0f;
            wheels[i]->motorOutput = 0.0f;
            pidReset(&wheels[i]->speedPid);   /* 清积分/累加器，防零目标 windup */
            pidReset(&wheels[i]->currentPid);
        }
    }
}

void motorControlSetWheelSpeed(wheelSpeedStruct targetSpeed)
{
    uint32_t irqWasEnabled = motorControlCommandLock();
    motorControlContext.fl.targetSpeed = targetSpeed.fl;
    motorControlContext.fr.targetSpeed = targetSpeed.fr;
    motorControlContext.bl.targetSpeed = targetSpeed.bl;
    motorControlContext.br.targetSpeed = targetSpeed.br;
    motorControlCommandUnlock(irqWasEnabled);
}

void motorControlSetWheelTargetCurrent(wheelSpeedStruct targetCurrent)
{
    uint32_t irqWasEnabled = motorControlCommandLock();
    motorControlContext.fl.targetCurrent = clampSym(targetCurrent.fl, MOTOR_CONTROL_CURRENT_LIMIT);
    motorControlContext.fr.targetCurrent = clampSym(targetCurrent.fr, MOTOR_CONTROL_CURRENT_LIMIT);
    motorControlContext.bl.targetCurrent = clampSym(targetCurrent.bl, MOTOR_CONTROL_CURRENT_LIMIT);
    motorControlContext.br.targetCurrent = clampSym(targetCurrent.br, MOTOR_CONTROL_CURRENT_LIMIT);
    motorControlCommandUnlock(irqWasEnabled);
}

void motorControlSetOpenLoopOutput(wheelSpeedStruct openLoopOutput)
{
    uint32_t irqWasEnabled = motorControlCommandLock();
    motorControlContext.fl.motorOutput = clampSym(openLoopOutput.fl, MOTOR_CONTROL_OUTPUT_LIMIT);
    motorControlContext.fr.motorOutput = clampSym(openLoopOutput.fr, MOTOR_CONTROL_OUTPUT_LIMIT);
    motorControlContext.bl.motorOutput = clampSym(openLoopOutput.bl, MOTOR_CONTROL_OUTPUT_LIMIT);
    motorControlContext.br.motorOutput = clampSym(openLoopOutput.br, MOTOR_CONTROL_OUTPUT_LIMIT);
    motorControlCommandUnlock(irqWasEnabled);
}

void motorControlGetSnapshot(motorControlSnapshotStruct *out)
{
    uint8_t attempt;
    motorControlSnapshotStruct snapshot = {0};
    const motorControlSnapshotStruct invalid = {0};

    if (0 == out) return;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        uint32_t before = motorControlPublishGeneration;
        uint32_t after;
        if ((before & 1u) != 0u) continue;
        __DMB();
        motorControlReadPublishedWheel(&snapshot.fl, &motorControlPublished.fl);
        motorControlReadPublishedWheel(&snapshot.fr, &motorControlPublished.fr);
        motorControlReadPublishedWheel(&snapshot.bl, &motorControlPublished.bl);
        motorControlReadPublishedWheel(&snapshot.br, &motorControlPublished.br);
        snapshot.seq = motorControlPublished.seq;
        snapshot.runawayLatched = motorControlPublished.runawayLatched;
        snapshot.valid = motorControlPublished.valid;
        __DMB();
        after = motorControlPublishGeneration;
        if ((before == after) && ((after & 1u) == 0u))
        {
            *out = snapshot;
            return;
        }
    }
    *out = invalid;
}

wheelSpeedStruct motorControlUpdateSpeedFeedback(encoderDataStruct encoderData)
{
    wheelSpeedStruct speed;

    motorControlUpdateSpeedFeedbackWheel(&motorControlContext.fl, encoderData.flCount);
    motorControlUpdateSpeedFeedbackWheel(&motorControlContext.fr, encoderData.frCount);
    motorControlUpdateSpeedFeedbackWheel(&motorControlContext.bl, encoderData.blCount);
    motorControlUpdateSpeedFeedbackWheel(&motorControlContext.br, encoderData.brCount);
    speed.fl = motorControlContext.fl.feedbackSpeed;
    speed.fr = motorControlContext.fr.feedbackSpeed;
    speed.bl = motorControlContext.bl.feedbackSpeed;
    speed.br = motorControlContext.br.feedbackSpeed;
    return speed;
}

void motorControlUpdateCurrentFeedback(void)
{
    currentSenseSnapshotStruct snapshot;

    currentSenseGetSnapshot(&snapshot);
    motorControlContext.fl.feedbackCurrent = (float) snapshot.fl;
    motorControlContext.fr.feedbackCurrent = (float) snapshot.fr;
    motorControlContext.bl.feedbackCurrent = (float) snapshot.bl;
    motorControlContext.br.feedbackCurrent = (float) snapshot.br;
}

void motorControlSpeedTick(void)
{
    motorControlSpeedTickWheel(&motorControlContext.fl);
    motorControlSpeedTickWheel(&motorControlContext.fr);
    motorControlSpeedTickWheel(&motorControlContext.bl);
    motorControlSpeedTickWheel(&motorControlContext.br);
}

void motorControlCurrentTick(void)
{
    motorControlCurrentTickWheel(&motorControlContext.fl);
    motorControlCurrentTickWheel(&motorControlContext.fr);
    motorControlCurrentTickWheel(&motorControlContext.bl);
    motorControlCurrentTickWheel(&motorControlContext.br);
}

/* 失控检测：任一轮 motorOutput 持续饱和(|out|≥阈值)达 MOTOR_RUNAWAY_TICKS 拍 → 置 latched。
 * 放 motorControlOutput（所有控制模式唯一必经关口；OPEN_LOOP 不调 currentTick 故不能放那）。 */
static void motorRunawayDetect(void)
{
    const float out[4] = {
        motorControlContext.fl.motorOutput, motorControlContext.fr.motorOutput,
        motorControlContext.bl.motorOutput, motorControlContext.br.motorOutput};
    uint8_t i;

    for (i = 0u; i < 4u; i++)
    {
        if (absf(out[i]) >= MOTOR_RUNAWAY_SAT_THRESHOLD)
        {
            if (motorControlContext.runawaySatCount[i] < MOTOR_RUNAWAY_TICKS)
            {
                motorControlContext.runawaySatCount[i]++;
            }
            if (motorControlContext.runawaySatCount[i] >= MOTOR_RUNAWAY_TICKS)
            {
                motorControlContext.runawayLatched = 1u;
            }
        }
        else
        {
            motorControlContext.runawaySatCount[i] = 0u;
        }
    }
}

void motorControlOutput(void)
{
    uint8_t latchWasSet = motorControlContext.runawayLatched;

    if ((floatIsFinite(motorControlContext.fl.motorOutput) == 0u) ||
        (floatIsFinite(motorControlContext.fr.motorOutput) == 0u) ||
        (floatIsFinite(motorControlContext.bl.motorOutput) == 0u) ||
        (floatIsFinite(motorControlContext.br.motorOutput) == 0u))
    {
        motorControlContext.runawayLatched = 1u;
        motorControlContext.fl.motorOutput = 0.0f;
        motorControlContext.fr.motorOutput = 0.0f;
        motorControlContext.bl.motorOutput = 0.0f;
        motorControlContext.br.motorOutput = 0.0f;
        motorStopAll();
        if (latchWasSet == 0u) motorControlPublish();
        else motorControlPublishThrottled();
        return;
    }

    if (!motorControlContext.runawayLatched)
    {
        motorRunawayDetect();
    }

    if (motorControlContext.runawayLatched)
    {
        /* 持久失控锁定：全车 PWM=0。蜂鸣由 buzzer 单一所有者库仲裁播放（core0Loop 每拍
         * buzzerSetRunaway(motorControlIsRunawayLatched()) 注入，仲裁器最高优先常鸣）——本模块不再直写 BEEP。
         * 运行时仅 motorControlClearRunaway(菜单 HOME K5 长按) 解锁；复位/重上电依靠静态初值。 */
        motorStopAll();
        if (latchWasSet == 0u) motorControlPublish();
        else motorControlPublishThrottled();
        return;
    }

    motorSetSpeed(
        motorControlContext.fl.motorOutput,
        motorControlContext.fr.motorOutput,
        motorControlContext.bl.motorOutput,
        motorControlContext.br.motorOutput);
    motorControlPublishThrottled();
}

uint8_t motorControlIsRunawayLatched(void)
{
    return motorControlContext.runawayLatched;
}

/* 运行时人工解锁失控锁定（菜单 K5 长按触发）：从静止干净恢复，由发车门控/遥控正常受控。
 * 不改 PID 增益/参数；触发门槛(7s 饱和)不变。前台调用，与 500µs ISR(motorControlOutput) 竞争，
 * 故用 PRIMASK 临界区原子执行（禁用 SDK interrupt_global_*，见 embedded-safety §临界区原语）。
 * 先 motorControlStopAll() 把四轮 PID 累加器/目标/feedback/motorOutput 全清 + PWM=0，再清 latched+饱和计数：
 *   否则解锁后下一拍 motorControlOutput 会把失控瞬间残留的陈旧饱和 motorOutput 直接写回电机（带电急冲，
 *   故障未除时仍会再跑 7s 才重新锁定）。归零后从静止重新闭环，故障仍在则重新累计触发，安全。 */
void motorControlClearRunaway(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    motorControlStopAll(); /* 控制态 + 输出归零，避免恢复陈旧饱和输出 */
    motorControlContext.runawayLatched = 0u;
    motorControlContext.runawaySatCount[0] = 0u;
    motorControlContext.runawaySatCount[1] = 0u;
    motorControlContext.runawaySatCount[2] = 0u;
    motorControlContext.runawaySatCount[3] = 0u;
    motorControlPublish();
    __set_PRIMASK(primask);
}

static void motorControlInitWheel(
    motorControlWheelDataStruct* wheel,
    float speedKp,
    float speedKi,
    float speedKd,
    float speedIntegralMax,
    float currentKp,
    float currentKi,
    float currentKd,
    float currentIntegralMax)
{
    pidInit(&wheel->speedPid, speedIntegralMax, 0.0f, speedKp, speedKi, speedKd, MOTOR_CONTROL_SPEED_DERIVATIVE_LPF_ALPHA);
    pidInit(&wheel->currentPid, currentIntegralMax, 0.0f, currentKp, currentKi, currentKd, 1.0f);
    lowPassFilterInit(&wheel->speedFeedbackLpf, MOTOR_CONTROL_SPEED_FEEDBACK_LPF_ALPHA);
}

static void motorControlResetWheel(motorControlWheelDataStruct* wheel)
{
    wheel->targetSpeed = 0.0f;
    wheel->feedbackSpeed = 0.0f;
    wheel->targetCurrent = 0.0f;
    wheel->feedbackCurrent = 0.0f;
    wheel->motorOutput = 0.0f;

    pidReset(&wheel->speedPid);
    pidReset(&wheel->currentPid);
    lowPassFilterInit(&wheel->speedFeedbackLpf, wheel->speedFeedbackLpf.alpha);
}

static void motorControlSpeedTickWheel(motorControlWheelDataStruct* wheel)
{
    wheel->speedPid.expectedValue = wheel->targetSpeed;
    pidProcess(&wheel->speedPid, wheel->feedbackSpeed);
    wheel->targetCurrent = clampSym(wheel->speedPid.controlValue, MOTOR_CONTROL_CURRENT_LIMIT);
}

static void motorControlCurrentTickWheel(motorControlWheelDataStruct* wheel)
{
    wheel->currentPid.expectedValue = wheel->targetCurrent;
    pidProcess(&wheel->currentPid, wheel->feedbackCurrent);
    /* 增量式电流环抗饱和：controlValue 是累加器（每拍 +=），钳位后回写自身，
     * 防堵转 / 目标电流不可达时 controlValue 无限累积（windup）——否则反向命令需
     * 从溢出值逐拍退回，恢复迟缓。60A 强磁电机安全相关：截断累加器不影响微分项
     * （lastError/beforeLastError 已在 handler 内更新），下拍增量基于新 error 叠加在钳位值上。 */
    wheel->currentPid.controlValue = clampSym(wheel->currentPid.controlValue, MOTOR_CONTROL_OUTPUT_LIMIT);
    wheel->motorOutput = wheel->currentPid.controlValue;
}

static void motorControlUpdateSpeedFeedbackWheel(motorControlWheelDataStruct* wheel, int16_t encoderCount)
{
    lowPassFilter(&wheel->speedFeedbackLpf, (float) encoderCount);
    wheel->feedbackSpeed = wheel->speedFeedbackLpf.filteredValue;
}

static void motorControlPublish(void)
{
    motorControlContext.snapshotSeq++;
    motorControlPublishGeneration++;
    __DMB();
    motorControlPublishWheel(&motorControlPublished.fl, &motorControlContext.fl);
    motorControlPublishWheel(&motorControlPublished.fr, &motorControlContext.fr);
    motorControlPublishWheel(&motorControlPublished.bl, &motorControlContext.bl);
    motorControlPublishWheel(&motorControlPublished.br, &motorControlContext.br);
    motorControlPublished.seq = motorControlContext.snapshotSeq;
    motorControlPublished.runawayLatched = motorControlContext.runawayLatched;
    motorControlPublished.valid = 1u;
    __DMB();
    motorControlPublishGeneration++;
}

/* Snapshot仅供前台显示/遥测，不参与500µs控制反馈。按速度环同周期2ms发布，
 * 避免每个电流环拍复制四轮28个float并执行DMB；首次发布和故障边沿仍由调用方强制Publish。 */
static void motorControlPublishThrottled(void)
{
    motorControlContext.snapshotPublishDivider++;
    if ((motorControlPublished.valid == 0u) ||
        (motorControlContext.snapshotPublishDivider >= SPEED_LOOP_DIVIDER))
    {
        motorControlContext.snapshotPublishDivider = 0u;
        motorControlPublish();
    }
}

static void motorControlPublishWheel(
    volatile motorControlWheelSnapshotStruct *out,
    const motorControlWheelDataStruct *wheel)
{
    out->targetSpeed = wheel->targetSpeed;
    out->feedbackSpeed = wheel->feedbackSpeed;
    out->targetCurrent = wheel->targetCurrent;
    out->feedbackCurrent = wheel->feedbackCurrent;
    out->motorOutput = wheel->motorOutput;
    out->speedControl = wheel->speedPid.controlValue;
    out->currentControl = wheel->currentPid.controlValue;
}

static void motorControlReadPublishedWheel(
    motorControlWheelSnapshotStruct *out,
    const volatile motorControlWheelSnapshotStruct *published)
{
    out->targetSpeed = published->targetSpeed;
    out->feedbackSpeed = published->feedbackSpeed;
    out->targetCurrent = published->targetCurrent;
    out->feedbackCurrent = published->feedbackCurrent;
    out->motorOutput = published->motorOutput;
    out->speedControl = published->speedControl;
    out->currentControl = published->currentControl;
}

/* TUNE 前台和 PIT_CH0 都可提交四轮命令。只屏蔽实际承载 PIT_CH0/CH1 的 CPUIntIdx2，
 * 保持四个标量作为一次业务命令发布；不扩大为全局关中断。 */
static uint32_t motorControlCommandLock(void)
{
    uint32_t irqWasEnabled = NVIC_GetEnableIRQ(CPUIntIdx2_IRQn);
    NVIC_DisableIRQ(CPUIntIdx2_IRQn);
    __DMB();
    return irqWasEnabled;
}

static void motorControlCommandUnlock(uint32_t irqWasEnabled)
{
    __DMB();
    if (irqWasEnabled != 0u)
    {
        NVIC_EnableIRQ(CPUIntIdx2_IRQn);
    }
}
