#include "chassisApplication.h"

#include <math.h>

#include "commonDef.h"
#include "configChassisPhysical.h"
#include "configChassisPidDefaults.h"
#include "lowPassFilter.h"
#include "motorControl.h"
#include "PID.h"
#include "zf_common_interrupt.h" /* CPUIntIdx2 命令锁 + snapshot DMB */

#define CHASSIS_IMU_DISPLAY_STALE_FEEDBACK_LIMIT (20u) /* 最快500us反馈拍下至少覆盖10ms */
#define CHASSIS_IMU_PRODUCER_STALE_FEEDBACK_LIMIT (20u) /* 成功读到同一seq；仅诊断，不停车 */
#define CHASSIS_ATTITUDE_FAULT_HOLD_SAMPLES (700u) /* 1ms IMU样本，覆盖多次200ms STATUS发布 */

typedef struct
{
    chassisMecanumConfigStruct config;
    chassisMotionCommandStruct targetCommand;
    wheelSpeedStruct baseWheelSpeed;
    wheelSpeedStruct targetWheelSpeed;
    wheelSpeedStruct feedbackWheelSpeed;
    encoderDataStruct encoderData;
    imuSnapshotStruct imu;
    PID yawRatePid;
    float yawCorrection;
    float headingKp;
    float headingRateLimit;
    float headingReference;
    float headingError;
    float headingRateTarget;
    float yawRateOutputLimit;
    uint8_t yawRateEnabled;
    uint8_t yawControlMode;
    uint8_t headingReferenceValid;
    uint8_t imuDisplayStaleFeedbackCount;
    uint8_t imuProducerStaleFeedbackCount;
    uint16_t attitudeFaultHoldSamples;
    uint8_t attitudeFaultActive;
    uint32_t lastImuSeq;
    uint32_t lastImuFaultSeq;
    chassisSpeedStruct actualSpeed;
    LowPassFilterData odomVxLpf;
    LowPassFilterData odomVyLpf;
    LowPassFilterData odomYawRateLpf;
    uint32_t snapshotSeq;
} chassisApplicationContextStruct;

static chassisApplicationContextStruct chassisApplicationContext = {0};
static volatile chassisApplicationSnapshotStruct chassisApplicationPublished = {0};
static volatile uint32_t chassisApplicationPublishGeneration = 0u;

static void chassisApplicationPublish(void);
static void chassisApplicationSetMotionCommandInternal(chassisMotionCommandStruct command);
static void chassisApplicationResetYawState(void);
static void chassisApplicationApplyYawCorrection(wheelSpeedStruct baseWheelSpeed);
static uint32_t chassisApplicationCommandLock(void);
static void chassisApplicationCommandUnlock(uint32_t irqWasEnabled);

static float chassisApplicationWrapPi(float angle)
{
    const float pi = 3.14159265358979323846f;
    const float twoPi = 6.28318530717958647692f;
    while (angle > pi) angle -= twoPi;
    while (angle < -pi) angle += twoPi;
    return angle;
}

static chassisMotionCommandStruct chassisApplicationLimitCommand(
    chassisMotionCommandStruct command,
    float maxLinearSpeedMps,
    float maxYawRateRadps)
{
    if (!isfinite(command.vx) || !isfinite(command.vy) || !isfinite(command.wz))
    {
        command.vx = 0.0f;
        command.vy = 0.0f;
        command.wz = 0.0f;
    }

    if (maxLinearSpeedMps <= 0.0f)
    {
        command.vx = 0.0f;
        command.vy = 0.0f;
    }
    else
    {
        command.vx = clampSym(command.vx, maxLinearSpeedMps);
        command.vy = clampSym(command.vy, maxLinearSpeedMps);
    }

    if (maxYawRateRadps <= 0.0f)
    {
        command.wz = 0.0f;
    }
    else
    {
        command.wz = clampSym(command.wz, maxYawRateRadps);
    }
    return command;
}

uint8_t chassisApplicationInit(void)
{
    const chassisApplicationParamViewStruct params = {
        CHASSIS_YAW_RATE_KP,
        CHASSIS_YAW_RATE_KI,
        CHASSIS_YAW_RATE_KD,
        CHASSIS_YAW_RATE_INTEGRAL_MAX,
        CHASSIS_HEADING_KP,
        CHASSIS_HEADING_RATE_LIMIT_RADPS,
        CHASSIS_YAW_RATE_OUTPUT_LIMIT};
    return chassisApplicationApplyParams(&params);
}

uint8_t chassisApplicationApplyParams(const chassisApplicationParamViewStruct *params)
{
    chassisMecanumConfigStruct config;

    if (params == 0) return 1u;

    chassisMecanumConfigInit(
        &config,
        CHASSIS_WHEEL_RADIUS,
        CHASSIS_WHEEL_BASE,
        CHASSIS_WHEEL_TRACK,
        CHASSIS_ENCODER_PULSES_PER_REV,
        CHASSIS_SPEED_SAMPLE_PERIOD_S,
        CHASSIS_RS485_MAX_LINEAR_SPEED_MPS);
    chassisApplicationContext.config = config;

    pidInit(
        &chassisApplicationContext.yawRatePid,
        params->yawRateIntegralMax,
        0.0f,
        params->yawRateKp,
        params->yawRateKi,
        params->yawRateKd,
        CHASSIS_YAW_RATE_DERIVATIVE_LPF);
    chassisApplicationContext.yawCorrection = 0.0f;
    chassisApplicationContext.headingKp = params->headingKp;
    chassisApplicationContext.headingRateLimit = params->headingRateLimit;
    chassisApplicationContext.yawRateOutputLimit = params->yawRateOutputLimit;
    chassisApplicationContext.yawRateEnabled = 0u;
    chassisApplicationContext.yawControlMode = (uint8_t) CHASSIS_YAW_DISABLED;
    chassisApplicationContext.headingReferenceValid = 0u;
    chassisApplicationContext.imuDisplayStaleFeedbackCount =
        CHASSIS_IMU_DISPLAY_STALE_FEEDBACK_LIMIT;
    chassisApplicationContext.imuProducerStaleFeedbackCount = 0u;
    chassisApplicationContext.attitudeFaultHoldSamples = 0u;
    chassisApplicationContext.attitudeFaultActive = 0u;
    chassisApplicationContext.lastImuSeq = chassisApplicationContext.imu.seq;
    chassisApplicationContext.lastImuFaultSeq = chassisApplicationContext.imu.faultSeq;

    /* 里程计合成速度低通器（遥测用，0.1 系数） */
    lowPassFilterInit(&chassisApplicationContext.odomVxLpf, CHASSIS_ODOM_LPF_ALPHA);
    lowPassFilterInit(&chassisApplicationContext.odomVyLpf, CHASSIS_ODOM_LPF_ALPHA);
    lowPassFilterInit(&chassisApplicationContext.odomYawRateLpf, CHASSIS_ODOM_LPF_ALPHA);
    chassisApplicationContext.actualSpeed.vx = 0.0f;
    chassisApplicationContext.actualSpeed.vy = 0.0f;
    chassisApplicationContext.actualSpeed.wz = 0.0f;

    chassisApplicationStop();

    return 0u;
}

void chassisApplicationApplyYawOutputLimit(float outputLimit)
{
    chassisApplicationContext.yawRateOutputLimit = (outputLimit > 0.0f) ? outputLimit : 0.0f;
}

void chassisApplicationSetMotionCommand(chassisMotionCommandStruct command)
{
    uint32_t irqWasEnabled = chassisApplicationCommandLock();
    chassisApplicationSetMotionCommandInternal(command);
    chassisApplicationPublish();
    chassisApplicationCommandUnlock(irqWasEnabled);
}

void chassisApplicationApplyWheelTarget(wheelSpeedStruct targetSpeed)
{
    uint32_t irqWasEnabled = chassisApplicationCommandLock();
    chassisApplicationContext.baseWheelSpeed = targetSpeed;
    chassisApplicationContext.targetWheelSpeed = targetSpeed;
    motorControlSetWheelSpeed(targetSpeed);
    chassisApplicationPublish();
    chassisApplicationCommandUnlock(irqWasEnabled);
}

void chassisApplicationApplyReplayWheelTarget(
    wheelSpeedStruct baseTarget,
    wheelSpeedStruct encoderCorrection,
    float wz)
{
    float rotationProjection;
    chassisMotionCommandStruct command = {0.0f, 0.0f, wz};
    wheelSpeedStruct translationalCorrection;
    uint32_t irqWasEnabled = chassisApplicationCommandLock();

    if (!isfinite(wz) ||
        !isfinite(baseTarget.fl) || !isfinite(baseTarget.fr) ||
        !isfinite(baseTarget.bl) || !isfinite(baseTarget.br) ||
        !isfinite(encoderCorrection.fl) || !isfinite(encoderCorrection.fr) ||
        !isfinite(encoderCorrection.bl) || !isfinite(encoderCorrection.br))
    {
        chassisApplicationResetYawState();
        chassisApplicationContext.baseWheelSpeed.fl = 0.0f;
        chassisApplicationContext.baseWheelSpeed.fr = 0.0f;
        chassisApplicationContext.baseWheelSpeed.bl = 0.0f;
        chassisApplicationContext.baseWheelSpeed.br = 0.0f;
        chassisApplicationContext.targetWheelSpeed = chassisApplicationContext.baseWheelSpeed;
        motorControlStopAll();
        chassisApplicationPublish();
        chassisApplicationCommandUnlock(irqWasEnabled);
        return;
    }

    /* 剔除四轮纠偏中的旋转模态 (-,+,-,+)，由当前 yaw owner 独占旋转。 */
    rotationProjection = (-encoderCorrection.fl + encoderCorrection.fr -
        encoderCorrection.bl + encoderCorrection.br) * 0.25f;
    translationalCorrection.fl = encoderCorrection.fl + rotationProjection;
    translationalCorrection.fr = encoderCorrection.fr - rotationProjection;
    translationalCorrection.bl = encoderCorrection.bl + rotationProjection;
    translationalCorrection.br = encoderCorrection.br - rotationProjection;
    chassisApplicationSetMotionCommandInternal(command);
    baseTarget.fl += translationalCorrection.fl;
    baseTarget.fr += translationalCorrection.fr;
    baseTarget.bl += translationalCorrection.bl;
    baseTarget.br += translationalCorrection.br;
    chassisApplicationApplyYawCorrection(baseTarget);
    chassisApplicationPublish();
    chassisApplicationCommandUnlock(irqWasEnabled);
}

void chassisApplicationStop(void)
{
    chassisMotionCommandStruct stopCommand = {0.0f, 0.0f, 0.0f};

    chassisApplicationSetMotionCommandInternal(stopCommand);
    chassisApplicationContext.targetWheelSpeed.fl = 0.0f;
    chassisApplicationContext.targetWheelSpeed.fr = 0.0f;
    chassisApplicationContext.targetWheelSpeed.bl = 0.0f;
    chassisApplicationContext.targetWheelSpeed.br = 0.0f;

    chassisApplicationContext.baseWheelSpeed = chassisApplicationContext.targetWheelSpeed;
    chassisApplicationResetYawState();
    chassisApplicationPublish();
}

void chassisApplicationUpdateFeedback(void)
{
    imuSnapshotStruct imuSnapshot = chassisApplicationContext.imu;
    uint8_t snapshotRead;
    uint8_t sequenceAdvanced;
    uint8_t faultAdvanced;
    uint32_t sequenceAdvanceCount;

    chassisApplicationContext.encoderData = encoderSample();
    chassisApplicationContext.feedbackWheelSpeed = motorControlUpdateSpeedFeedback(chassisApplicationContext.encoderData);

    snapshotRead = IMUTryGetSnapshot(&imuSnapshot);
    sequenceAdvanced = (uint8_t) (snapshotRead != 0u &&
        imuSnapshot.seq != chassisApplicationContext.lastImuSeq);
    sequenceAdvanceCount = sequenceAdvanced ?
        (uint32_t) (imuSnapshot.seq - chassisApplicationContext.lastImuSeq) : 0u;
    faultAdvanced = (uint8_t) (snapshotRead != 0u &&
        imuSnapshot.faultSeq != chassisApplicationContext.lastImuFaultSeq);
    if (sequenceAdvanced != 0u)
    {
        chassisApplicationContext.imuDisplayStaleFeedbackCount = 0u;
    }
    else if (chassisApplicationContext.imuDisplayStaleFeedbackCount <
        CHASSIS_IMU_DISPLAY_STALE_FEEDBACK_LIMIT)
    {
        chassisApplicationContext.imuDisplayStaleFeedbackCount++;
    }
    if (sequenceAdvanced != 0u)
    {
        chassisApplicationContext.imuProducerStaleFeedbackCount = 0u;
    }
    else if ((snapshotRead != 0u) &&
        (chassisApplicationContext.imuProducerStaleFeedbackCount <
            CHASSIS_IMU_PRODUCER_STALE_FEEDBACK_LIMIT))
    {
        chassisApplicationContext.imuProducerStaleFeedbackCount++;
    }
    imuSnapshot.fresh = sequenceAdvanced;
    imuSnapshot.healthy = (uint8_t) (imuSnapshot.valid != 0u &&
        faultAdvanced == 0u && isfinite(imuSnapshot.yawAngle) &&
        isfinite(imuSnapshot.yawRate) &&
        chassisApplicationContext.imuProducerStaleFeedbackCount <
            CHASSIS_IMU_PRODUCER_STALE_FEEDBACK_LIMIT);
    if (snapshotRead != 0u)
    {
        chassisApplicationContext.lastImuSeq = imuSnapshot.seq;
        chassisApplicationContext.lastImuFaultSeq = imuSnapshot.faultSeq;
    }
    chassisApplicationContext.imu = imuSnapshot;
    if ((snapshotRead != 0u) &&
        ((imuSnapshot.valid == 0u) || (faultAdvanced != 0u) ||
         !isfinite(imuSnapshot.yawAngle) || !isfinite(imuSnapshot.yawRate) ||
         chassisApplicationContext.imuProducerStaleFeedbackCount >=
            CHASSIS_IMU_PRODUCER_STALE_FEEDBACK_LIMIT))
    {
        chassisApplicationContext.attitudeFaultHoldSamples =
            CHASSIS_ATTITUDE_FAULT_HOLD_SAMPLES;
        /* 只撤销依赖姿态的闭环历史；合法底盘运动目标和电机授权保持。 */
        chassisApplicationResetYawState();
    }
    else if ((sequenceAdvanced != 0u) &&
        (chassisApplicationContext.attitudeFaultHoldSamples != 0u))
    {
        if (sequenceAdvanceCount >=
            (uint32_t) chassisApplicationContext.attitudeFaultHoldSamples)
        {
            chassisApplicationContext.attitudeFaultHoldSamples = 0u;
        }
        else
        {
            chassisApplicationContext.attitudeFaultHoldSamples -=
                (uint16_t) sequenceAdvanceCount;
        }
    }
    chassisApplicationContext.attitudeFaultActive = (uint8_t) (
        (imuSnapshot.valid == 0u) ||
        (chassisApplicationContext.attitudeFaultHoldSamples != 0u));

    /* 编码器正解算合成底盘实速(vx/vy) + 陀螺 yawRate(wz)，各过 0.1 低通后存 actualSpeed（遥测用）。
     * wz 取陀螺 yawRate（非正解算的 wz）——遥测以陀螺角速度为准；低通不污染控制用 imu.yawRate。 */
    {
        chassisMecanumConfigStruct configSnapshot = chassisApplicationContext.config;
        wheelSpeedStruct fbSnapshot = chassisApplicationContext.feedbackWheelSpeed;
        chassisSpeedStruct odom = chassisMecanumForward(&configSnapshot, fbSnapshot);
        lowPassFilter(&chassisApplicationContext.odomVxLpf, odom.vx);
        lowPassFilter(&chassisApplicationContext.odomVyLpf, odom.vy);
        lowPassFilter(&chassisApplicationContext.odomYawRateLpf,
            isfinite(imuSnapshot.yawRate) ? imuSnapshot.yawRate : 0.0f);
        chassisApplicationContext.actualSpeed.vx = chassisApplicationContext.odomVxLpf.filteredValue;
        chassisApplicationContext.actualSpeed.vy = chassisApplicationContext.odomVyLpf.filteredValue;
        chassisApplicationContext.actualSpeed.wz = chassisApplicationContext.odomYawRateLpf.filteredValue;
    }
    chassisApplicationPublish();
}

void chassisApplicationGetSnapshot(chassisApplicationSnapshotStruct *out)
{
    uint8_t attempt;
    chassisApplicationSnapshotStruct snapshot = {0};
    const chassisApplicationSnapshotStruct invalid = {0};

    if (0 == out) return;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        uint32_t before = chassisApplicationPublishGeneration;
        uint32_t after;
        if ((before & 1u) != 0u) continue;
        __DMB();
        snapshot.targetCommand.vx = chassisApplicationPublished.targetCommand.vx;
        snapshot.targetCommand.vy = chassisApplicationPublished.targetCommand.vy;
        snapshot.targetCommand.wz = chassisApplicationPublished.targetCommand.wz;
        snapshot.baseWheelSpeed.fl = chassisApplicationPublished.baseWheelSpeed.fl;
        snapshot.baseWheelSpeed.fr = chassisApplicationPublished.baseWheelSpeed.fr;
        snapshot.baseWheelSpeed.bl = chassisApplicationPublished.baseWheelSpeed.bl;
        snapshot.baseWheelSpeed.br = chassisApplicationPublished.baseWheelSpeed.br;
        snapshot.targetWheelSpeed.fl = chassisApplicationPublished.targetWheelSpeed.fl;
        snapshot.targetWheelSpeed.fr = chassisApplicationPublished.targetWheelSpeed.fr;
        snapshot.targetWheelSpeed.bl = chassisApplicationPublished.targetWheelSpeed.bl;
        snapshot.targetWheelSpeed.br = chassisApplicationPublished.targetWheelSpeed.br;
        snapshot.feedbackWheelSpeed.fl = chassisApplicationPublished.feedbackWheelSpeed.fl;
        snapshot.feedbackWheelSpeed.fr = chassisApplicationPublished.feedbackWheelSpeed.fr;
        snapshot.feedbackWheelSpeed.bl = chassisApplicationPublished.feedbackWheelSpeed.bl;
        snapshot.feedbackWheelSpeed.br = chassisApplicationPublished.feedbackWheelSpeed.br;
        snapshot.encoderData.flCount = chassisApplicationPublished.encoderData.flCount;
        snapshot.encoderData.frCount = chassisApplicationPublished.encoderData.frCount;
        snapshot.encoderData.blCount = chassisApplicationPublished.encoderData.blCount;
        snapshot.encoderData.brCount = chassisApplicationPublished.encoderData.brCount;
        snapshot.imu = chassisApplicationPublished.imu;
        snapshot.actualSpeed.vx = chassisApplicationPublished.actualSpeed.vx;
        snapshot.actualSpeed.vy = chassisApplicationPublished.actualSpeed.vy;
        snapshot.actualSpeed.wz = chassisApplicationPublished.actualSpeed.wz;
        snapshot.yawCorrection = chassisApplicationPublished.yawCorrection;
        snapshot.headingReference = chassisApplicationPublished.headingReference;
        snapshot.headingError = chassisApplicationPublished.headingError;
        snapshot.headingRateTarget = chassisApplicationPublished.headingRateTarget;
        snapshot.yawRateEnabled = chassisApplicationPublished.yawRateEnabled;
        snapshot.yawControlMode = chassisApplicationPublished.yawControlMode;
        snapshot.attitudeHealthy = chassisApplicationPublished.attitudeHealthy;
        snapshot.attitudeDataFresh = chassisApplicationPublished.attitudeDataFresh;
        snapshot.attitudeFaultActive = chassisApplicationPublished.attitudeFaultActive;
        snapshot.seq = chassisApplicationPublished.seq;
        snapshot.valid = chassisApplicationPublished.valid;
        __DMB();
        after = chassisApplicationPublishGeneration;
        if ((before == after) && ((after & 1u) == 0u))
        {
            *out = snapshot;
            return;
        }
    }
    *out = invalid;
}

void chassisApplicationApplyCommandWithLimit(
    chassisMotionCommandStruct command,
    float maxLinearSpeedMps,
    float maxYawRateRadps)
{
    chassisMecanumConfigStruct configSnapshot = chassisApplicationContext.config;
    wheelSpeedStruct wheelSpeed;
    chassisMotionCommandStruct limitedCommand;

    limitedCommand = chassisApplicationLimitCommand(command, maxLinearSpeedMps, maxYawRateRadps);
    chassisApplicationSetMotionCommandInternal(limitedCommand);
    chassisMecanumConfigSetMaxLinearSpeed(&configSnapshot, maxLinearSpeedMps);

    /* 非零 wz 保留旋转前馈；零 wz 只保留平移，由 heading 外环独占旋转。 */
    wheelSpeed = chassisMecanumInverse(&configSnapshot, limitedCommand);
    chassisApplicationApplyYawCorrection(wheelSpeed);
    chassisApplicationPublish();
}

void chassisApplicationYawRateTick(void)
{
    float targetYawRate;
    float feedbackYawRate;
    uint8_t desiredMode;

    if (!chassisApplicationContext.yawRateEnabled)
    {
        chassisApplicationResetYawState();
        return;
    }
    if (chassisApplicationContext.imu.healthy == 0u ||
        !isfinite(chassisApplicationContext.imu.yawAngle) ||
        !isfinite(chassisApplicationContext.imu.yawRate))
    {
        chassisApplicationResetYawState();
        return;
    }

    desiredMode = (chassisApplicationContext.targetCommand.wz == 0.0f) ?
        (uint8_t) CHASSIS_YAW_HEADING : (uint8_t) CHASSIS_YAW_RATE;
    if (desiredMode != chassisApplicationContext.yawControlMode)
    {
        pidReset(&chassisApplicationContext.yawRatePid);
        chassisApplicationContext.yawCorrection = 0.0f;
        chassisApplicationContext.headingError = 0.0f;
        chassisApplicationContext.headingRateTarget = 0.0f;
        if (desiredMode == (uint8_t) CHASSIS_YAW_HEADING)
        {
            chassisApplicationContext.headingReference =
                chassisApplicationContext.imu.yawAngle;
            chassisApplicationContext.headingReferenceValid = 1u;
        }
        else
        {
            chassisApplicationContext.headingReferenceValid = 0u;
        }
        chassisApplicationContext.yawControlMode = desiredMode;
    }

    if (desiredMode == (uint8_t) CHASSIS_YAW_HEADING)
    {
        if (chassisApplicationContext.headingReferenceValid == 0u)
        {
            chassisApplicationContext.headingReference =
                chassisApplicationContext.imu.yawAngle;
            chassisApplicationContext.headingReferenceValid = 1u;
        }
        chassisApplicationContext.headingError = chassisApplicationWrapPi(
            chassisApplicationContext.headingReference -
            chassisApplicationContext.imu.yawAngle);
        chassisApplicationContext.headingRateTarget = clampSym(
            chassisApplicationContext.headingKp *
                chassisApplicationContext.headingError,
            chassisApplicationContext.headingRateLimit);
        targetYawRate = chassisApplicationContext.headingRateTarget;
    }
    else
    {
        chassisApplicationContext.headingError = 0.0f;
        chassisApplicationContext.headingRateTarget =
            chassisApplicationContext.targetCommand.wz;
        targetYawRate = chassisApplicationContext.targetCommand.wz;
    }
    feedbackYawRate = chassisApplicationContext.imu.yawRate;

    chassisApplicationContext.yawRatePid.expectedValue = targetYawRate;
    pidProcess(&chassisApplicationContext.yawRatePid, feedbackYawRate);
    chassisApplicationContext.yawCorrection = clampSym(
        chassisApplicationContext.yawRatePid.controlValue,
        chassisApplicationContext.yawRateOutputLimit);
}

void chassisApplicationSetYawRateEnable(uint8_t enable)
{
    uint8_t normalized = enable ? 1u : 0u;

    if (normalized == chassisApplicationContext.yawRateEnabled) return;
    chassisApplicationResetYawState();
    chassisApplicationContext.yawRateEnabled = normalized;
    chassisApplicationPublish();
}

static void chassisApplicationSetMotionCommandInternal(chassisMotionCommandStruct command)
{
    chassisApplicationContext.targetCommand = command;
}

static void chassisApplicationResetYawState(void)
{
    pidReset(&chassisApplicationContext.yawRatePid);
    chassisApplicationContext.yawCorrection = 0.0f;
    chassisApplicationContext.headingReference = 0.0f;
    chassisApplicationContext.headingError = 0.0f;
    chassisApplicationContext.headingRateTarget = 0.0f;
    chassisApplicationContext.headingReferenceValid = 0u;
    chassisApplicationContext.yawControlMode = (uint8_t) CHASSIS_YAW_DISABLED;
}

static void chassisApplicationApplyYawCorrection(wheelSpeedStruct baseWheelSpeed)
{
    float yawCorr = chassisApplicationContext.yawRateEnabled ?
        chassisApplicationContext.yawCorrection : 0.0f;
    chassisApplicationContext.baseWheelSpeed = baseWheelSpeed;
    baseWheelSpeed.fl -= yawCorr;
    baseWheelSpeed.fr += yawCorr;
    baseWheelSpeed.bl -= yawCorr;
    baseWheelSpeed.br += yawCorr;
    chassisApplicationContext.targetWheelSpeed = baseWheelSpeed;
    motorControlSetWheelSpeed(baseWheelSpeed);
}

static void chassisApplicationPublish(void)
{
    chassisApplicationContext.snapshotSeq++;
    chassisApplicationPublishGeneration++;
    __DMB();
    chassisApplicationPublished.targetCommand.vx = chassisApplicationContext.targetCommand.vx;
    chassisApplicationPublished.targetCommand.vy = chassisApplicationContext.targetCommand.vy;
    chassisApplicationPublished.targetCommand.wz = chassisApplicationContext.targetCommand.wz;
    chassisApplicationPublished.baseWheelSpeed.fl = chassisApplicationContext.baseWheelSpeed.fl;
    chassisApplicationPublished.baseWheelSpeed.fr = chassisApplicationContext.baseWheelSpeed.fr;
    chassisApplicationPublished.baseWheelSpeed.bl = chassisApplicationContext.baseWheelSpeed.bl;
    chassisApplicationPublished.baseWheelSpeed.br = chassisApplicationContext.baseWheelSpeed.br;
    chassisApplicationPublished.targetWheelSpeed.fl = chassisApplicationContext.targetWheelSpeed.fl;
    chassisApplicationPublished.targetWheelSpeed.fr = chassisApplicationContext.targetWheelSpeed.fr;
    chassisApplicationPublished.targetWheelSpeed.bl = chassisApplicationContext.targetWheelSpeed.bl;
    chassisApplicationPublished.targetWheelSpeed.br = chassisApplicationContext.targetWheelSpeed.br;
    chassisApplicationPublished.feedbackWheelSpeed.fl = chassisApplicationContext.feedbackWheelSpeed.fl;
    chassisApplicationPublished.feedbackWheelSpeed.fr = chassisApplicationContext.feedbackWheelSpeed.fr;
    chassisApplicationPublished.feedbackWheelSpeed.bl = chassisApplicationContext.feedbackWheelSpeed.bl;
    chassisApplicationPublished.feedbackWheelSpeed.br = chassisApplicationContext.feedbackWheelSpeed.br;
    chassisApplicationPublished.encoderData.flCount = chassisApplicationContext.encoderData.flCount;
    chassisApplicationPublished.encoderData.frCount = chassisApplicationContext.encoderData.frCount;
    chassisApplicationPublished.encoderData.blCount = chassisApplicationContext.encoderData.blCount;
    chassisApplicationPublished.encoderData.brCount = chassisApplicationContext.encoderData.brCount;
    chassisApplicationPublished.imu = chassisApplicationContext.imu;
    chassisApplicationPublished.actualSpeed.vx = chassisApplicationContext.actualSpeed.vx;
    chassisApplicationPublished.actualSpeed.vy = chassisApplicationContext.actualSpeed.vy;
    chassisApplicationPublished.actualSpeed.wz = chassisApplicationContext.actualSpeed.wz;
    chassisApplicationPublished.yawCorrection = chassisApplicationContext.yawCorrection;
    chassisApplicationPublished.headingReference = chassisApplicationContext.headingReference;
    chassisApplicationPublished.headingError = chassisApplicationContext.headingError;
    chassisApplicationPublished.headingRateTarget = chassisApplicationContext.headingRateTarget;
    chassisApplicationPublished.yawRateEnabled = chassisApplicationContext.yawRateEnabled;
    chassisApplicationPublished.yawControlMode = chassisApplicationContext.yawControlMode;
    chassisApplicationPublished.attitudeHealthy =
        (uint8_t) (chassisApplicationContext.imu.healthy != 0u);
    chassisApplicationPublished.attitudeDataFresh = (uint8_t) (
        chassisApplicationContext.imu.valid != 0u &&
        chassisApplicationContext.imuDisplayStaleFeedbackCount <
            CHASSIS_IMU_DISPLAY_STALE_FEEDBACK_LIMIT);
    chassisApplicationPublished.attitudeFaultActive =
        chassisApplicationContext.attitudeFaultActive;
    chassisApplicationPublished.seq = chassisApplicationContext.snapshotSeq;
    chassisApplicationPublished.valid = 1u;
    __DMB();
    chassisApplicationPublishGeneration++;
}

static uint32_t chassisApplicationCommandLock(void)
{
    uint32_t irqWasEnabled = NVIC_GetEnableIRQ(CPUIntIdx2_IRQn);
    NVIC_DisableIRQ(CPUIntIdx2_IRQn);
    __DMB();
    return irqWasEnabled;
}

static void chassisApplicationCommandUnlock(uint32_t irqWasEnabled)
{
    __DMB();
    if (irqWasEnabled != 0u)
    {
        NVIC_EnableIRQ(CPUIntIdx2_IRQn);
    }
}
