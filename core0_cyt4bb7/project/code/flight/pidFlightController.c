#include "pidFlightController.h"

#include "PID.h"
#include "IMU.h"
#include "motor.h"
#include "commonDef.h"
#include "configFlightControlDefaults.h"
#include "configFlightTiming.h"
#include "flightParams.h"
#include "modeFlight.h"
#include "zf_common_interrupt.h"

/*
 * core0 定高飞控 PID 控制器（仅 FULL_ALT_HOLD，已删除全部调试模式分支）
 *   视觉速度环 9ms + 位置环 27ms（视觉 errX/Y → pitch/roll 角度参考）
 *     → 外环 3ms 角度 PID（pitch/roll）+ 偏航角度环 3ms（yawErr → yawRateRef）
 *       → 内环 1ms 角速度 PID（pitch/roll/yaw）→ 混控
 *   定高偏移 altitudeOffsetPct 由 altitudeHold 写入，叠加到基准油门
 *   运动前馈 ffVel* 叠加到速度目标，ff* 叠加到角度参考 / 偏航参考
 */

typedef struct
{
    flightPidParamStruct pitchAngle;
    flightPidParamStruct rollAngle;
    flightPidParamStruct pitchRate;
    flightPidParamStruct rollRate;
    flightPidParamStruct yawRate;
    flightPidParamStruct posX;
    flightPidParamStruct posY;
    flightPidParamStruct posVelX;
    flightPidParamStruct posVelY;
    flightPidParamStruct yawAngle;
    float pitchRefRad;
    float rollRefRad;
    float yawRateRefRadS;
    float posAttCompXGainPxPerRad;
    float posAttCompYGainPxPerRad;
    float posVelCmdLimit;
    float posAngleLimitRad;
    float yawRateCmdLimit;
    float rateCmdLimitPitch;
    float rateCmdLimitRoll;
    float pitchRateFF;
    float rollRateFF;
    float ctrlLimitPctPitch;
    float ctrlLimitPctRoll;
    float ctrlLimitPctYaw;
    float throttleMinPct;
    float throttleMaxPct;
    float baseThrottlePct;
} pidFlightConfigStruct;

typedef struct
{
    volatile pidFlightSnapshotStruct snapshot;
    pidFlightConfigStruct config;
    PID pitchAnglePid;
    PID pitchRatePid;
    PID rollAnglePid;
    PID rollRatePid;
    PID yawRatePid;
    PID posXPid;
    PID posYPid;
    PID posVelXPid;
    PID posVelYPid;
    PID yawAnglePid;
    float posHeldRollCorr;
    float posHeldPitchCorr;
    uint8_t posTargetPrimed;
    uint8_t posVelPrimed;
    uint8_t posPrevKfValid;
    uint16_t posKfInvalidTicks;
    uint8_t posPrevVisionActive;
    float posVelTargetX;
    float posVelTargetY;
    uint8_t angleLoopCount;
    uint8_t posVelLoopCount;
    uint8_t posLoopCount;
    uint8_t yawAngleLoopCount;
    volatile uint8_t idleThrottleMode;
    volatile uint8_t idleThrottleWasActive;
    volatile uint8_t motionBarrierTicks;
} pidFlightControllerContextStruct;

static pidFlightControllerContextStruct controllerContext;

#define pidFlight             controllerContext.snapshot
#define pidConfig             controllerContext.config
#define pitchAnglePid         controllerContext.pitchAnglePid
#define pitchRatePid          controllerContext.pitchRatePid
#define rollAnglePid          controllerContext.rollAnglePid
#define rollRatePid           controllerContext.rollRatePid
#define yawRatePid            controllerContext.yawRatePid
#define posXPid               controllerContext.posXPid
#define posYPid               controllerContext.posYPid
#define posVelXPid            controllerContext.posVelXPid
#define posVelYPid            controllerContext.posVelYPid
#define yawAnglePid           controllerContext.yawAnglePid
#define posHeldRollCorr       controllerContext.posHeldRollCorr
#define posHeldPitchCorr      controllerContext.posHeldPitchCorr
#define posTargetPrimed       controllerContext.posTargetPrimed
#define posVelPrimed          controllerContext.posVelPrimed
#define posPrevKfValid        controllerContext.posPrevKfValid
#define posKfInvalidTicks     controllerContext.posKfInvalidTicks
#define posPrevVisionActive   controllerContext.posPrevVisionActive
#define posVelTargetX         controllerContext.posVelTargetX
#define posVelTargetY         controllerContext.posVelTargetY
#define angleLoopCount        controllerContext.angleLoopCount
#define posVelLoopCount       controllerContext.posVelLoopCount
#define posLoopCount          controllerContext.posLoopCount
#define yawAngleLoopCount     controllerContext.yawAngleLoopCount
#define idleThrottleMode      controllerContext.idleThrottleMode
#define idleThrottleWasActive controllerContext.idleThrottleWasActive
#define motionBarrierTicks    controllerContext.motionBarrierTicks

static void loadConfig(void)
{
    flightParamsStruct params;
    flightParamsGetActive(&params);
    pidConfig.pitchAngle = params.pitchAngle;
    pidConfig.rollAngle = params.rollAngle;
    pidConfig.pitchRate = params.pitchRate;
    pidConfig.rollRate = params.rollRate;
    pidConfig.yawRate = params.yawRate;
    pidConfig.posX = params.posX;
    pidConfig.posY = params.posY;
    pidConfig.posVelX = params.posVelX;
    pidConfig.posVelY = params.posVelY;
    pidConfig.yawAngle = params.yawAngle;
    pidConfig.pitchRefRad = params.pitchRefRad;
    pidConfig.rollRefRad = params.rollRefRad;
    pidConfig.yawRateRefRadS = params.yawRateRefRadS;
    pidConfig.posAttCompXGainPxPerRad = params.posAttCompXGainPxPerRad;
    pidConfig.posAttCompYGainPxPerRad = params.posAttCompYGainPxPerRad;
    pidConfig.posVelCmdLimit = params.posVelCmdLimit;
    pidConfig.posAngleLimitRad = params.posAngleLimitRad;
    pidConfig.yawRateCmdLimit = params.yawRateCmdLimit;
    pidConfig.rateCmdLimitPitch = params.rateCmdLimitPitch;
    pidConfig.rateCmdLimitRoll = params.rateCmdLimitRoll;
    pidConfig.pitchRateFF = params.pitchRateFF;
    pidConfig.rollRateFF = params.rollRateFF;
    pidConfig.ctrlLimitPctPitch = params.ctrlLimitPctPitch;
    pidConfig.ctrlLimitPctRoll = params.ctrlLimitPctRoll;
    pidConfig.ctrlLimitPctYaw = params.ctrlLimitPctYaw;
    pidConfig.throttleMinPct = params.throttleMinPct;
    pidConfig.throttleMaxPct = params.throttleMaxPct;
    pidConfig.baseThrottlePct = params.baseThrottlePct;
}

/* 速度环已与视觉位置环解耦：速度内环在 CLOSED_LOOP 下与姿态环同级常驻运行（velocityLoopUpdate），
 * 位置外环只负责生成/冻结/归零速度目标 posVelTarget（positionTargetUpdate），速度环再叠加 MOTION 速度前馈。 */

/* ===== 内部工具 ===== */

/* PID 单拍：写期望 → 处理反馈 → 输出钳幅 ±limit。 */
static inline float runPidClamped(PID *pid, float ref, float feedback, float limit)
{
    pid->expectedValue = ref;
    pidProcess(pid, feedback);
    return clampf(pid->controlValue, -limit, limit);
}

/* PID 单拍 + 角速度前馈：输出 = clampf(pidOut + ffCoeff*ref, ±limit)。
 * 仅角速度内环 pitch/roll 用（前馈量 = 目标角速度 = ref = expectedValue）。 */
static inline float runPidFF(PID *pid, float ref, float feedback, float ffCoeff, float limit)
{
    pid->expectedValue = ref;
    pidProcess(pid, feedback);
    return clampf(pid->controlValue + ffCoeff * ref, -limit, limit);
}

/* 定点串级复位：外环位置 PID + 内环速度 PID + 调度/保持状态。 */
/* 位置串级的非 PID 辅助状态清零（首测/重捕标记、保持修正、KF/视觉态、速度目标、分频计数）。
 * 重载增益版 resetPositionCascade 与仅清状态版 resetAllPidState 共用。 */
static void resetPositionCascadeState(void)
{
    posTargetPrimed = 0u;
    posVelPrimed = 0u;
    posHeldRollCorr = 0.0f;
    posHeldPitchCorr = 0.0f;
    posPrevKfValid = 0u;
    posKfInvalidTicks = 0u;
    posPrevVisionActive = 0u;
    posVelTargetX = 0.0f;
    posVelTargetY = 0.0f;
    posVelLoopCount = 0u;
    posLoopCount = 0u;
}

/* 定点串级复位（重载增益版）：4 个位置/速度 PID 从 flightParams 重载增益 + 清状态 + 辅助状态清零。 */
static void resetPositionCascade(void)
{
    pidInitFromParams(&posXPid, &pidConfig.posX, 0.0f); /* 目标误差为 0（^ 顶到目标中点） */
    pidInitFromParams(&posYPid, &pidConfig.posY, 0.0f);
    pidInitFromParams(&posVelXPid, &pidConfig.posVelX, 0.0f);
    pidInitFromParams(&posVelYPid, &pidConfig.posVelY, 0.0f);

    resetPositionCascadeState();
}

/* 全 PID 重载增益版（pidInitFromParams：从 flightParams 重载增益 + 清状态 + 设 expectedValue）。
 * 仅用于 Init / ApplyParams（增益可能变）。 */
static void resetAllPid(void)
{
    pidInitFromParams(&pitchAnglePid, &pidConfig.pitchAngle, pidConfig.pitchRefRad);
    pidInitFromParams(&rollAnglePid, &pidConfig.rollAngle, pidConfig.rollRefRad);
    pidInitFromParams(&pitchRatePid, &pidConfig.pitchRate, 0.0f);
    pidInitFromParams(&rollRatePid, &pidConfig.rollRate, 0.0f);
    pidInitFromParams(&yawRatePid, &pidConfig.yawRate, 0.0f);

    resetPositionCascade();

    pidInitFromParams(&yawAnglePid, &pidConfig.yawAngle, 0.0f); /* 目标 yawErr 为 0（机头对准 ^ 朝向） */
}

/* 全 PID 仅清状态版（pidReset：清累加器/lastError/controlValue/expectedValue + 重置 dLpf，保留增益）。
 * 用于 Stop（急停/disarm）+ idleThrottle 进/出边沿：增益不变只需清状态，各 PID expectedValue
 * 由下一控制拍 angle/rate/velocity/positionTarget 环重设，故清零无残留影响。 */
static void resetAllPidState(void)
{
    pidReset(&pitchAnglePid);
    pidReset(&rollAnglePid);
    pidReset(&pitchRatePid);
    pidReset(&rollRatePid);
    pidReset(&yawRatePid);

    pidReset(&posXPid);
    pidReset(&posYPid);
    pidReset(&posVelXPid);
    pidReset(&posVelYPid);

    resetPositionCascadeState();

    pidReset(&yawAnglePid);
}

/* 三个生命周期函数共有的参考值 + 循环计数器复位。 */
static void resetControlReferences(void)
{
    pidFlight.pitchRef = pidConfig.pitchRefRad;
    pidFlight.rollRef = pidConfig.rollRefRad;
    pidFlight.yawRateRef = pidConfig.yawRateRefRadS;
    angleLoopCount = 0u;
    yawAngleLoopCount = 0u;
}

/* Init/Stop 共有的控制输出清零（参考速率 + 控制量 + 电机 + 定高偏移）。 */
static void resetControlOutputs(void)
{
    pidFlight.pitchRateRef = 0.0f;
    pidFlight.rollRateRef = 0.0f;
    pidFlight.pitchCtrlPct = 0.0f;
    pidFlight.rollCtrlPct = 0.0f;
    pidFlight.yawCtrlPct = 0.0f;
    pidFlight.motorPct[0] = 0.0f;
    pidFlight.motorPct[1] = 0.0f;
    pidFlight.motorPct[2] = 0.0f;
    pidFlight.motorPct[3] = 0.0f;
    pidFlight.altitudeOffsetPct = 0.0f;
}

/* ===== 位置外环目标生成：27ms（速度内环 3 分频）=====
 * 把视觉像素误差换算为物理速度目标 posVelTargetX/Y（m/s, ZOH 供速度内环消费）。
 * 三态语义（速度环始终运行，仅目标来源不同）：
 *   ① 视觉有效(active=valid&&!held) → 跑位置 PID 更新目标 → 视觉指哪走哪
 *   ② 丢失保持期(held)             → 不跑 PID，冻结 posVelTarget 上次值（维持最后速度意图 ≤3s）
 *   ③ 无视觉/超时(!valid)          → posVelTarget 置 0（零速度位置保持/抗漂移）
 * errX↔roll(X 右向)、errY↔pitch(Y 前向)。 */
static void positionTargetUpdate(const imuSnapshotStruct* imu)
{
    uint8_t visionActive = (pidFlight.visionValid && !pidFlight.visionHeld) ? 1u : 0u;
    uint8_t firstTarget = 0u;

    /* 态 ③：无视觉/超时 → 目标归零（区别于 held 的冻结）。位置 PID 状态待下次有效时重置。 */
    if (!pidFlight.visionValid)
    {
        posVelTargetX = 0.0f;
        posVelTargetY = 0.0f;
        posPrevVisionActive = 0u;
        return;
    }

    /* 态 ②：丢失保持期 → 冻结 posVelTarget 上次值，不跑 PID。 */
    if (!visionActive)
    {
        posPrevVisionActive = 0u;
        return;
    }

    /* 态 ①：视觉有效。首次识别 / 从无效或保持恢复 → 本拍立即跑一次位置外环并预置 lastError 防 D 冲击。 */
    if (!posTargetPrimed || !posPrevVisionActive)
    {
        firstTarget = 1u;
        posTargetPrimed = 1u;
        posLoopCount = 0u;
    }
    posPrevVisionActive = 1u;

    posLoopCount++;
    if (posLoopCount >= PID_FLIGHT_POS_LOOP_DIV || firstTarget)
    {
        float physicalPitch = imu->physicalPitch;
        float physicalRoll = imu->physicalRoll;
        float rawErrX = pidFlight.visionErrX;
        float rawErrY = pidFlight.visionErrY;
        float errCompX = rawErrX - pidConfig.posAttCompXGainPxPerRad * physicalRoll;  /* errX↔roll */
        float errCompY = rawErrY - pidConfig.posAttCompYGainPxPerRad * physicalPitch; /* errY↔pitch；增益默认 0 退化纯级联 */
        posLoopCount = 0u;

        if (firstTarget) posXPid.lastError = -errCompX;
        posVelTargetX = runPidClamped(&posXPid, 0.0f, errCompX, pidConfig.posVelCmdLimit);

        if (firstTarget) posYPid.lastError = -errCompY;
        posVelTargetY = runPidClamped(&posYPid, 0.0f, errCompY, pidConfig.posVelCmdLimit);
    }
}

/* ===== 速度内环：9ms，CLOSED_LOOP 下与姿态环同级常驻 =====
 * 期望=posVelTarget + ffVel(ZOH, m/s)，反馈=KF 物理速度 m/s → 角度修正（钳 ±posAngleLimitRad）。
 * 轴对齐：roll 环用 KF 右向、pitch 环用 KF 前向（KF 内部已去 yaw+倾摆，反馈不再做像素域姿态补偿）。
 * 轴极性：roll(左倾正) 与 右向速度(右正) 反号 → roll 输出取反才是负反馈；pitch(前倾正) 与 前向(前正) 同号 → 不取反。
 * 仅更新 posHeldRollCorr/PitchCorr；rollRef/pitchRef 由 positionReferenceUpdate 每 3ms 合成（含前馈）。
 * KF 失效(kfVelValid=0)：FREEZE_TICKS(≈150ms) 内冻结 posHeldRollCorr/PitchCorr 上次值（容忍光流瞬时丢帧），
 *   超时仍未恢复 → 角度修正归零（rollRef/pitchRef 退回纯基准姿态），保证长时间失效下姿态安全；恢复时预置 lastError 防 D 冲击。 */
static void velocityLoopUpdate(void)
{
    float velX = pidFlight.kfVelRight; /* roll 环反馈 m/s */
    float velY = pidFlight.kfVelFwd;   /* pitch 环反馈 m/s */
    float velCmdLimit = pidConfig.posVelCmdLimit;
    float velTargetX = clampf(posVelTargetX + pidFlight.ffVelRight, -velCmdLimit, velCmdLimit);
    float velTargetY = clampf(posVelTargetY + pidFlight.ffVelFwd, -velCmdLimit, velCmdLimit);

    /* KF 失效降级：短时(< FREEZE_TICKS)冻结上拍角度修正，保持 posVelTarget，不跑 PID；
     * 超时则归零角度修正，让姿态退回基准（纯姿态/定高仍在，水平不再依赖陈旧速度修正）。 */
    if (!pidFlight.kfVelValid)
    {
        posPrevKfValid = 0u;
        if (posKfInvalidTicks < PID_FLIGHT_KF_INVALID_FREEZE_TICKS)
        {
            posKfInvalidTicks++; /* 冻结期：posHeldRollCorr/PitchCorr 保持上次值不变 */
        }
        else
        {
            posHeldRollCorr = 0.0f;  /* 超时：归零角度修正，保姿态安全 */
            posHeldPitchCorr = 0.0f;
        }
        return;
    }

    posKfInvalidTicks = 0u; /* KF 有效：清失效计数 */

    /* 首测 / KF 恢复：预置 lastError 防微分冲击。 */
    if (!posVelPrimed || !posPrevKfValid)
    {
        posVelXPid.lastError = velTargetX - velX;
        posVelYPid.lastError = velTargetY - velY;
        posVelPrimed = 1u;
        posPrevKfValid = 1u;
    }

    /* 极性修正（roll 轴）：物理 roll 左倾正，而速度轴右向正——二者反号。
     * +rollRef(左倾) 使右向速度减小 ⇒ roll 环对地速度阻尼的回路增益为负，
     * 须对 PID 输出取反才构成负反馈（否则正反馈发散/跑飞）。
     * pitch 环"前倾正"与"前向正"同号、回路增益为正，故 velocityLoop 仅 roll 取反、pitch 不取反。 */
    posVelXPid.expectedValue = velTargetX;
    pidProcess(&posVelXPid, velX);
    posHeldRollCorr = clampf(-posVelXPid.controlValue,
        -pidConfig.posAngleLimitRad, pidConfig.posAngleLimitRad);

    posHeldPitchCorr = runPidClamped(&posVelYPid, velTargetY, velY, pidConfig.posAngleLimitRad);
}

/* ===== 位置/速度参考合成：3ms，与姿态角环同拍 =====
 * 速度内环在 CLOSED_LOOP 下常驻运行（不再被视觉有效性掐断），按 9ms 分频。
 * 位置外环（27ms）只在速度环拍内生成/冻结/归零速度目标。
 * rollRef/pitchRef 每 3ms 合成（基准 + 速度环角度修正 ZOH + 运动前馈），保证前馈 3ms 刷新。 */
static void positionReferenceUpdate(const imuSnapshotStruct* imu)
{
    posVelLoopCount++;
    if (posVelLoopCount >= PID_FLIGHT_POS_VEL_LOOP_DIV)
    {
        posVelLoopCount = 0u;
        positionTargetUpdate(imu); /* 27ms 分频在内部：生成/冻结/归零速度目标 */
        velocityLoopUpdate();   /* 9ms：更新 posHeldRollCorr/PitchCorr */
    }

    pidFlight.rollRef = pidConfig.rollRefRad + posHeldRollCorr + pidFlight.ffRoll;
    pidFlight.pitchRef = pidConfig.pitchRefRad + posHeldPitchCorr + pidFlight.ffPitch;
}

/* ===== 偏航角度环：3ms（视觉 yawErr → yawRateRef）=====
 * 目标丢失时仅用运动前馈；输出钳位到 ±YAW_RATE_CMD_LIMIT。 */
static void yawAngleLoopUpdate(void)
{
    float yawRateCmd;
    if (!pidFlight.visionValid)
    {
        pidReset(&yawAnglePid); /* 视觉失效仅清累加器(增益不变,expectedValue 恒0)，防重捕 windup/D 冲击；原每拍全量重载属冗余 */
        yawRateCmd = 0.0f;
    }
    else
    {
        yawRateCmd = runPidClamped(&yawAnglePid, 0.0f, pidFlight.visionYawErr,
            pidConfig.yawRateCmdLimit);
    }
    pidFlight.yawRateRef = yawRateCmd + pidFlight.ffYawRate;
}

/* ===== 外环：3ms 角度 PID（pitch/roll）=====
 * pitchRef/rollRef 由位置环写入（含基准 + 位置修正 + 前馈）。 */
static void angleLoopUpdate(const imuSnapshotStruct* imu)
{
    pidFlight.pitchRateRef = runPidClamped(&pitchAnglePid, pidFlight.pitchRef,
        imu->physicalPitch, pidConfig.rateCmdLimitPitch);
    pidFlight.rollRateRef = runPidClamped(&rollAnglePid, pidFlight.rollRef,
        imu->physicalRoll, pidConfig.rateCmdLimitRoll);
}

/* ===== 内环：1ms 角速度 PID（pitch/roll/yaw）===== */
static void rateLoopUpdate(const imuSnapshotStruct* imu)
{
    pidFlight.pitchCtrlPct = runPidFF(&pitchRatePid, pidFlight.pitchRateRef,
        imu->gyroPitchFiltered, pidConfig.pitchRateFF, pidConfig.ctrlLimitPctPitch);
    pidFlight.rollCtrlPct = runPidFF(&rollRatePid, pidFlight.rollRateRef,
        imu->gyroRollFiltered, pidConfig.rollRateFF, pidConfig.ctrlLimitPctRoll);
    pidFlight.yawCtrlPct = runPidClamped(&yawRatePid, pidFlight.yawRateRef,
        imu->gyroYawFiltered, pidConfig.ctrlLimitPctYaw);
}

/* ===== 混控：基准油门 + 控制量 → 4 电机百分比 =====
 * 混控符号严格对齐 LQR 历史 T_ALLOC 物理约束：
 *   FL = base - pitchCtrl - rollCtrl + yawCtrl    (CW)
 *   FR = base - pitchCtrl + rollCtrl - yawCtrl    (CCW)
 *   BL = base + pitchCtrl - rollCtrl - yawCtrl    (CCW)
 *   BR = base + pitchCtrl + rollCtrl + yawCtrl    (CW)
 * 约定：正 pitchCtrl → 前倾力矩；正 rollCtrl → 左倾力矩；正 yawCtrl → CCW
 */
static void applyMixerAndOutput(void)
{
    float base = pidFlight.baseThrottlePct + pidFlight.altitudeOffsetPct;

    float pitchCmd = pidFlight.pitchCtrlPct;
    float rollCmd = pidFlight.rollCtrlPct;
    float yawCmd = pidFlight.yawCtrlPct;

    if ((floatIsFinite(base) == 0u) || (floatIsFinite(pitchCmd) == 0u) ||
        (floatIsFinite(rollCmd) == 0u) || (floatIsFinite(yawCmd) == 0u) ||
        (floatIsFinite(pidConfig.throttleMinPct) == 0u) ||
        (floatIsFinite(pidConfig.throttleMaxPct) == 0u))
    {
        pidFlightControllerStop();
        modeFlightRequestProtection();
        return;
    }

    float flPct = base - pitchCmd - rollCmd + yawCmd;
    float frPct = base - pitchCmd + rollCmd - yawCmd;
    float blPct = base + pitchCmd - rollCmd - yawCmd;
    float brPct = base + pitchCmd + rollCmd + yawCmd;

    if ((floatIsFinite(flPct) == 0u) || (floatIsFinite(frPct) == 0u) ||
        (floatIsFinite(blPct) == 0u) || (floatIsFinite(brPct) == 0u))
    {
        pidFlightControllerStop();
        modeFlightRequestProtection();
        return;
    }

    flPct = clampf(flPct, pidConfig.throttleMinPct, pidConfig.throttleMaxPct);
    frPct = clampf(frPct, pidConfig.throttleMinPct, pidConfig.throttleMaxPct);
    blPct = clampf(blPct, pidConfig.throttleMinPct, pidConfig.throttleMaxPct);
    brPct = clampf(brPct, pidConfig.throttleMinPct, pidConfig.throttleMaxPct);

    pidFlight.motorPct[0] = flPct;
    pidFlight.motorPct[1] = frPct;
    pidFlight.motorPct[2] = blPct;
    pidFlight.motorPct[3] = brPct;

    motorSetThrottlePercent(flPct, frPct, blPct, brPct);
}

/* WAIT 期输出：四路固定 Thr Min，不叠加任何闭环控制量。 */
static void outputIdleThrottle(void)
{
    if ((floatIsFinite(pidConfig.throttleMinPct) == 0u) ||
        (floatIsFinite(pidConfig.throttleMaxPct) == 0u))
    {
        pidFlightControllerStop();
        modeFlightRequestProtection();
        return;
    }
    float idlePct = clampf(pidConfig.throttleMinPct, 0.0f, pidConfig.throttleMaxPct);

    pidFlight.pitchRateRef = 0.0f;
    pidFlight.rollRateRef = 0.0f;
    pidFlight.pitchCtrlPct = 0.0f;
    pidFlight.rollCtrlPct = 0.0f;
    pidFlight.yawCtrlPct = 0.0f;
    pidFlight.altitudeOffsetPct = 0.0f;

    pidFlight.motorPct[0] = idlePct;
    pidFlight.motorPct[1] = idlePct;
    pidFlight.motorPct[2] = idlePct;
    pidFlight.motorPct[3] = idlePct;

    motorSetThrottlePercent(idlePct, idlePct, idlePct, idlePct);
}

/* ===== 外部接口 ===== */

void pidFlightControllerInit(void)
{
    resetAllPid();
    resetControlReferences();
    resetControlOutputs();
    idleThrottleWasActive = 0u;
    motionBarrierTicks = 0u;

    pidFlight.baseThrottlePct = pidConfig.baseThrottlePct;
    pidFlight.visionErrX = 0.0f;
    pidFlight.visionErrY = 0.0f;
    pidFlight.visionYawErr = 0.0f;
    pidFlight.visionValid = 0u;
    pidFlight.visionHeld = 0u;
    pidFlight.kfVelFwd = 0.0f;
    pidFlight.kfVelRight = 0.0f;
    pidFlight.kfVelValid = 0u;
    pidFlight.ffVelFwd = 0.0f;
    pidFlight.ffVelRight = 0.0f;
    pidFlight.ffPitch = 0.0f;
    pidFlight.ffRoll = 0.0f;
    pidFlight.ffYawRate = 0.0f;
    pidFlight.enabled = 0u;
    idleThrottleMode = 0u;
    idleThrottleWasActive = 0u;
}

void pidFlightControllerStop(void)
{
    /* enabled 必须先置零，防止 pitProcess1 中 Tick() 在 Stop 中途重写电机输出 */
    pidFlight.enabled = 0u;
    idleThrottleMode = 0u;
    idleThrottleWasActive = 0u;

    resetAllPidState(); /* 急停/disarm 只需清累加器(增益不变)；下次发车 Init 重载增益 */
    resetControlReferences();
    resetControlOutputs();

    motorStopAll();
}

void pidFlightControllerSetEnabled(uint8_t enabled)
{
    if (!enabled)
    {
        pidFlightControllerStop();
        return;
    }
    pidFlight.enabled = 1u;
}

void pidFlightControllerSetIdleThrottleMode(uint8_t active)
{
    idleThrottleMode = active ? 1u : 0u;
}

void pidFlightControllerApplyParams(void)
{
    /* 热重载：用 flightParams 最新值重置所有 PID 与基准油门。
     * 仅在非 CLOSED_LOOP 态由前台调用（cm_7_0 按 safetyState 门控，飞行中不触发）。
     * enabled 不变（停机态保持停机），仅刷新增益/限幅/参考。 */
    loadConfig();
    resetAllPid();
    resetControlReferences();
    pidFlight.baseThrottlePct = pidConfig.baseThrottlePct;
}

void pidFlightControllerSetGuidanceCommand(
    const pidFlightGuidanceCommandStruct *command)
{
    uint32_t primask;
    if (command == 0) return;
    primask = __get_PRIMASK();
    __disable_irq();
    pidFlight.visionErrX = command->visionErrX;
    pidFlight.visionErrY = command->visionErrY;
    pidFlight.visionYawErr = command->visionYawErr;
    pidFlight.visionValid = command->visionValid;
    pidFlight.visionHeld = command->visionHeld;
    pidFlight.kfVelFwd = command->kfVelFwd;
    pidFlight.kfVelRight = command->kfVelRight;
    pidFlight.kfVelValid = command->kfVelValid;
    pidFlight.ffVelFwd = command->ffVelFwd;
    pidFlight.ffVelRight = command->ffVelRight;
    pidFlight.ffPitch = command->ffPitch;
    pidFlight.ffRoll = command->ffRoll;
    pidFlight.ffYawRate = command->ffYawRate;
    __set_PRIMASK(primask);
}

void pidFlightControllerSetAltitudeOffset(float value)
{
    pidFlight.altitudeOffsetPct = value;
}

void pidFlightControllerGetSnapshot(pidFlightSnapshotStruct *out)
{
    uint32_t primask;
    if (out == 0) return;
    primask = __get_PRIMASK();
    __disable_irq();
    *out = pidFlight;
    __set_PRIMASK(primask);
}

void pidFlightControllerRequestMotionBarrier(uint8_t ticks)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (ticks > motionBarrierTicks) motionBarrierTicks = ticks;
    __set_PRIMASK(primask);
}

uint8_t pidFlightControllerMotionBarrierPending(void)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t pending;
    __disable_irq();
    pending = motionBarrierTicks;
    __set_PRIMASK(primask);
    return pending;
}

void pidFlightControllerTick(void)
{
    imuSnapshotStruct imu;
    IMUGetSnapshot(&imu);
    pidFlight.seq++;
    if (motionBarrierTicks != 0u)
    {
        pidFlight.ffVelFwd = 0.0f;
        pidFlight.ffVelRight = 0.0f;
        pidFlight.ffPitch = 0.0f;
        pidFlight.ffRoll = 0.0f;
        pidFlight.ffYawRate = 0.0f;
        motionBarrierTicks--;
    }
    if (!pidFlight.enabled)
    {
        idleThrottleWasActive = 0u;
        motorStopAll();
        return;
    }

    if (idleThrottleMode)
    {
        if (!idleThrottleWasActive)
        {
            resetAllPidState(); /* 进起转旁路：清累加器(增益不变) */
            resetControlReferences();
            resetControlOutputs();
            idleThrottleWasActive = 1u;
        }
        outputIdleThrottle();
        return;
    }

    if (idleThrottleWasActive)
    {
        resetAllPidState(); /* 出起转旁路恢复闭环：清累加器(增益不变)，expectedValue 下一拍重设 */
        resetControlReferences();
        resetControlOutputs();
        idleThrottleWasActive = 0u;
    }

    /* 偏航角度环：每 3 拍 = 3ms（yawErr → yawRateRef） */
    yawAngleLoopCount++;
    if (yawAngleLoopCount >= PID_FLIGHT_YAW_ANGLE_LOOP_DIV)
    {
        yawAngleLoopCount = 0u;
        yawAngleLoopUpdate();
    }

    /* 姿态角环：每 3 拍 = 3ms。positionReferenceUpdate 内部再分频：
     * 速度内环 9ms（CLOSED_LOOP 下常驻，不被视觉掐断）、位置外环 27ms（仅生成/冻结/归零速度目标）。
     * 同一到期拍严格按 位置目标 → 速度内环（写 rollRef/pitchRef）→ 姿态角环 执行。 */
    angleLoopCount++;
    if (angleLoopCount >= PID_FLIGHT_ANGLE_LOOP_DIV)
    {
        angleLoopCount = 0u;
        positionReferenceUpdate(&imu);
        angleLoopUpdate(&imu);
    }

    rateLoopUpdate(&imu);
    applyMixerAndOutput();
}
