#include "altitudeHold.h"

#include "pidFlightController.h"
#include "altitudeTof.h"
#include "PID.h"
#include "commonDef.h"
#include "configFlightTiming.h"
#include "flightParams.h"
#include "modeFlight.h"
#include "zf_common_interrupt.h"

typedef struct
{
    flightPidParamStruct posPid;
    flightPidParamStruct velPid;
    float targetMm;
    float velCmdLimit;
    float velFeedforward;
    float offsetLimitPct;
    float baseThrottlePct;
    float throttleMinPct;
} altitudeHoldConfigStruct;

typedef struct
{
    volatile uint32_t seq;
    volatile uint16_t distanceMm;
    volatile float outputPct;
    PID posPid;
    PID velPid;
    uint8_t outerDivCount;
    uint8_t wasInClosedLoop;
    uint8_t controlEnabled;
    uint8_t failsafeStage;
    uint8_t failsafeRequestDisarm;
    uint32_t faultStartMs;
    uint32_t failsafeLastMs;
    uint16_t faultAgeMs;
    float currentTarget;
    float velTarget;
    altitudeHoldConfigStruct config;
} altitudeHoldContextStruct;

static altitudeHoldContextStruct altitudeContext;

#define altitudeHold    altitudeContext
#define altPosPid       altitudeContext.posPid
#define altVelPid       altitudeContext.velPid
#define outerDivCount   altitudeContext.outerDivCount
#define wasInClosedLoop altitudeContext.wasInClosedLoop
#define holdControlEnabled altitudeContext.controlEnabled
#define currentTarget   altitudeContext.currentTarget
#define velTarget       altitudeContext.velTarget
#define altitudeConfig  altitudeContext.config

#define ALTITUDE_FAILSAFE_HOLD_MS       (3000u)
#define ALTITUDE_FAILSAFE_RAMP_PCT_PER_S (2.0f)
#define ALTITUDE_FAILSAFE_MAX_STEP_MS    (100u)

static void loadConfig(void)
{
    flightParamsStruct params;
    flightParamsGetActive(&params);
    altitudeConfig.posPid = params.altPos;
    altitudeConfig.velPid = params.altVel;
    altitudeConfig.targetMm = params.altTargetMm;
    altitudeConfig.velCmdLimit = params.altVelCmdLimit;
    altitudeConfig.velFeedforward = params.altVelFF;
    altitudeConfig.offsetLimitPct = params.altOffsetLimitPct;
    altitudeConfig.baseThrottlePct = params.baseThrottlePct;
    altitudeConfig.throttleMinPct = params.throttleMinPct;
}

static void resetPids(float target)
{
    currentTarget = target;
    pidInitFromParams(&altPosPid, &altitudeConfig.posPid, target);
    pidInitFromParams(&altVelPid, &altitudeConfig.velPid, 0.0f);
    velTarget = 0.0f;
}

static void clearRuntimeOutput(void)
{
    wasInClosedLoop = 0u;
    outerDivCount = 0u;
    velTarget = 0.0f;
    altitudeHold.outputPct = 0.0f;
    pidFlightControllerSetAltitudeOffset(0.0f);
}

uint8_t altitudeHoldInit(void)
{
    uint8_t tofReady;
    loadConfig();
    /* facade 绑定芯片并初始化；链路/测距健康态由 facade 维护，本层不再持有。 */
    tofReady = altitudeTofInit();

    resetPids(altitudeConfig.targetMm);

    altitudeHold.distanceMm = 0u;
    altitudeHold.outputPct = 0.0f;
    outerDivCount = 0u;
    wasInClosedLoop = 0u;
    holdControlEnabled = 1u;
    altitudeContext.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;
    altitudeContext.failsafeRequestDisarm = 0u;
    altitudeContext.faultStartMs = 0u;
    altitudeContext.failsafeLastMs = 0u;
    altitudeContext.faultAgeMs = 0u;

    pidFlightControllerSetAltitudeOffset(0.0f);
    return tofReady;
}

void altitudeHoldTickMs(void)
{
    altitudeTofTickMs();
}

void altitudeHoldUpdate(uint32_t nowMs)
{
    float heightMm = 0.0f;
    float velFiltered = 0.0f;
    uint8_t fresh;

    /* facade 完成取帧/姿态补偿/范围/门控/速度低通；本层只取结果。 */
    altitudeTofUpdate();
    fresh = tofGetHeight(&heightMm, &velFiltered);
    altitudeHold.distanceMm = (uint16_t) heightMm; /* 遥测/调试用，始终更新 */
    altitudeHold.seq++;

    /* 安全状态门控：未发车 / 姿态保护停机时不输出，下次发车从当前高度起算。 */
    {
        flightSafetySnapshotStruct safety;
        modeFlightGetSnapshot(&safety);
        if (!holdControlEnabled || safety.state != SAFETY_STATE_CLOSED_LOOP)
        {
            altitudeContext.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;
            altitudeContext.failsafeRequestDisarm = 0u;
            altitudeContext.faultAgeMs = 0u;
            clearRuntimeOutput();
            return;
        }
    }

    /* 冻结期（无新鲜健康帧）：保持上一拍 altitudeOffsetPct，速度+高度均沿用 last-valid，
     * 不推进 PID（积分天然冻结），避免油门偏移骤降致高度剧变。 */
    if (!fresh)
    {
        uint32_t dtMs;
        float lowerOffset;
        if (altitudeTofIsHealthy() != 0u) return;
        if (altitudeContext.failsafeStage == ALTITUDE_FAILSAFE_NORMAL)
        {
            altitudeContext.failsafeStage = ALTITUDE_FAILSAFE_HOLD;
            altitudeContext.faultStartMs = nowMs;
            altitudeContext.failsafeLastMs = nowMs;
        }
        {
            uint32_t age = (uint32_t)(nowMs - altitudeContext.faultStartMs);
            altitudeContext.faultAgeMs = (age > 0xFFFFu) ? 0xFFFFu : (uint16_t)age;
        }
        if ((altitudeContext.failsafeStage == ALTITUDE_FAILSAFE_HOLD) &&
            ((uint32_t)(nowMs - altitudeContext.faultStartMs) >= ALTITUDE_FAILSAFE_HOLD_MS))
        {
            altitudeContext.failsafeStage = ALTITUDE_FAILSAFE_RAMP;
            altitudeContext.failsafeLastMs = nowMs;
        }
        if (altitudeContext.failsafeStage != ALTITUDE_FAILSAFE_RAMP) return;

        dtMs = (uint32_t)(nowMs - altitudeContext.failsafeLastMs);
        if (dtMs > ALTITUDE_FAILSAFE_MAX_STEP_MS) dtMs = ALTITUDE_FAILSAFE_MAX_STEP_MS;
        altitudeContext.failsafeLastMs = nowMs;
        lowerOffset = altitudeConfig.throttleMinPct - altitudeConfig.baseThrottlePct;
        altitudeHold.outputPct -= ALTITUDE_FAILSAFE_RAMP_PCT_PER_S * ((float)dtMs / 1000.0f);
        if (altitudeHold.outputPct <= lowerOffset)
        {
            altitudeHold.outputPct = lowerOffset;
            altitudeContext.failsafeRequestDisarm = 1u;
        }
        pidFlightControllerSetAltitudeOffset(altitudeHold.outputPct);
        return;
    }

    if (altitudeContext.failsafeStage != ALTITUDE_FAILSAFE_NORMAL)
    {
        altitudeContext.failsafeStage = ALTITUDE_FAILSAFE_NORMAL;
        altitudeContext.failsafeRequestDisarm = 0u;
        altitudeContext.faultAgeMs = 0u;
        resetPids(heightMm);
        wasInClosedLoop = 1u;
        outerDivCount = 0u;
    }

    if (!wasInClosedLoop)
    {
        resetPids(currentTarget);
        wasInClosedLoop = 1u;
        outerDivCount = 0u;
    }

    /* 外环分频：每 ALTITUDE_HOLD_OUTER_DIV 拍跑一次位置环。 */
    outerDivCount++;
    if (outerDivCount >= ALTITUDE_HOLD_OUTER_DIV)
    {
        outerDivCount = 0u;
        altPosPid.expectedValue = currentTarget;
        pidProcess(&altPosPid, heightMm);
        velTarget = clampf(altPosPid.controlValue,
            -altitudeConfig.velCmdLimit, altitudeConfig.velCmdLimit);
    }

    /* 内环每拍 */
    altVelPid.expectedValue = velTarget;
    pidProcess(&altVelPid, velFiltered);
    altitudeHold.outputPct = clampf(altVelPid.controlValue + altitudeConfig.velFeedforward * velTarget,
        -altitudeConfig.offsetLimitPct, altitudeConfig.offsetLimitPct);

    pidFlightControllerSetAltitudeOffset(altitudeHold.outputPct);
}

uint8_t altitudeHoldIsHealthy(void)
{
    return altitudeTofIsHealthy();
}

void altitudeHoldGetSnapshot(altitudeHoldSnapshotStruct *out)
{
    uint32_t primask;
    if (out == 0) return;
    primask = __get_PRIMASK();
    __disable_irq();
    out->seq = altitudeHold.seq;
    out->distanceMm = altitudeHold.distanceMm;
    out->outputPct = altitudeHold.outputPct;
    out->controlEnabled = holdControlEnabled;
    out->healthy = altitudeTofIsHealthy();
    out->failsafeStage = altitudeContext.failsafeStage;
    out->requestDisarm = altitudeContext.failsafeRequestDisarm;
    out->faultAgeMs = altitudeContext.faultAgeMs;
    __set_PRIMASK(primask);
}

/* 外部目标覆盖：自动起飞时序每拍喂目标，替代直接读 flightParams.altTargetMm。
 * 与 altitudeHoldUpdate 同在前台上下文（无 ISR 竞争）；只写 currentTarget，
 * 由 update 的位置外环分支(line: altPosPid.expectedValue = currentTarget)采用。 */
void altitudeHoldSetTargetMm(float targetMm)
{
    currentTarget = targetMm;
}

void altitudeHoldSetControlEnabled(uint8_t enabled)
{
    holdControlEnabled = enabled ? 1u : 0u;
    if (!holdControlEnabled)
    {
        clearRuntimeOutput();
    }
}

/* 参数热重载：用 flightParams 最新值重置定高 PID/目标高度，并级联刷新 facade 滤波参数。
 * 仅在非 CLOSED_LOOP 态由前台调用（与 pidFlightControllerApplyParams 同时），
 * 保证菜单改 Target mm / 定高增益 后，下一次发车按新目标与新增益飞行。 */
void altitudeHoldApplyParams(void)
{
    loadConfig();
    resetPids(altitudeConfig.targetMm);
    altitudeTofApplyParams();
    holdControlEnabled = 1u;
    clearRuntimeOutput();
}
