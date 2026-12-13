#include "modeFlight.h"

#include "IMU.h"
#include "pidFlightController.h"
#include "altitudeHold.h"
#include "flightParams.h"
#include "commonDef.h"
#include "zf_common_interrupt.h"

/*
 * core0 定高飞控安全状态机
 *   cm_7_0 不拥有 IPS114，LCD 显示由 cm_7_1 经共享内存完成，本文件不含任何 ips114_*。
 */

typedef struct
{
    float pitchMin;
    float pitchMax;
    float rollMin;
    float rollMax;
    float gyroMax;
} modeFlightConfigStruct;

typedef struct
{
    volatile safetyStateEnum safetyState;
    volatile uint8_t launchPending;
    volatile uint8_t disarmPending;
    volatile uint8_t protectionPending;
    volatile uint32_t seq;
    volatile uint32_t transitionSeq;
    volatile uint32_t launchAcceptedSeq;
    volatile uint32_t disarmAcceptedSeq;
    volatile uint32_t protectAcceptedSeq;
    volatile uint8_t lastPostureSafe;
    volatile uint8_t lastTofHealthy;
    volatile uint8_t configUpdateActive;
    modeFlightConfigStruct config;
} flightSafetyContextStruct;

static flightSafetyContextStruct safetyContext = {
    .safetyState = SAFETY_STATE_DISARMED
};

#define flightSafetyState       safetyContext.safetyState
#define launchRequestPending    safetyContext.launchPending
#define disarmRequestPending    safetyContext.disarmPending
#define protectionRequestPending safetyContext.protectionPending
#define flightSafetySeq         safetyContext.seq
#define flightTransitionSeq     safetyContext.transitionSeq
#define flightLaunchAcceptedSeq  safetyContext.launchAcceptedSeq
#define flightDisarmAcceptedSeq  safetyContext.disarmAcceptedSeq
#define flightProtectAcceptedSeq safetyContext.protectAcceptedSeq
#define lastPostureSafe         safetyContext.lastPostureSafe
#define lastTofHealthy          safetyContext.lastTofHealthy
#define modeConfig              safetyContext.config

static inline uint8_t postureSafeCheck(const imuSnapshotStruct* imu)
{
    float physicalPitch = imu->physicalPitch;
    float physicalRoll = imu->physicalRoll;
    if (!imu->valid) return 0u;
    if ((floatIsFinite(physicalPitch) == 0u) || (floatIsFinite(physicalRoll) == 0u) ||
        (floatIsFinite(modeConfig.pitchMin) == 0u) ||
        (floatIsFinite(modeConfig.pitchMax) == 0u) ||
        (floatIsFinite(modeConfig.rollMin) == 0u) ||
        (floatIsFinite(modeConfig.rollMax) == 0u) ||
        (floatIsFinite(modeConfig.gyroMax) == 0u)) return 0u;
    if (physicalPitch < modeConfig.pitchMin || physicalPitch > modeConfig.pitchMax ||
        physicalRoll < modeConfig.rollMin || physicalRoll > modeConfig.rollMax)
    {
        return 0u;
    }

    float gx = imu->gyroPitchRaw;
    float gy = imu->gyroRollRaw;
    float gz = imu->gyroYawRaw;
    float gyroMax = modeConfig.gyroMax;
    if ((floatIsFinite(gx) == 0u) || (floatIsFinite(gy) == 0u) ||
        (floatIsFinite(gz) == 0u)) return 0u;
    if (gx > gyroMax || gx < -gyroMax ||
        gy > gyroMax || gy < -gyroMax ||
        gz > gyroMax || gz < -gyroMax)
    {
        return 0u;
    }

    return 1u;
}
void modeFlightRequestLaunch(void)
{
    launchRequestPending = 1u;
}

void modeFlightRequestDisarm(void)
{
    disarmRequestPending = 1u;
}

void modeFlightRequestProtection(void)
{
    protectionRequestPending = 1u;
}

uint8_t modeFlightTryBeginConfigUpdate(void)
{
    uint8_t accepted = 0u;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((flightSafetyState != SAFETY_STATE_CLOSED_LOOP) && !safetyContext.configUpdateActive)
    {
        safetyContext.configUpdateActive = 1u;
        accepted = 1u;
    }
    __set_PRIMASK(primask);
    return accepted;
}

void modeFlightEndConfigUpdate(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    safetyContext.configUpdateActive = 0u;
    __set_PRIMASK(primask);
}

void modeFlightApplyParams(void)
{
    flightParamsStruct params;
    modeFlightConfigStruct next;
    uint32_t primask;
    flightParamsGetActive(&params);
    next.pitchMin = params.postureSafePitchMinRad;
    next.pitchMax = params.postureSafePitchMaxRad;
    next.rollMin = params.postureSafeRollMinRad;
    next.rollMax = params.postureSafeRollMaxRad;
    next.gyroMax = params.postureSafeGyroMaxRadS;
    primask = __get_PRIMASK();
    __disable_irq();
    modeConfig = next;
    __set_PRIMASK(primask);
}

void modeFlightSafetyTick(void)
{
    imuSnapshotStruct imu;
    uint8_t launchRequested = 0u;
    uint8_t disarmRequested = disarmRequestPending;
    uint8_t safe;
    if (!safetyContext.configUpdateActive)
    {
        launchRequested = launchRequestPending;
        launchRequestPending = 0u;
    }
    disarmRequestPending = 0u;
    IMUGetSnapshot(&imu);
    safe = postureSafeCheck(&imu);
    /* 发车额外条件：ToF 健康。ToF 链路/测距/突变保护异常时禁止起飞，
     * 避免仅靠基准油门 + 姿态环进入无可靠高度反馈的飞行状态。 */
    uint8_t canLaunch = (uint8_t) (safe && altitudeHoldIsHealthy());
    lastPostureSafe = safe;
    lastTofHealthy = altitudeHoldIsHealthy();
    flightSafetySeq++;

    if (protectionRequestPending)
    {
        protectionRequestPending = 0u;
        if (flightSafetyState != SAFETY_STATE_PROTECTED)
        {
            pidFlightControllerStop();
            flightSafetyState = SAFETY_STATE_PROTECTED;
            flightTransitionSeq++;
            flightProtectAcceptedSeq++;
        }
        else pidFlightControllerStop();
        return;
    }

    /* 回待机/断联缓降落地请求（core0Loop disarm 标志）：优先于发车处理。
     * 仅闭环态接受（回待机或缓降只在 CLOSED_LOOP 触发，请求回 DISARMED，支持随后重新发车）。
     * pidFlightControllerStop 停机 + 清 PID/输出/电机（同姿态保护停机路径）；置 DISARMED；
     * 中止起飞时序回 IDLE（避免残留时序在下次发车前误编排）。本拍 disarm 后不再处理发车。 */
    if (disarmRequested && flightSafetyState == SAFETY_STATE_CLOSED_LOOP)
    {
        pidFlightControllerStop();
        flightSafetyState = SAFETY_STATE_DISARMED;
        flightTransitionSeq++;
        flightDisarmAcceptedSeq++;
        return;
    }

    switch (flightSafetyState)
    {
        case SAFETY_STATE_DISARMED:
            /* 上电不自动起控；收到发车指令且姿态安全 + ToF 健康才进闭环 */
            if (launchRequested && canLaunch)
            {
                pidFlightControllerInit();
                flightSafetyState = SAFETY_STATE_CLOSED_LOOP;
                pidFlightControllerSetEnabled(1u);
                flightTransitionSeq++;
                flightLaunchAcceptedSeq++;
            }
            break;

        case SAFETY_STATE_CLOSED_LOOP:
            if (!safe)
            {
                pidFlightControllerStop();
                flightSafetyState = SAFETY_STATE_PROTECTED;
                flightTransitionSeq++;
                flightProtectAcceptedSeq++;
            }
            break;

        case SAFETY_STATE_PROTECTED:
            /* 扶正后再次发车重新 init 闭环起飞（支持多次发车）。 */
            if (launchRequested && canLaunch)
            {
                pidFlightControllerInit();
                flightSafetyState = SAFETY_STATE_CLOSED_LOOP;
                pidFlightControllerSetEnabled(1u);
                flightTransitionSeq++;
                flightLaunchAcceptedSeq++;
            }
            break;

        default:
            break;
    }
}

void modeFlightGetSnapshot(flightSafetySnapshotStruct *out)
{
    uint32_t primask;
    if (out == 0) return;
    primask = __get_PRIMASK();
    __disable_irq();
    out->seq = flightSafetySeq;
    out->transitionSeq = flightTransitionSeq;
    out->launchAcceptedSeq = flightLaunchAcceptedSeq;
    out->disarmAcceptedSeq = flightDisarmAcceptedSeq;
    out->protectAcceptedSeq = flightProtectAcceptedSeq;
    out->state = flightSafetyState;
    out->postureSafe = lastPostureSafe;
    out->tofHealthy = lastTofHealthy;
    out->valid = 1u;
    out->configUpdateActive = safetyContext.configUpdateActive;
    __set_PRIMASK(primask);
}
