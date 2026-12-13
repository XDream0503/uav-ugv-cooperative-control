#include "altitudeTof.h"

#include <math.h>

#include "boardConfig.h" /* ALT_TOF_SENSOR_SELECT 等编译期选择器 */
#include "configAltitudeTof.h"
#include "flightParams.h"
#include "lowPassFilter.h"
#include "IMU.h"

#if ALT_TOF_SENSOR_SELECT == ALT_TOF_SENSOR_VL53L1X
#include "tofL1x.h"
#elif ALT_TOF_SENSOR_SELECT == ALT_TOF_SENSOR_VL53L8CX
#include "tofL8cx.h"
#else
#error "Unsupported ALT_TOF_SENSOR_SELECT"
#endif

/* 两款驱动统一暴露的契约：取帧 + 采样周期。init 时绑定其一，业务路径全走指针。
 * vtable 随 ALT_TOF_SENSOR_SELECT 编译期只定义被选芯片一套（未选芯片头未 include、
 * 函数未声明，不能无条件取地址）。 */
typedef struct
{
    uint8_t (*init)(void);
    uint8_t (*poll)(uint16_t *distanceMm, uint8_t *valid);
    float (*samplePeriodS)(void);
} tofChipOps;

#if ALT_TOF_SENSOR_SELECT == ALT_TOF_SENSOR_VL53L1X
static const tofChipOps opsSelected = {tofL1xInit, tofL1xPoll, tofL1xSamplePeriodS};
#else
static const tofChipOps opsSelected = {tofL8cxInit, tofL8cxPoll, tofL8cxSamplePeriodS};
#endif

typedef enum
{
    TOF_PROTECT_NORMAL = 0,
    TOF_PROTECT_SUSPENDED
} tofProtectStateEnum;

typedef struct
{
    float frozenHeightMm;       /* 访问器输出的高度（last-valid，冻结期保持） */
    float frozenVelMmS;         /* 访问器输出的速度低通（last-valid，冻结期保持） */
    float lastAcceptedHeightMm; /* 门控基线：上一可信高度 */
    float lastDiffHeightMm;     /* 速度差分基准 */
    LowPassFilterData velLpf;

    uint8_t hasAccepted;      /* 是否已有有效基线 */
    uint8_t hasDiffBaseline;  /* 速度差分基准是否就绪 */
    uint8_t resetVelBaseline; /* 恢复首帧标志：不跨冻结期做差分 */
    uint8_t linkAlive;        /* 链路活（init 成功 + 看门狗未超时） */
    uint8_t rangeHealthy;     /* 最近一次测距可信 */
    uint8_t freshHealthy;     /* 本拍是否产出新鲜健康帧 */
    tofProtectStateEnum protectState;

    float invalidAccumMs;          /* 无效累计，达 altTimeoutMs 后丢弃基线 */
    float sampleElapsedS;          /* 节流/丢帧合并后的真实帧间隔累计 */
    volatile uint16_t silentMs;    /* 距上次出测量的毫秒数（ISR 累加），超时判链路死 */
    volatile uint16_t pollAccumMs; /* 轮询节流计时（ISR 累加，update 消费） */
} tofStateStruct;

static const tofChipOps *ops;
static tofStateStruct tof;

typedef struct
{
    float maxSpeedMmS;
    float timeoutMs;
    float minMm;
    float maxMm;
    float velAlpha;
} altitudeTofConfigStruct;

static altitudeTofConfigStruct tofConfig;

static void loadConfig(void)
{
    flightParamsStruct params;
    flightParamsGetActive(&params);
    tofConfig.maxSpeedMmS = params.altTofMaxSpeedMmS;
    tofConfig.timeoutMs = params.altTimeoutMs;
    tofConfig.minMm = params.altDistMinMm;
    tofConfig.maxMm = params.altDistMaxMm;
    tofConfig.velAlpha = params.altVelLpfAlpha;
}

static void resetState(void)
{
    tof.frozenHeightMm = 0.0f;
    tof.frozenVelMmS = 0.0f;
    tof.lastAcceptedHeightMm = 0.0f;
    tof.lastDiffHeightMm = 0.0f;
    tof.hasAccepted = 0u;
    tof.hasDiffBaseline = 0u;
    tof.resetVelBaseline = 1u;
    tof.linkAlive = 0u;
    tof.rangeHealthy = 0u;
    tof.freshHealthy = 0u;
    tof.protectState = TOF_PROTECT_NORMAL;
    tof.invalidAccumMs = 0.0f;
    tof.sampleElapsedS = 0.0f;
    tof.silentMs = 0u;
    tof.pollAccumMs = ALT_TOF_POLL_PERIOD_MS; /* 允许上电后首个 update 立即轮询一次 */
    lowPassFilterInit(&tof.velLpf, tofConfig.velAlpha);
}

/* 姿态补偿：斜距 → 垂直高度 height = slant × cos(pitch) × cos(roll)。
 * 合成倾角 cos 低于阈值（激光易打斜侧、投影失真放大）则判无效。 */
static float compensateTilt(uint16_t slantMm, uint8_t *valid)
{
    imuSnapshotStruct imu;
    float tiltCos;
    IMUGetSnapshot(&imu);
    tiltCos = cosf(imu.physicalPitch) * cosf(imu.physicalRoll);
    if (tiltCos < ALT_TOF_MIN_TILT_COS)
    {
        *valid = 0u;
        return 0.0f;
    }
    *valid = 1u;
    return (float) slantMm * tiltCos;
}

/* 时间域创新门控（L1X/L8CX 共用）：单帧相对上一可信高度变化超过
 * 物理最大垂直速度 × 实测帧间隔 即判离群丢弃。离群帧一律拒绝(返回 0)、不再聚簇重建基线
 * （旧「连续 N 帧聚簇即采纳」会让 L8CX 野值簇被当新基线产生突发高度骤变，已彻底剔除）。
 * 持续离群由 altitudeTofUpdate 累加 invalidAccumMs，达 altTimeoutMs 后丢弃基线从头确认
 * （纯超时兜底，防真实大高度变化永久锁死）。返回 1=接受，0=丢弃。 */
static uint8_t temporalGate(float heightMm, float dtS)
{
    float maxStep;
    float diff;

    if (!tof.hasAccepted)
    {
        tof.protectState = TOF_PROTECT_NORMAL;
        tof.resetVelBaseline = 1u;
        return 1u;
    }

    maxStep = tofConfig.maxSpeedMmS * dtS;
    if (maxStep < (float) ALT_TOF_MIN_STEP_MM)
    {
        maxStep = (float) ALT_TOF_MIN_STEP_MM;
    }

    diff = fabsf(heightMm - tof.lastAcceptedHeightMm);
    if (diff <= maxStep)
    {
        tof.protectState = TOF_PROTECT_NORMAL;
        return 1u;
    }

    /* 离群帧：直接拒绝冻结，不重建基线；持续离群靠 update 累加 invalidAccumMs 超时兜底。 */
    tof.protectState = TOF_PROTECT_SUSPENDED;
    return 0u;
}

/* 接受有效帧：差分 + 低通求速度，更新冻结值与门控基线。
 * 恢复首帧（resetVelBaseline）不跨冻结期做差分，速度低通锚定到上一有效值。 */
static void acceptFrame(float heightMm, float dtS)
{
    if (tof.resetVelBaseline || !tof.hasDiffBaseline || dtS <= 0.0f)
    {
        tof.hasDiffBaseline = 1u;
        tof.resetVelBaseline = 0u;
        lowPassFilterReset(&tof.velLpf, tof.frozenVelMmS);
    }
    else
    {
        lowPassFilter(&tof.velLpf, (heightMm - tof.lastDiffHeightMm) / dtS);
    }

    tof.lastAcceptedHeightMm = heightMm;
    tof.lastDiffHeightMm = heightMm;
    tof.frozenHeightMm = heightMm;
    tof.frozenVelMmS = tof.velLpf.filteredValue;
    tof.hasAccepted = 1u;
    tof.rangeHealthy = 1u;
    tof.freshHealthy = 1u;
}

/* 无效帧：清测距健康态、冻结高度+速度（frozen* 不动），并标记恢复首帧重建速度基线、
 * 清本次累计时基——保证恢复帧不跨冻结 gap 做速度差分（决策 A：避免恢复速度尖峰）。
 * 累计达 altTimeoutMs 则进一步丢弃门控基线，使门控从头确认。 */
static void handleInvalid(float dtS)
{
    tof.rangeHealthy = 0u;
    tof.freshHealthy = 0u;
    tof.resetVelBaseline = 1u;
    tof.sampleElapsedS = 0.0f;
    tof.invalidAccumMs += dtS * 1000.0f;

    if (tof.invalidAccumMs >= tofConfig.timeoutMs)
    {
        tof.hasAccepted = 0u;
        tof.hasDiffBaseline = 0u;
        tof.protectState = TOF_PROTECT_NORMAL;
        tof.invalidAccumMs = 0.0f;
    }
}

uint8_t altitudeTofInit(void)
{
    ops = &opsSelected;
    loadConfig();
    resetState();
    tof.linkAlive = ops->init();
    return tof.linkAlive;
}

void altitudeTofTickMs(void)
{
    /* 轮询节流计时无条件累加（即使链路失活也要继续，否则节流后无法恢复轮询） */
    if (tof.pollAccumMs < 0xFFFFu) tof.pollAccumMs++;

    if (!tof.linkAlive && !tof.rangeHealthy) return; /* 已失效，无需再累计 */
    if (tof.silentMs < ALT_TOF_HEALTH_TIMEOUT_MS)
    {
        tof.silentMs++;
        if (tof.silentMs >= ALT_TOF_HEALTH_TIMEOUT_MS)
        {
            /* 链路失活：清健康态，冻结高度+速度（frozen* 不动），拒绝发车。
             * 标记恢复首帧重建速度基线，与 invalid 恢复路径一致（防 dead recovery 速度尖峰）。 */
            tof.linkAlive = 0u;
            tof.rangeHealthy = 0u;
            tof.freshHealthy = 0u;
            tof.resetVelBaseline = 1u;
        }
    }
}

void altitudeTofUpdate(void)
{
    uint16_t slantMm = 0u;
    uint8_t rawValid = 0u;
    uint8_t tiltValid = 0u;
    float heightMm;
    float dtS;

    tof.freshHealthy = 0u;

    /* 软件 IIC 轮询节流：每 ALT_TOF_POLL_PERIOD_MS 才放行一次取帧。 */
    if (tof.pollAccumMs < ALT_TOF_POLL_PERIOD_MS) return;
    tof.pollAccumMs = 0u;

    if (ops == 0 || !ops->poll(&slantMm, &rawValid)) return;

    tof.silentMs = 0u; /* 出测量即喂看门狗，与距离是否有效无关 */
    tof.linkAlive = 1u;
    dtS = ops->samplePeriodS();
    tof.sampleElapsedS += dtS;

    /* 姿态补偿在范围检查之前：量程判定针对真实垂直高度 */
    heightMm = compensateTilt(slantMm, &tiltValid);
    if (!rawValid || !tiltValid ||
        heightMm < tofConfig.minMm || heightMm > tofConfig.maxMm)
    {
        handleInvalid(dtS); /* 无效超时累计用单帧 dt（防累计值二次膨胀提前超时） */
        return;
    }

    if (!temporalGate(heightMm, tof.sampleElapsedS))
    {
        /* 离群拒绝期：冻结(frozen* 不动)，标记恢复首帧重建速度基线、清累计时基。
         * 纯超时兜底：累加 invalidAccumMs(单帧 dt)，持续离群达 altTimeoutMs 则丢弃基线，
         * 下一帧因 !hasAccepted 无条件接受真值，防真实大高度变化永久锁死。 */
        tof.rangeHealthy = 0u;
        tof.resetVelBaseline = 1u;
        tof.sampleElapsedS = 0.0f;
        tof.invalidAccumMs += dtS * 1000.0f;
        if (tof.invalidAccumMs >= tofConfig.timeoutMs)
        {
            tof.hasAccepted = 0u;
            tof.protectState = TOF_PROTECT_NORMAL;
            tof.invalidAccumMs = 0.0f;
        }
        return;
    }

    tof.invalidAccumMs = 0.0f;
    acceptFrame(heightMm, tof.sampleElapsedS);
    tof.sampleElapsedS = 0.0f;
}

uint8_t tofGetHeight(float *heightMm, float *velFiltered)
{
    if (heightMm != 0) *heightMm = tof.frozenHeightMm;
    if (velFiltered != 0) *velFiltered = tof.frozenVelMmS;
    return tof.freshHealthy;
}

uint8_t altitudeTofIsHealthy(void)
{
    return (uint8_t) (tof.linkAlive && tof.rangeHealthy &&
                      tof.protectState == TOF_PROTECT_NORMAL && tof.hasAccepted);
}

void altitudeTofApplyParams(void)
{
    loadConfig();
    lowPassFilterInit(&tof.velLpf, tofConfig.velAlpha);
    lowPassFilterReset(&tof.velLpf, tof.frozenVelMmS);
    tof.invalidAccumMs = 0.0f;
    tof.protectState = TOF_PROTECT_NORMAL;
    tof.resetVelBaseline = 1u;

    /* 用新距离上下限保守复核缓存高度：若参数把合法区间收窄到当前冻结高度之外，
     * 立即清健康态，避免 altitudeTofIsHealthy() 在下一帧 ToF 到来前继续返回 OK
     * （旧边界下接受的 frozenHeightMm 可能已越界）。下一帧 acceptFrame 会重新置位。 */
    if (tof.hasAccepted &&
        (tof.frozenHeightMm < tofConfig.minMm ||
            tof.frozenHeightMm > tofConfig.maxMm))
    {
        tof.rangeHealthy = 0u;
        tof.freshHealthy = 0u;
    }
}
