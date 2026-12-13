#ifndef _VISION_PARAMS_H_
#define _VISION_PARAMS_H_

#include <stdint.h>

/*
 * visionParams - core1 cm_7_1 视觉参数运行时模型 + flash 持久化
 *
 * 把原本编译期 #define 的 DetectMode / BinaryCC / Legacy Canny / beacon / track 参数集中为运行时可调结构，提供:
 *   - 默认值加载(visionParamsLoadDefaults, 取自 configBeacon*.h 的 #define)
 *   - 热重载到检测器/相机(visionParamsApply: imageSetDetectMode + beaconCcSetConfig + cannySetThreshold + beaconTrackSetParams + imageSetExposure)
 *   - 保存 core1 规划运行时参数，含三来源动态中心/外参/增益/极性/边界/fresh门/观察超时与共享限幅/slew/TD整形参数
 *   - flash 持久化(load/save/erase, magic+version+CRC, 失败回退默认), 照搬 core0 menuModel 方案
 *   - 恢复默认(visionParamsRestoreDefaults: 载默认→应用→擦盘, 擦盘后视觉立即按默认运行)
 *
 * 全部前台调用(cm_7_1 whileProcess / 菜单), 非 ISR, 无 volatile 需求。
 * 远程菜单(core0 透传)与本地开机加载都经本模块改参→apply 生效。
 *
 * 字段名 cannyLow/cannyHigh 为兼容旧 flash 前缀；当前语义是 BinaryCC low/high。
 * Legacy Canny 使用 legacyCannyLow/legacyCannyHigh。
 */

typedef struct
{
    /* v48：按字段宽度分组；更早版本不兼容并恢复当前默认值。 */

    /* uint32_t fields */
    uint32_t sharedConfigRevision;
    uint32_t sharedConfigHash;

    /* float fields */
    float    beaconEccMax;
    float    trackMaxAssocDist;
    float    trackSizeRatioMax;
    float    trackPositionAlpha;
    float    trackSizeAlpha;
    float    planningKpVx;
    float    planningKpVy;
    float    core3PlanningKpVx;
    float    core3PlanningKpVy;
    float    core3PlanningKpWz;
    float    planningVxMax;
    float    planningVyMax;
    float    planningWzMax;
    float    planningDeadzoneEnterPx;
    float    planningDeadzoneExitPx;
    float    planningCore0PoseMinConfidence;
    float    c1Core0PoseOffsetX;
    float    c1Core0PoseOffsetY;
    float    planningCore0PoseHeadingOffsetRad;
    float    planningTdRvx;
    float    planningTdRvy;
    float    planningTdRwz;
    float    planningTdN;
    float    trackAreaVelAlpha;
    float    trackAssocScoreMax;
    float    trackAssocAreaWeight;
    float    trackAssocAreaVelWeight;
    float    beaconFillMin;
    float    beaconHuMax;
    float    planningVxMin;
    float    planningVyMin;
    float    planningWzMin;
    float    planningSearchWz;
    float    core3CenterX;
    float    core3CenterY;
    float    core3Scale;
    float    core3MountYawRad;
    float    core3Core0PoseOffsetX;
    float    core3Core0PoseOffsetY;
    float    planningFirstBeaconForwardSpeed;
    float    core4PlanningKpVx;
    float    core4PlanningKpVy;
    float    core4PlanningKpWz;
    float    core4CenterX;
    float    core4CenterY;
    float    core4Scale;
    float    core4MountYawRad;
    float    core4Core0PoseOffsetX;
    float    core4Core0PoseOffsetY;
    float    planningVxSlewPerS;
    float    planningVySlewPerS;
    float    planningWzSlewPerS;

    /* uint16_t fields */
    uint16_t cannyLow;
    uint16_t cannyHigh;
    uint16_t exposure;
    uint16_t beaconSizeMin;
    uint16_t beaconSizeMax;
    uint16_t beaconMaxEndpoints;
    uint16_t trackConfirmHits;
    uint16_t trackDropMisses;
    uint16_t trackCoastMisses;
    uint16_t planningEdgePredictionHoldMs;
    uint16_t poseHoldMs;
    uint16_t planningPlanTimeoutMs;
    uint16_t beaconHuAreaMin;
    uint16_t legacyCannyLow;
    uint16_t legacyCannyHigh;
    uint16_t planningSearchTimeoutMs;
    uint16_t core3ObservationTimeoutMs;
    uint16_t planningPostTakeoffDelayMs;
    uint16_t c1FreshGateMs;
    uint16_t c3FreshGateMs;
    uint16_t c4FreshGateMs;
    uint16_t c4ObservationTimeoutMs;

    /* uint8_t fields */
    uint8_t  beaconBrightnessMin;
    uint8_t  c1EdgeBandLeft;
    uint8_t  c1EdgeBandRight;
    uint8_t  c1EdgeBandTop;
    uint8_t  c1EdgeBandBottom;
    uint8_t  observerEdgeBandLeft;
    uint8_t  observerEdgeBandRight;
    uint8_t  observerEdgeBandTop;
    uint8_t  observerEdgeBandBottom;
    uint8_t  planningDispatchEnable;
    uint8_t  planningSearchEnable;
    uint8_t  planningTdVxEnable;
    uint8_t  planningTdVyEnable;
    uint8_t  planningTdWzEnable;
    uint8_t  detectMode;
    uint8_t  maxBeacons;
    uint8_t  core3MirrorX;
    uint8_t  c1BorderEnterLeft;
    uint8_t  c1BorderEnterRight;
    uint8_t  c1BorderEnterTop;
    uint8_t  c1BorderEnterBottom;
    uint8_t  c1BorderExitLeft;
    uint8_t  c1BorderExitRight;
    uint8_t  c1BorderExitTop;
    uint8_t  c1BorderExitBottom;
    uint8_t  observerBorderEnterLeft;
    uint8_t  observerBorderEnterRight;
    uint8_t  observerBorderEnterTop;
    uint8_t  observerBorderEnterBottom;
    uint8_t  observerBorderExitLeft;
    uint8_t  observerBorderExitRight;
    uint8_t  observerBorderExitTop;
    uint8_t  observerBorderExitBottom;
    uint8_t  planningFirstBeaconForwardEnable;
    uint8_t  c4EdgeBandLeft;
    uint8_t  c4EdgeBandRight;
    uint8_t  c4EdgeBandTop;
    uint8_t  c4EdgeBandBottom;
    uint8_t  core4MirrorX;
    uint8_t  c4BorderEnterLeft;
    uint8_t  c4BorderEnterRight;
    uint8_t  c4BorderEnterTop;
    uint8_t  c4BorderEnterBottom;
    uint8_t  c4BorderExitLeft;
    uint8_t  c4BorderExitRight;
    uint8_t  c4BorderExitTop;
    uint8_t  c4BorderExitBottom;

    /* int8_t fields */
    int8_t   planningCore0PoseHeadingSign;
    int8_t   planningVxSign;
    int8_t   planningVySign;
    int8_t   planningWzSign;
    int8_t   core3ErrorFwdSign;
    int8_t   core3ErrorRightSign;
    int8_t   core3PlanningVxSign;
    int8_t   core3PlanningVySign;
    int8_t   core3PlanningWzSign;
    int8_t   core4ErrorFwdSign;
    int8_t   core4ErrorRightSign;
    int8_t   core4PlanningVxSign;
    int8_t   core4PlanningVySign;
    int8_t   core4PlanningWzSign;
} visionParamsStruct;

/* 活动参数由 visionParams.c 私有仓库独占；调用方按值取快照或一次提交候选 DTO。 */
void visionParamsGetActive(visionParamsStruct *out);
uint32_t visionParamsGetRevision(void);
uint8_t visionParamsCommit(const visionParamsStruct *candidate);
uint8_t visionParamsUpdateSharedIdentity(uint32_t revision, uint32_t hash);

/* 用 configBeacon*.h 的 #define 默认值填充 visionParams(不应用到检测器)。 */
void visionParamsLoadDefaults(void);

/* 把私有活动参数热重载到检测模式 / BinaryCC / Legacy Canny / track 检测器。 */
void visionParamsApply(void);

/* 开机加载: flash 校验通过则载入并 apply; 失败回退默认并 apply。须先 flash_init()。 */
void visionParamsLoad(void);

/* 保存当前 visionParams 到 flash(magic+version+CRC)。仅菜单保存边沿调用，稀疏写防损耗。 */
void visionParamsSave(void);

/* 恢复默认: 载默认→apply(立即按默认运行)→擦 flash。绝不只擦盘留旧值。 */
void visionParamsRestoreDefaults(void);

typedef enum
{
    VISION_PARAMS_SLOT_OK = 0,
    VISION_PARAMS_SLOT_ERROR
} visionParamsSlotStatus;

typedef struct
{
    uint8_t slot;
    uint8_t valid;
    uint8_t active;
    uint8_t bank;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} visionParamsSlotMeta;

typedef struct
{
    uint32_t transactionId;
    uint8_t slot;
    uint8_t valid;
    uint8_t activationOnly;
    uint8_t active;
} visionParamsPendingInfo;

typedef struct
{
    uint8_t valid;
    uint8_t bank;
    uint8_t pending;
    uint8_t sourceSlot;
    uint8_t diagnosticFlags;
    uint8_t reserved[3];
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} visionParamsRuntimeMeta;

#define VISION_PARAMS_RUNTIME_DIAGNOSTIC_DEFAULTS_REWRITTEN (0x01u)

#define VISION_PARAMS_LIBRARY_EMPTY   (0u)
#define VISION_PARAMS_LIBRARY_VALID   (1u)
#define VISION_PARAMS_LIBRARY_INVALID (2u)
typedef struct
{
    uint8_t state;
    uint8_t bank;
    uint16_t reserved;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} visionParamsLibraryMeta;

uint8_t visionParamsGetActiveSlot(void);
visionParamsSlotStatus visionParamsReadSlot(uint8_t slot,
    visionParamsStruct *params, visionParamsSlotMeta *meta);
visionParamsSlotStatus visionParamsInspectSlot(uint8_t slot,
    visionParamsLibraryMeta *meta);
visionParamsSlotStatus visionParamsPrepareSlot(uint8_t slot,
    const visionParamsStruct *params, uint32_t transactionId);
visionParamsSlotStatus visionParamsCommitPreparedSlot(uint8_t slot,
    uint32_t transactionId, uint8_t activate);
visionParamsSlotStatus visionParamsAbortPreparedSlot(uint32_t transactionId);
visionParamsSlotStatus visionParamsFinishPreparedSlot(uint32_t transactionId);
visionParamsSlotStatus visionParamsSaveSlot(uint8_t slot,
    const visionParamsStruct *params, uint32_t transactionId);
visionParamsSlotStatus visionParamsActivateSlot(uint8_t slot);
visionParamsSlotStatus visionParamsActivatePreparedSlot(uint8_t slot,
    uint32_t transactionId);
visionParamsSlotStatus visionParamsActivateSlotPending(uint8_t slot);
visionParamsSlotStatus visionParamsAbortPendingActivation(void);
visionParamsSlotStatus visionParamsFinishPendingActivation(void);
visionParamsSlotStatus visionParamsGetPending(visionParamsPendingInfo *pending);
visionParamsSlotStatus visionParamsRestoreActiveSlotDefaults(void);
visionParamsSlotStatus visionParamsReadRuntime(visionParamsStruct *params,
    visionParamsRuntimeMeta *meta);
visionParamsSlotStatus visionParamsGetRuntimeMeta(
    visionParamsRuntimeMeta *meta);
visionParamsSlotStatus visionParamsSaveRuntime(
    const visionParamsStruct *params);
visionParamsSlotStatus visionParamsPrepareRuntime(
    const visionParamsStruct *params, uint32_t transactionId,
    uint8_t sourceSlot);
visionParamsSlotStatus visionParamsPrepareRuntimeFromSlot(uint8_t slot,
    uint32_t transactionId);
visionParamsSlotStatus visionParamsApplyPreparedRuntime(
    uint32_t transactionId);
visionParamsSlotStatus visionParamsCommitRuntime(uint32_t transactionId);

#endif /* _VISION_PARAMS_H_ */
