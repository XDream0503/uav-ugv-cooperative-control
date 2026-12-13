#ifndef _CHASSIS_PARAMS_H_
#define _CHASSIS_PARAMS_H_

#include <stdint.h>

/*
 * core2 底盘可调参数 RAM 镜像（仿 core0 flightParams）。
 *
 * 目的：菜单热重载 + flash 持久化的运行时参数载体。控制环从读编译期默认宏
 *       改为读本镜像；默认值仍以 configChassisPidDefaults.h / configChassisRemote.h
 *       宏为单一真相源（chassisParamsLoadDefaults 加载）。
 *
 * 安全只读项不进镜像、保持宏：MOTOR_*_OUTPUT_DIR(极性)、MOTOR_RUNAWAY_*(失控保护)、
 *   *_DIVIDER(时序)、*_LPF*(滤波)、LORA_LINK_TIMEOUT_MS、CHASSIS_*几何/编码器换算、
 *   CHASSIS_RS485_* 物理上限。
 *
 * 当前：本结构只作 DTO；活动副本由 chassisParams.c 私有仓库持有。菜单编辑 working copy，
 * runtime 提交后各 owner 缓存所需窄配置，ISR 不直接依赖仓库布局。
 */

/* PID 子参数（对齐 pidInit 入参语义） */
typedef struct
{
    float kp;
    float ki;
    float kd;
} chassisPidGainStruct;

typedef struct
{
    /* §B 速度环（四轮独立增益 + 共用积分钳位；位置式 + D 项 LPF） */
    chassisPidGainStruct speedFl;
    chassisPidGainStruct speedFr;
    chassisPidGainStruct speedBl;
    chassisPidGainStruct speedBr;
    float speedIntegralMax;   /* MOTOR_CONTROL_SPEED_PID_INTEGRAL_MAX */

    /* §C 电流环（四轮独立增益 + 共用积分钳位；增量式 integralMax=0） */
    chassisPidGainStruct currentFl;
    chassisPidGainStruct currentFr;
    chassisPidGainStruct currentBl;
    chassisPidGainStruct currentBr;
    float currentIntegralMax; /* MOTOR_CONTROL_CURRENT_PID_INTEGRAL_MAX（四轮共享） */

    /* §D 角速度（yaw）环（位置式） */
    chassisPidGainStruct yawRate;
    float yawRateIntegralMax; /* CHASSIS_YAW_RATE_INTEGRAL_MAX */
    float headingKp;          /* CHASSIS_HEADING_KP */
    float headingRateLimit;   /* CHASSIS_HEADING_RATE_LIMIT_RADPS */
    float yawRateOutputLimit; /* CHASSIS_YAW_RATE_OUTPUT_LIMIT */

    /* §F LoRa 映射（真实物理单位）：V Max 同时是摇杆满量程与 LoRa 模式线速度限幅 */
    float loraVMaxMps;        /* LORA_V_MAX_MPS */
    float loraWzMaxRadps;     /* LORA_WZ_MAX_RADPS */
    float loraStickDeadzone;  /* LORA_STICK_DEADZONE（float 影子，用时转 int 比较） */

    /* 导航（D-4 菜单接入消费侧后生效） */
    float navCorrectionKp;    /* NAV_CORRECTION_KP */
    float navCorrectionLimit; /* NAV_CORRECTION_LIMIT */
    float navErrorLimitPulses;/* NAV_ERROR_LIMIT_PULSES */

    /* ^ 定位灯条亮度(0~100 pct，WAIT/HOME 快调 + flash 持久化；用 lightStripSetBrightness 应用，
     * 默认 LIGHT_STRIP_DEFAULT_BRIGHTNESS。float 影子，应用时转 uint8_t） */
    float lightStripBrightness;

} chassisParamStruct;

/* 仓库生命周期：默认值 → Flash DTO 覆盖 → sanitize → 活动参数。 */
void chassisParamsInit(void);

/* 从 PID/remote 默认宏加载 DTO（单一真相源）。 */
void chassisParamsLoadDefaults(chassisParamStruct* p);

/* 钳位非法值（防菜单/flash 注入危险参数：增益负、积分钳位负、死区越界等）。安全相关。 */
void chassisParamsSanitize(chassisParamStruct* p);

/* 活动参数只按值复制；Commit 成功返回 1，并递增 revision。 */
void chassisParamsGetActive(chassisParamStruct* out);
uint32_t chassisParamsGetRevision(void);
uint8_t chassisParamsCommit(const chassisParamStruct* candidate);

/* ---- flash 持久化（仿 core0 menuModel，page 0，magic/version/payloadBytes/CRC32 四校验）---- */

/* 上电载入：先 chassisParamsLoadDefaults 填默认，再本函数从 flash 覆盖（校验通过 + GLOBAL_PARAM_PERSIST_ENABLE）。
 * 空白页/magic/version/长度/CRC 任一不符 → 保留默认值（降级安全）。载入后调 chassisParamsSanitize。
 * 必须在控制环 init 之前调用（chassisParams 先就绪）。 */
void chassisParamsFlashLoad(chassisParamStruct* params);

/* 保存当前镜像到 flash（菜单长按保存触发；GLOBAL_PARAM_PERSIST_ENABLE 关闭时空操作）。
 * 前台调用（含 flash erase/write 阻塞），绝不在 ISR。 */
void chassisParamsFlashSave(const chassisParamStruct* params);

/* 擦除 flash 持久化页（恢复出厂：下次上电用宏默认值） */
void chassisParamsFlashErase(void);

typedef enum
{
    CHASSIS_PARAMS_SLOT_OK = 0,
    CHASSIS_PARAMS_SLOT_ERROR
} chassisParamsSlotStatus;

typedef struct
{
    uint8_t slot;
    uint8_t valid;
    uint8_t active;
    uint8_t bank;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} chassisParamsSlotMeta;

typedef struct
{
    uint8_t valid;
    uint8_t bank;
    uint8_t pending;
    uint8_t sourceSlot;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
    uint8_t diagnosticFlags;
} chassisParamsRuntimeMeta;

typedef struct
{
    uint8_t valid;
    uint8_t active;
    uint8_t activationOnly;
    uint8_t slot;
    uint32_t transactionId;
} chassisParamsPendingInfo;

#define CHASSIS_PARAMS_LIBRARY_EMPTY   (0u)
#define CHASSIS_PARAMS_LIBRARY_VALID   (1u)
#define CHASSIS_PARAMS_LIBRARY_INVALID (2u)
typedef struct
{
    uint8_t state;
    uint8_t bank;
    uint16_t reserved;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} chassisParamsLibraryMeta;

uint8_t chassisParamsGetActiveSlot(void);
chassisParamsSlotStatus chassisParamsReadSlot(uint8_t slot,
    chassisParamStruct *params, chassisParamsSlotMeta *meta);
chassisParamsSlotStatus chassisParamsInspectSlot(uint8_t slot,
    chassisParamsLibraryMeta *meta);
chassisParamsSlotStatus chassisParamsPrepareSlot(uint8_t slot,
    const chassisParamStruct *params, uint32_t transactionId);
chassisParamsSlotStatus chassisParamsCommitPreparedSlot(uint8_t slot,
    uint32_t transactionId, uint8_t activate);
chassisParamsSlotStatus chassisParamsAbortPreparedSlot(uint32_t transactionId);
chassisParamsSlotStatus chassisParamsFinishPreparedSlot(uint32_t transactionId);
chassisParamsSlotStatus chassisParamsSaveSlot(uint8_t slot,
    const chassisParamStruct *params, uint32_t transactionId);
chassisParamsSlotStatus chassisParamsActivateSlot(uint8_t slot,
    chassisParamStruct *params);
chassisParamsSlotStatus chassisParamsActivatePreparedSlot(uint8_t slot,
    uint32_t transactionId, chassisParamStruct *params);
chassisParamsSlotStatus chassisParamsActivateSlotPending(uint8_t slot,
    chassisParamStruct *params);
chassisParamsSlotStatus chassisParamsAbortPendingActivation(
    chassisParamStruct *params);
chassisParamsSlotStatus chassisParamsFinishPendingActivation(void);
chassisParamsSlotStatus chassisParamsRestoreActiveSlotDefaults(
    chassisParamStruct *params);
chassisParamsSlotStatus chassisParamsReadRuntime(chassisParamStruct *params,
    chassisParamsRuntimeMeta *meta);
chassisParamsSlotStatus chassisParamsGetRuntimeMeta(
    chassisParamsRuntimeMeta *meta);
chassisParamsSlotStatus chassisParamsGetPending(
    chassisParamsPendingInfo *pending);
chassisParamsSlotStatus chassisParamsSaveRuntime(
    const chassisParamStruct *params);
chassisParamsSlotStatus chassisParamsPrepareRuntime(
    const chassisParamStruct *params, uint32_t transactionId,
    uint8_t sourceSlot);
chassisParamsSlotStatus chassisParamsPrepareRuntimeFromSlot(uint8_t slot,
    uint32_t transactionId);
chassisParamsSlotStatus chassisParamsApplyPreparedRuntime(
    uint32_t transactionId, chassisParamStruct *candidate);
chassisParamsSlotStatus chassisParamsCommitRuntime(uint32_t transactionId);

#endif /* _CHASSIS_PARAMS_H_ */
