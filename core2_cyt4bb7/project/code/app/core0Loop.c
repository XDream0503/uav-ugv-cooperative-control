#include "core0Loop.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "chassisApplication.h"
#include "chassisParams.h"
#include "configChassisPhysical.h"
#include "configChassisRemote.h"
#include "configCore2Build.h"
#include "currentSense.h"
#include "encoder.h"
#include "IMU.h"
#include "chassisMenu.h"
#include "lightStrip.h"
#include "menuKey.h"
#include "motor.h"
#include "motorControl.h"
#include "paramSyncOwnerService.h"
#include "paramSyncMotorSafety.h"
#include "chassisLink.h"
#include "coreDataTransfer.h"
#include "loraNavControl.h"
#include "buzzer.h"
#include "loraRemote.h"
#include "tuneMode.h"
#include "zf_device_lora3a22.h"
#include "zf_driver_pit.h"
#include "zf_common_interrupt.h"

/*
 * ============================================================
 * core2 工程配置宏 — 操作指南
 * ============================================================
 *
 * [1] 时序参数（通常不需修改，除非换电机/编码器）
 * ────────────────────────────────────────────────────────────
 * SAMPLE_PERIOD_US        (50)    PIT_CH1 触发周期 (µs)
 *                                 电流 ADC 过采样：每 50µs 采一次样
 *                                 PIT_CH1/CH0 共用 CPUIntIdx2，同优先级顺序执行
 *
 * CONTROL_PERIOD_US       (500)   PIT_CH0 触发周期 (µs) — 系统"心跳"
 *                                 每拍执行：电流反馈更新 + 电流 PID + PWM 输出
 *
 * SPEED_LOOP_DIVIDER      (4)     速度环分频：500µs × 4 = 2ms
 *                                 每 4 拍执行：编码器采样 + 速度 PID + 运动学更新
 *                                 改此值后需重新整定速度 PID 增益
 *
 *
 * IPS114_DISPLAY_PERIOD_MS(20)    LCD HOME遥测刷新周期 (ms)
 *                                 不进 ISR，由 whileProcess 消费标志位
 *
 * IPS114_LINE_HEIGHT      (16)    LCD 行距 (像素)，配合 8×16 横屏字体
 *
 * MOTOR_TUNE_STEP_HIGH/LOW/INTERVAL_S   CASCADE/CURRENT 目标阶跃测试：目标每 INTERVAL_S 秒
 *                                 在高/低值间切换(INTERVAL_S=0 → 恒高值)，单位随模式(速度/电流)，
 *                                 便于上位机看闭环阶跃响应；低值可为负→双向阶跃
 *
 * [2] 工作模式选择 — 两级体系（详见 configCore2Build.h 与 PROJECT.md §6）
 * ────────────────────────────────────────────────────────────
 * 第一级（编译期）CORE2_BUILD_MODE：
 *   CORE2_BUILD_PRODUCTION 生产固件——空地系统运行态机 carRunState 单点决策(据 RS-485 链路
 *     活否 + core1 下发的 sysByte 源位 + 失链时长，每拍重算)，替代原静态 controlSource 选源：
 *     FOLLOW_485 (链路活+源=485, 模式1/2)：消费 core1 经 RS-485 下发的 vx/vy/wz + 发车门控 + yaw 闭环驱动底盘。
 *     LORA_LINKED(链路活+源=LoRa, 模式3) / MODE4(RS-485 失链 >2s 兜底)：本地 LoRa3A22 双摇杆遥控
 *                  + NAV 轨迹录制/回放（loraNavControl）。左摇杆前后=vx/左右=vy，右摇杆左右=wz；
 *                  S3+S4 chord 解锁⇄锁定（锁定即急停），S4 单按=录制，S3 单按=回放；链路丢失 >500ms
 *                  软急停；蜂鸣器 P07_2 提示。
 *     WAIT_LINK  (RS-485 失链未超时)：软急停等待 core1（与原失链急停同语义）。
 *   CORE2_BUILD_TUNE 调参固件——编译期选 MOTOR_TUNE_MODE 子模式：
 *
 *   0  MOTOR_TUNE_CASCADE     级联 PID 调试模式
 *      ┌─────────────────────────────────────────────────────┐
 *      │ 单轮选中调试：编码器 → 速度PID → 电流PID → PWM。   │
 *      │ IPS114 显示选中轮子的 6 项数据 (tgt/fbk/spdOut/     │
 *      │ curFbk/curOut)。用途：4 轮逐一标定 PID 参数。      │
 *      └─────────────────────────────────────────────────────┘
 *
 *   1  MOTOR_TUNE_LORA_TEST   LoRa 遥控器原始数据监视模式
 *      ┌─────────────────────────────────────────────────────┐
 *      │ 仅接收 LoRa 帧，IPS114 显示 4 摇杆 + 4 按键 +      │
 *      │ 4 拨码开关 + state_flag 原始值。                    │
 *      │ 不控制电机、不跑 PID。                              │
 *      │ 用途：验证 LoRa 链路, 标定摇杆中位/极性/范围。     │
 *      └─────────────────────────────────────────────────────┘
 *
 *   2  MOTOR_TUNE_CURRENT     电流环单环调参
 *   3  MOTOR_TUNE_OPEN_LOOP   开环 PWM 测试
 *
 * 切换模式：改 configCore2Build.h 的 CORE2_BUILD_MODE / MOTOR_TUNE_MODE，重新编译刷写。
 * ============================================================
 */

static void core2RuntimeBuildParamViews(
    const chassisParamStruct *params,
    motorControlParamViewStruct *motor,
    chassisApplicationParamViewStruct *chassis,
    loraRemoteParamViewStruct *remote,
    loraNavControlParamViewStruct *nav);
static void core2RuntimeApplyControllerParams(const chassisParamStruct *params);
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
static void core2RuntimeApplyDynamicParams(const chassisParamStruct *params);
#endif

/* 空地系统运行态机（单点决策，替代原静态 controlSource 分支）：每拍 pitProcess0 据
 * RS-485 链路活否 + cmd.sysByte 源位 + 失链时长重算，无锁存——RS-485 恢复自动退出模式4。
 *   WAIT_LINK  : RS-485 失链但未超时——软急停等待 core1
 *   FOLLOW_485 : RS-485 活 + 源=485(模式1/2)——跟随 core1 指令(发车门控)
 *   LORA_LINKED: RS-485 活 + 源=LoRa(模式3)——本地 LoRa 双摇杆遥控
 *   MODE4      : RS-485 失链 >AG_CAR_RS485_WAIT_MS——本地兜底, LoRa 独立(车单独可用)
 * controlSource 静态镜像已删：源不再由本地 flash 决定，改由 RS-485 链路 + core0 下发的
 * sysByte 源位主导；Core2 不再保留第二套控制源参数。 */
typedef enum
{
    CAR_RUN_WAIT_LINK = 0,
    CAR_RUN_FOLLOW_485 = 1,
    CAR_RUN_LORA_LINKED = 2,
    CAR_RUN_MODE4 = 3
} carRunStateEnum;

typedef struct
{
    volatile uint8_t initReady;
    volatile uint8_t displayDue;
    uint32_t displayCountUs;
    volatile uint32_t loopMs;
    uint16_t loopMsAccumUs;
    uint8_t keyTickDivider;
    uint8_t imuTickDivider;
    volatile uint8_t paramApplyPending;
    volatile carRunStateEnum runState;
    volatile uint32_t runStateSeq;
    volatile uint32_t rs485DeadMs;
    volatile uint8_t rs485ControlEnabled;
    volatile uint8_t rs485ControlEstop;
    volatile uint8_t rs485ControlLaunched;
    uint32_t controlPublishSeq;
    volatile uint32_t lastCommSeq;
    uint32_t lastCommTickMs;
    uint8_t commSeen;
    volatile uint8_t commFresh;
    uint8_t speedLoopDivider;
    uint8_t rs485YawDivider;
    uint16_t rejoinReadyMs;
    uint8_t rejoinActive;
    uint8_t rejoinBarrierTicks;
    uint8_t ownerValidPrev;
    uint8_t loraLinkPrev;
    uint8_t loraRearmRequired;
    uint8_t loraLaunchLowSeen;
    volatile uint8_t effectiveLoraLaunchGate;
    uint32_t rejoinFenceSeq;
    uint8_t criticalInitFailed;
    uint8_t initFailedMask;
    uint8_t imuReady;
    uint8_t paramGlobalStateValid;
    paramSyncGlobalState paramGlobalState;
    paramSyncGlobalRequest paramGlobalRequest;
    uint32_t paramGlobalRequestCoordinatorBoot;
    uint32_t paramGlobalRequestSequence;
    uint8_t paramGlobalRequestValid;
    uint8_t paramGlobalUiState;
    uint8_t paramGlobalUiPhase;
    uint8_t paramGlobalUiTarget;
    uint8_t paramGlobalUiError;
    uint8_t paramGlobalUiAction;
    uint8_t paramGlobalUiSlot;
    uint8_t paramGlobalSlotUiState;
    uint32_t paramGlobalUiEventSequence;
} core2ControlRuntimeContextStruct;

static core2ControlRuntimeContextStruct core2ControlRuntime = {0};

static void cancelPendingParamGlobalRequest(uint8_t error)
{
    core2ParamGlobalUiSnapshot ui;
    ui.state = core2ControlRuntime.paramGlobalUiState;
    ui.phase = core2ControlRuntime.paramGlobalUiPhase;
    ui.target = core2ControlRuntime.paramGlobalUiTarget;
    ui.error = core2ControlRuntime.paramGlobalUiError;
    ui.action = core2ControlRuntime.paramGlobalUiAction;
    ui.slot = core2ControlRuntime.paramGlobalUiSlot;
    ui.slotUiState = core2ControlRuntime.paramGlobalSlotUiState;
    ui.eventSequence = core2ControlRuntime.paramGlobalUiEventSequence;
    if (core2ParamGlobalUiCancel(
            &core2ControlRuntime.paramGlobalRequestValid, &ui, error) == 0u)
        return;
    core2ControlRuntime.paramGlobalRequestCoordinatorBoot = 0u;
    core2ControlRuntime.paramGlobalUiState = ui.state;
    core2ControlRuntime.paramGlobalUiPhase = ui.phase;
    core2ControlRuntime.paramGlobalUiTarget = ui.target;
    core2ControlRuntime.paramGlobalUiError = ui.error;
    core2ControlRuntime.paramGlobalUiAction = ui.action;
    core2ControlRuntime.paramGlobalUiSlot = ui.slot;
    core2ControlRuntime.paramGlobalSlotUiState = ui.slotUiState;
    core2ControlRuntime.paramGlobalUiEventSequence++;
    if (core2ControlRuntime.paramGlobalUiEventSequence == 0u)
        core2ControlRuntime.paramGlobalUiEventSequence = 1u;
}

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)

/* FOLLOW_485 控制态（pitProcess0 控制分支写，whileProcess 遥测读）：
 * bit 语义供遥测 status 上报 core1——使能态 / 急停态 / 已发车态。 */
static void rs485ControlStop(void)
{
    chassisApplicationSetYawRateEnable(0u);
    core2ControlRuntime.speedLoopDivider = 0u;
    core2ControlRuntime.rs485YawDivider = 0u;
    chassisApplicationStop();
    motorControlStopAll();
    chassisApplicationUpdateFeedback();
    /* 遥测态：急停/等待——使能关、急停置位、未发车（原两调用点各自重复，收口于此）。 */
    core2ControlRuntime.rs485ControlEnabled = 0u;
    core2ControlRuntime.rs485ControlEstop = 1u;
    core2ControlRuntime.rs485ControlLaunched = 0u;
}

static void rs485ControlRunSpeedLoop(const chassisLinkCommandStruct *cmd)
{
    chassisMotionCommandStruct motion;

    motion.vx = cmd->vx;
    motion.vy = cmd->vy;
    motion.wz = cmd->wz;

    /* 与 LoRa/NAV 保持相同顺序：先刷新本拍反馈，再开启 yaw owner 并应用命令。
     * 姿态不健康时只撤销yaw闭环修正并上报独立故障，合法底盘命令仍继续执行。 */
    chassisApplicationUpdateFeedback();
    chassisApplicationSetYawRateEnable(1u);
    chassisApplicationApplyCommandWithLimit(
        motion,
        CHASSIS_RS485_MAX_LINEAR_SPEED_MPS,
        CHASSIS_RS485_MAX_YAW_RATE_RADPS);

    /* 先下发一次限幅后的目标, 让 yaw PID 读取同一 targetCommand;
     * 6ms tick 产生新 yawCorrection 后, 本拍再重算一次轮速。 */
    core2ControlRuntime.rs485YawDivider++;
    if (core2ControlRuntime.rs485YawDivider >= YAW_RATE_LOOP_DIVIDER)
    {
        core2ControlRuntime.rs485YawDivider = 0u;
        chassisApplicationYawRateTick();
        chassisApplicationApplyCommandWithLimit(
            motion,
            CHASSIS_RS485_MAX_LINEAR_SPEED_MPS,
            CHASSIS_RS485_MAX_YAW_RATE_RADPS);
    }

    motorControlSpeedTick();
}
#endif

void processInit(void)
{
    chassisParamStruct activeParams;
    uint8_t chassisInitResult;
    uint8_t imuInitResult;

    core2ControlRuntime.runState = CAR_RUN_WAIT_LINK;
    core2ControlRuntime.runStateSeq = 1u;
    core2ControlRuntime.rs485ControlEstop = 1u;
    core2ControlRuntime.ownerValidPrev = 0u;
    core2ControlRuntime.loraLinkPrev = 0u;
    core2ControlRuntime.loraRearmRequired = 1u;
    core2ControlRuntime.loraLaunchLowSeen = 0u;
    core2ControlRuntime.effectiveLoraLaunchGate = 0u;

    /* 控制环参数 RAM 镜像：所有控制 init 前先填宏默认值，再从 flash 载入覆盖（校验通过 +
     * GLOBAL_PARAM_PERSIST_ENABLE），使 motorControlInit/chassisApplicationInit 读到持久化值。
     * 菜单(D-4)运行时改镜像 + 热生效 + 保存。 */
    chassisParamsInit();
    core2ParamSyncOwnerServiceInit();
    chassisParamsGetActive(&activeParams);

    chassisInitResult = chassisApplicationInit();
    imuInitResult = IMUInit();
    if (imuInitResult != 0u) core2ControlRuntime.initFailedMask |= 0x01u;
    else core2ControlRuntime.imuReady = 1u;
    if (chassisInitResult != 0u) core2ControlRuntime.initFailedMask |= 0x02u;
    core2ControlRuntime.criticalInitFailed =
        (core2ControlRuntime.initFailedMask != 0u) ? 1u : 0u;
    motorInit();
    motorControlInit();
    core2RuntimeApplyControllerParams(&activeParams);
    currentSenseInit();
    currentSenseClearOffset(16u);
    encoderInit();
    menuKeyInit(1u); /* menuKeyScan 由 PIT_CH0÷KEY_TICK_DIVIDER 以 1ms 周期调用 */
    lightStripInit();
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    lightStripSetBrightness((uint8_t) activeParams.lightStripBrightness); /* 生产态：恢复持久化/默认亮度（WAIT/HOME 可热调）*/
#else
    lightStripSetBrightness(0u); /* TUNE 调参态 ^ 定位灯条不亮（PWM 占 P08_0 但 0 占空比）；按键改作选轮 */
#endif
    /* RS-485 链路初始化。PRODUCTION：comm 已搬到 cm_7_1 通信核，本调用是镜像实现的零初始化(不碰 UART4)；
     * TUNE：真实 thvd1450Init(UART_4 + DE=P13_7，comm 仍在本核)。 */
    chassisLinkInit();
    buzzerInit(); /* 蜂鸣器单一所有者：BEEP_PIN gpio_init + 复位仲裁。PRODUCTION/TUNE 都 init(TUNE 失控也鸣) */
    buzzerSetHardwareInitFault(core2ControlRuntime.criticalInitFailed);

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    /* 空地系统：LoRa 路径需常驻可用——模式3(源=LoRa)与模式4(失链兜底)都在运行时切入 LoRa。
     * PRODUCTION：LoRa 收发已搬到 cm_7_1，loraNavControlInit 内的 loraRemoteInit 为镜像零初始化(不碰 UART1)；
     * loraNavControl 仅保留 NAV 录制/回放/落地状态机(电机驱动在本核 500µs ISR)，运动/解锁/边沿读 cm_7_1 共享内存镜像。 */
    loraNavControlInit();
    core2RuntimeApplyDynamicParams(&activeParams);
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST)
    lora3a22_init();
#endif

#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) && ((MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT) || (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP))
    updateTuneTarget();
#endif

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    chassisMenuInit(); /* 生产态：板载菜单（发车/调参页）接管 IPS114 + 5 键，替代 tuneDisplay 与灯条键扫描 */
    chassisMenuSetInitHealth(core2ControlRuntime.initFailedMask, 0u);
#else
    tuneDisplayInit();
#endif
    pit_us_init(PIT_CH0, CONTROL_PERIOD_US);
    pit_us_init(PIT_CH1, SAMPLE_PERIOD_US);
    core2ControlRuntime.initReady = 1u;
}

uint8_t core2RuntimeSubmitParams(const chassisParamStruct *candidate)
{
    chassisParamStruct previous;
    chassisParamStruct prepared;
    chassisParamStruct active;
    chassisApplicationParamViewStruct chassisView;
    loraRemoteParamViewStruct remoteView;
    loraNavControlParamViewStruct navView;
    uint32_t irqWasEnabled;
    uint8_t controllerReinitRequired;

    if (candidate == 0) return 0u;

    prepared = *candidate;
    chassisParamsSanitize(&prepared);
    chassisParamsGetActive(&previous);

    /* 活动仓库只在前台访问，完整DTO的sanitize/复制在IRQ开启时完成。 */
    if (!chassisParamsCommit(&prepared)) return 0u;
    chassisParamsGetActive(&active);
    controllerReinitRequired = (memcmp(
                                    &previous,
                                    &active,
                                    offsetof(chassisParamStruct, yawRateOutputLimit)) != 0)
                                   ? 1u
                                   : 0u;
    core2RuntimeBuildParamViews(&active, 0, &chassisView, &remoteView, &navView);

    /* 仅各ISR owner的9个动态标量与pending标志在共享IRQ临界区交换；完整DTO工作已在上方完成。
     * CH0/CH1共用CPUIntIdx2，只保存并屏蔽该IRQ，禁止逐飞 interrupt_global_* 坏计数器。 */
    irqWasEnabled = NVIC_GetEnableIRQ(CPUIntIdx2_IRQn);
    NVIC_DisableIRQ(CPUIntIdx2_IRQn);
    loraRemoteApplyParams(&remoteView);
    loraNavControlApplyParams(&navView);
    chassisApplicationApplyYawOutputLimit(chassisView.yawRateOutputLimit);
    if (controllerReinitRequired) core2ControlRuntime.paramApplyPending = 1u;
    if (irqWasEnabled != 0u) NVIC_EnableIRQ(CPUIntIdx2_IRQn);

    lightStripSetBrightness((uint8_t) active.lightStripBrightness);
    return 1u;
}

uint8_t core2RuntimeRequestSave(void)
{
    chassisParamStruct active;
    if (core2RuntimeParamsApplyReady() == 0u) return 0u;
    chassisParamsGetActive(&active);
    return (uint8_t) (chassisParamsSaveRuntime(&active) ==
        CHASSIS_PARAMS_SLOT_OK);
}

uint8_t core2RuntimeRequestFactoryReset(void)
{
    chassisParamStruct defaults;
    if (core2RuntimeParamsApplyReady() == 0u) return 0u;
    chassisParamsLoadDefaults(&defaults);
    chassisParamsSanitize(&defaults);
    if (chassisParamsSaveRuntime(&defaults) !=
        CHASSIS_PARAMS_SLOT_OK) return 0u;
    return core2RuntimeSubmitParams(&defaults);
}

uint8_t core2RuntimeParamsApplyReady(void)
{
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    motorControlSnapshotStruct motor;
    motorControlGetSnapshot(&motor);
    if (core2ParamSyncMotorSnapshotIsStopped(&motor) == 0u) return 0u;
    if (core2ControlRuntime.runState == CAR_RUN_WAIT_LINK)
    {
        return 1u;
    }
    if (core2ControlRuntime.runState == CAR_RUN_FOLLOW_485 &&
        (!core2ControlRuntime.rs485ControlEnabled || core2ControlRuntime.rs485ControlEstop ||
            !core2ControlRuntime.rs485ControlLaunched))
    {
        return 1u;
    }
    return 0u;
#else
    return 1u;
#endif
}

uint8_t core2RuntimeParamsApplied(void)
{
    return (uint8_t) (core2ControlRuntime.paramApplyPending == 0u);
}

uint8_t core2RuntimeRequestGlobalParamAction(uint8_t action, uint8_t slot)
{
    paramSyncGlobalRequest request;
    if (core2ParamSyncOwnerServiceMutationLocked() != 0u ||
        core2ControlRuntime.paramGlobalRequestValid != 0u ||
        core2ControlRuntime.paramGlobalStateValid == 0u ||
        paramSyncGlobalStateReady(&core2ControlRuntime.paramGlobalState) == 0u)
        return 0u;
    core2ControlRuntime.paramGlobalRequestSequence++;
    if (core2ControlRuntime.paramGlobalRequestSequence == 0u)
        core2ControlRuntime.paramGlobalRequestSequence = 1u;
    request.producerBootGeneration = core2ParamSyncOwnerBootGeneration();
    request.sequence = core2ControlRuntime.paramGlobalRequestSequence;
    request.origin = 2u;
    request.action = action;
    request.slot = slot;
    request.reserved = 0u;
    if (paramSyncGlobalRequestIsValid(&request) == 0u) return 0u;
    core2ControlRuntime.paramGlobalRequest = request;
    core2ControlRuntime.paramGlobalRequestCoordinatorBoot =
        core2ControlRuntime.paramGlobalState.coordinatorBootGeneration;
    core2ControlRuntime.paramGlobalRequestValid = 1u;
    core2ControlRuntime.paramGlobalUiState = CORE2_PARAM_GLOBAL_QUEUED;
    core2ControlRuntime.paramGlobalUiPhase = PARAM_SYNC_GLOBAL_PHASE_REQUESTED;
    core2ControlRuntime.paramGlobalUiTarget = 0xFFu;
    core2ControlRuntime.paramGlobalUiError = PARAM_SYNC_GLOBAL_ERROR_NONE;
    core2ControlRuntime.paramGlobalUiAction = action;
    core2ControlRuntime.paramGlobalUiSlot = slot;
    if (action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        core2ControlRuntime.paramGlobalSlotUiState = PARAM_SYNC_SLOT_UI_CHECKING;
    return 1u;
}

void core2RuntimeGetParamGlobalUi(core2ParamGlobalUiSnapshot *out)
{
    if (out == 0) return;
    out->state = core2ControlRuntime.paramGlobalUiState;
    out->phase = core2ControlRuntime.paramGlobalUiPhase;
    out->target = core2ControlRuntime.paramGlobalUiTarget;
    out->error = core2ControlRuntime.paramGlobalUiError;
    out->action = core2ControlRuntime.paramGlobalUiAction;
    out->slot = core2ControlRuntime.paramGlobalUiSlot;
    out->slotUiState = core2ControlRuntime.paramGlobalSlotUiState;
    out->reserved = 0u;
    out->eventSequence = core2ControlRuntime.paramGlobalUiEventSequence;
}

static void core2RuntimeServiceParamApply(void)
{
    if (!core2ControlRuntime.paramApplyPending || !core2RuntimeParamsApplyReady())
    {
        return;
    }

    /* CH0/CH1 共用 CPUIntIdx2：极短保存并屏蔽该 IRQ 后只停/清 CH0 源，再恢复原使能状态。
     * 不清 NVIC pending，不停 CH1；随后 CH0 已停表，CH1 可继续电流采样而不会触碰控制器状态。 */
    {
        uint32_t irqWasEnabled = NVIC_GetEnableIRQ(CPUIntIdx2_IRQn);
        NVIC_DisableIRQ(CPUIntIdx2_IRQn);
        pit_disable(PIT_CH0);
        pit_isr_flag_clear(PIT_CH0);
        if (irqWasEnabled != 0u) NVIC_EnableIRQ(CPUIntIdx2_IRQn);
    }
    if (core2RuntimeParamsApplyReady())
    {
        chassisParamStruct active;
        chassisParamsGetActive(&active);
        core2RuntimeApplyControllerParams(&active);
        core2ControlRuntime.paramApplyPending = 0u;
    }
    pit_enable(PIT_CH0);
}

static void core2RuntimeBuildParamViews(
    const chassisParamStruct *params,
    motorControlParamViewStruct *motor,
    chassisApplicationParamViewStruct *chassis,
    loraRemoteParamViewStruct *remote,
    loraNavControlParamViewStruct *nav)
{
    const chassisPidGainStruct *speed[4] = {
        &params->speedFl, &params->speedFr, &params->speedBl, &params->speedBr};
    const chassisPidGainStruct *current[4] = {
        &params->currentFl, &params->currentFr, &params->currentBl, &params->currentBr};
    uint8_t i;

    if (motor != 0)
    {
        for (i = 0u; i < 4u; i++)
        {
            motor->speedKp[i] = speed[i]->kp;
            motor->speedKi[i] = speed[i]->ki;
            motor->speedKd[i] = speed[i]->kd;
            motor->currentKp[i] = current[i]->kp;
            motor->currentKi[i] = current[i]->ki;
            motor->currentKd[i] = current[i]->kd;
        }
        motor->speedIntegralMax = params->speedIntegralMax;
        motor->currentIntegralMax = params->currentIntegralMax;
    }

    if (chassis != 0)
    {
        chassis->yawRateKp = params->yawRate.kp;
        chassis->yawRateKi = params->yawRate.ki;
        chassis->yawRateKd = params->yawRate.kd;
        chassis->yawRateIntegralMax = params->yawRateIntegralMax;
        chassis->headingKp = params->headingKp;
        chassis->headingRateLimit = params->headingRateLimit;
        chassis->yawRateOutputLimit = params->yawRateOutputLimit;
    }

    if (remote != 0)
    {
        remote->vMaxMps = params->loraVMaxMps;
        remote->wzMaxRadps = params->loraWzMaxRadps;
        remote->stickDeadzone = params->loraStickDeadzone;
    }

    if (nav != 0)
    {
        nav->correctionKp = params->navCorrectionKp;
        nav->correctionLimit = params->navCorrectionLimit;
        nav->errorLimitPulses = params->navErrorLimitPulses;
        nav->loraVMaxMps = params->loraVMaxMps;
        nav->loraWzMaxRadps = params->loraWzMaxRadps;
    }
}

static void core2RuntimeApplyControllerParams(const chassisParamStruct *params)
{
    motorControlParamViewStruct motor;
    chassisApplicationParamViewStruct chassis;
    core2RuntimeBuildParamViews(params, &motor, &chassis, 0, 0);
    motorControlApplyParams(&motor);
    (void) chassisApplicationApplyParams(&chassis);
}

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
static void core2RuntimeApplyDynamicParams(const chassisParamStruct *params)
{
    chassisApplicationParamViewStruct chassis;
    loraRemoteParamViewStruct remote;
    loraNavControlParamViewStruct nav;

    core2RuntimeBuildParamViews(params, 0, &chassis, &remote, &nav);
    loraRemoteApplyParams(&remote);
    loraNavControlApplyParams(&nav);
    chassisApplicationApplyYawOutputLimit(chassis.yawRateOutputLimit);
}
#endif

void pitProcess1(void)
{
    if (!core2ControlRuntime.initReady) return;
    currentSenseSample();
}

void pitProcess0(void)
{
    if (!core2ControlRuntime.initReady) return;

    motorControlUpdateCurrentFeedback();

    core2ControlRuntime.imuTickDivider++;
    if (core2ControlRuntime.imuTickDivider >= IMU_TICK_DIVIDER)
    {
        core2ControlRuntime.imuTickDivider = 0u;
        if (core2ControlRuntime.imuReady != 0u)
            IMUUpdate();     /* 1ms（500µs×IMU_TICK_DIVIDER）；仅采样、映射并压入前台姿态队列 */
        chassisLinkTickMs(); /* 1ms RS-485 链路年龄计时（与 IMU 同节拍） */
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
        /* 空地系统：RS-485 连续失链时长累加(活则清零、饱和于等待阈值)，供模式4超时兜底决策。
         * 紧随 chassisLinkTickMs 后读 isAlive，两者同拍一致(age 本拍已更新)。ISR 内单字节/字操作，安全。 */
        if (chassisLinkIsAlive())
        {
            core2ControlRuntime.rs485DeadMs = 0u;
            if ((core2ControlRuntime.rejoinActive != 0u) &&
                (core2ControlRuntime.rejoinReadyMs < 2000u))
                core2ControlRuntime.rejoinReadyMs++;
        }
        else
        {
            if (core2ControlRuntime.rs485DeadMs < AG_CAR_RS485_WAIT_MS)
                core2ControlRuntime.rs485DeadMs++;
            core2ControlRuntime.rejoinReadyMs = 0u;
            core2ControlRuntime.rejoinActive = 0u;
        }
#endif
    }

    core2ControlRuntime.keyTickDivider++;
    if (core2ControlRuntime.keyTickDivider >= KEY_TICK_DIVIDER)
    {
        core2ControlRuntime.keyTickDivider = 0u;
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
        chassisMenuPitTick(); /* 扫键 + 菜单填充反馈倒计时（内部含 menuKeyScan，1ms 节拍）*/
#else
        menuKeyScan();
#endif
    }

    /* 即使控制硬件初始化失败，UI刷新和前台通信年龄仍必须继续推进。 */
    core2ControlRuntime.loopMsAccumUs += (uint16_t) CONTROL_PERIOD_US;
    if (core2ControlRuntime.loopMsAccumUs >= 1000u)
    {
        core2ControlRuntime.loopMsAccumUs -= 1000u;
        core2ControlRuntime.loopMs++;
    }
    core2ControlRuntime.displayCountUs += CONTROL_PERIOD_US;
    if (core2ControlRuntime.displayCountUs >= IPS114_DISPLAY_PERIOD_MS * 1000u)
    {
        core2ControlRuntime.displayCountUs = 0u;
        core2ControlRuntime.displayDue = 1u;
    }

    if (core2ControlRuntime.criticalInitFailed != 0u)
    {
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
        rs485ControlStop();
        buzzerSetPattern(CHASSIS_LINK_BUZZER_SILENT);
        buzzerSetRunaway(0u);
        buzzerTick();
#else
        motorControlStopAll();
#endif
        return;
    }

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    /* 空地系统：单点决策 carRunState（据 RS-485 链路活否 + cmd.sysByte 源位 + 失链时长），
     * 替代原静态 controlSource 分支。每拍 500µs 重算，无锁存——RS-485 恢复自动退出模式4。
     * 取最新命令快照(整块、含 sysByte)：既供源位决策、又供 FOLLOW_485 发车门控消费。 */
    {
        chassisLinkCommandStruct cmd;
        uint8_t linkAlive = chassisLinkIsAlive();
        carRunStateEnum previousRunState = core2ControlRuntime.runState;
        uint8_t ownerEdge = 0u;

        /* 仅链路活时才在 500µs PIT 内整块读命令快照（chassisLinkGetCommand 含
         * PRIMASK 关中断临界区）：WAIT_LINK/MODE4 失链态的决策只看 rs485DeadMs、
         * 不需要 cmd。未连通时每拍调用会与 RS-485/PIT 时序耦合 → 整机卡在 waiting（板上实测，
         * 屏蔽该调用或仅 isAlive 时读即不卡死）。失链态 cmd 置零：MODE4 launchGate=0、蜂鸣 isAlive
         * 为假不读 cmd 蜂鸣位、SOURCE_IS_LORA 仅在 alive 分支引用，均不受影响。 */
        cmd.vx = 0.0f;
        cmd.vy = 0.0f;
        cmd.wz = 0.0f;
        cmd.cmd = 0u;
        cmd.sysByte = 0u;

        if (linkAlive)
        {
            chassisLinkGetCommand(&cmd);
            if ((previousRunState == CAR_RUN_MODE4) &&
                (core2ControlRuntime.rejoinActive == 0u))
            {
                core2ControlRuntime.rejoinActive = 1u;
                core2ControlRuntime.rejoinReadyMs = 0u;
                core2ControlRuntime.rejoinFenceSeq = core2ControlRuntime.lastCommSeq;
            }
            if (core2ControlRuntime.rejoinActive != 0u)
            {
                if ((core2ControlRuntime.rejoinReadyMs >= 2000u) &&
                    (core2ControlRuntime.commFresh != 0u) &&
                    (core2ControlRuntime.lastCommSeq != core2ControlRuntime.rejoinFenceSeq))
                {
                    core2ControlRuntime.rejoinActive = 0u;
                    core2ControlRuntime.rejoinReadyMs = 0u;
                    core2ControlRuntime.rejoinBarrierTicks = 1u;
                    core2ControlRuntime.runState = CHASSIS_LINK_CMD_SOURCE_IS_LORA(cmd) ? CAR_RUN_LORA_LINKED : CAR_RUN_FOLLOW_485;
                }
                else
                {
                    core2ControlRuntime.runState = CAR_RUN_WAIT_LINK;
                }
            }
            else
            {
                core2ControlRuntime.runState = CHASSIS_LINK_CMD_SOURCE_IS_LORA(cmd) ? CAR_RUN_LORA_LINKED : CAR_RUN_FOLLOW_485;
            }
        }
        else
        {
            core2ControlRuntime.runState =
                (core2ControlRuntime.rs485DeadMs >= AG_CAR_RS485_WAIT_MS) ? CAR_RUN_MODE4 : CAR_RUN_WAIT_LINK;
        }
        if (core2ControlRuntime.runState != previousRunState)
        {
            core2ControlRuntime.runStateSeq++;
            if (core2ControlRuntime.runStateSeq == 0u) core2ControlRuntime.runStateSeq = 1u;
            ownerEdge = 1u;
        }
        {
            uint8_t ownerValid = 0u;
            uint8_t loraAlive = loraRemoteIsLinkAlive();
            uint8_t launchGate = (cmd.cmd & CHASSIS_LINK_CMD_LAUNCH) ? 1u : 0u;
            if ((core2ControlRuntime.loraLinkPrev != 0u) && (loraAlive == 0u))
            {
                core2ControlRuntime.loraRearmRequired = 1u;
                core2ControlRuntime.loraLaunchLowSeen = 0u;
            }
            core2ControlRuntime.loraLinkPrev = loraAlive;
            if ((loraAlive != 0u) && (launchGate == 0u))
                core2ControlRuntime.loraLaunchLowSeen = 1u;
            if ((core2ControlRuntime.runState == CAR_RUN_LORA_LINKED) &&
                (loraAlive != 0u) && (launchGate != 0u) &&
                (core2ControlRuntime.loraLaunchLowSeen != 0u))
            {
                core2ControlRuntime.loraRearmRequired = 0u;
            }
            core2ControlRuntime.effectiveLoraLaunchGate = (uint8_t) ((loraAlive != 0u) && (launchGate != 0u) &&
                                                                     (core2ControlRuntime.loraRearmRequired == 0u));
            if (core2ControlRuntime.runState == CAR_RUN_FOLLOW_485)
            {
                ownerValid = (uint8_t) (linkAlive &&
                                        ((cmd.cmd & CHASSIS_LINK_CMD_ENABLE) != 0u) &&
                                        ((cmd.cmd & CHASSIS_LINK_CMD_ESTOP) == 0u) &&
                                        ((cmd.cmd & CHASSIS_LINK_CMD_LAUNCH) != 0u));
            }
            else if (core2ControlRuntime.runState == CAR_RUN_LORA_LINKED)
            {
                ownerValid = (uint8_t) (linkAlive &&
                                        core2ControlRuntime.effectiveLoraLaunchGate);
            }
            else if (core2ControlRuntime.runState == CAR_RUN_MODE4)
            {
                ownerValid = (uint8_t) (loraRemoteIsLinkAlive() &&
                                        loraRemoteIsUnlocked());
            }
            if (ownerValid != core2ControlRuntime.ownerValidPrev)
            {
                core2ControlRuntime.ownerValidPrev = ownerValid;
                ownerEdge = 1u;
            }
        }
        if (ownerEdge != 0u)
        {
            core2ControlRuntime.rejoinBarrierTicks = 1u;
            loraNavControlAbortSession();
        }

        if (core2ControlRuntime.rejoinBarrierTicks != 0u)
        {
            /* 热回归只清动态控制历史；恰好一个500us拍强制目标与电机输出全零。 */
            core2ControlRuntime.rejoinBarrierTicks--;
            rs485ControlStop();
        }
        else if (core2ControlRuntime.runState == CAR_RUN_FOLLOW_485)
        {
            /* RS-485 跟随 core1（源=485, 链路活已由上面决策保证）：消费下发运动指令 + 发车门控。
             * 发车门控（每拍 500µs 都查，不分频）：禁止发车的任一条件成立 → 软急停/等待。
             * 条件：收到急停位 / 未收到使能位 / **未收到发车信号(LAUNCH)**（链路失活已在 carRunState
             * 决策中分流到 WAIT_LINK/MODE4，不进本分支）。发车信号来自 core0(经 core1 中转 RS-485
             * cmd LAUNCH 位)——仿 core1 等待上位机发车，上位机未发车则即使有运动指令也禁止发车。
             * 与 LoRa/NAV 急停同语义——等待/急停态跳过本拍 CurrentTick/Output（不再产生 PWM）：
             * 电流环是增量式 PID，StopAll 已清状态，但若同拍再跑 CurrentTick，
             * error=0-feedbackCurrent(非零电流反馈) 会算出非零 motorOutput，形成残余 PWM 脉冲。
             * 故等待/急停态硬停且不输出。 */
            if ((cmd.cmd & CHASSIS_LINK_CMD_ESTOP) || !(cmd.cmd & CHASSIS_LINK_CMD_ENABLE) || !(cmd.cmd & CHASSIS_LINK_CMD_LAUNCH))
            {
                rs485ControlStop(); /* 含遥测态复位（使能关/急停/未发车） */
            }
            else
            {
                /* 使能 + 链路活 + 已发车：按 core1 指令跑级联控制。速度环 2ms 分频，电流环/输出每拍。 */
                core2ControlRuntime.rs485ControlEnabled = 1u;
                core2ControlRuntime.rs485ControlEstop = 0u;
                core2ControlRuntime.rs485ControlLaunched = 1u;
                core2ControlRuntime.speedLoopDivider++;
                if (core2ControlRuntime.speedLoopDivider >= SPEED_LOOP_DIVIDER)
                {
                    core2ControlRuntime.speedLoopDivider = 0u;
                    rs485ControlRunSpeedLoop(&cmd);
                }
                motorControlCurrentTick();
                motorControlOutput();
            }
        }
        else if ((core2ControlRuntime.runState == CAR_RUN_LORA_LINKED) ||
                 (core2ControlRuntime.runState == CAR_RUN_MODE4))
        {
            /* 源=LoRa(模式3) 或 失链兜底(模式4)：本地 LoRa 双摇杆遥控 + NAV 录制/回放。
             * chord 语义按 standalone 分流(B6)：模式4 脱机 S3+S4 切换本地解锁；模式2/3 联机 S3+S4 发请求，上层按系统模式解释。
             * 驱动门控：模式4=本地解锁；模式3=飞机到顶门控 launchGate(core1 下发 LAUNCH 位)，车禁动直到飞机到顶。 */
            {
                uint8_t standalone = (core2ControlRuntime.runState == CAR_RUN_MODE4) ? 1u : 0u;
                uint8_t launchGate = standalone ? 0u : core2ControlRuntime.effectiveLoraLaunchGate;
                core2ControlRuntime.speedLoopDivider = 0u;
                core2ControlRuntime.rs485YawDivider = 0u;
                loraNavControlPit500us(standalone, launchGate);
            }
        }
        else /* CAR_RUN_WAIT_LINK：RS-485 失链但未超时——软急停等待 core1(与原失链急停同语义) */
        {
            rs485ControlStop(); /* 含遥测态复位（使能关/急停/未发车） */
        }

        /* 蜂鸣（单点，恰每拍一次，在上方分支 motorControlOutput 之后）：码源 = RS-485 命令的蜂鸣位
         * （链路活才信，否则 SILENT，避免播放陈旧命令码）。BEEP_PIN 由 buzzer 单一所有者库唯一写：
         * 此处只提交 pattern 码 + runaway 态，事件确认音由 loraNavControl 经 buzzerBeepEvent 提交，
         * 仲裁优先级 runaway > WARN > hardware fault > event > pattern 全在 buzzerTick 内。 */
        {
            /* 蜂鸣码源：链路活 → core0 经 RS-485 中转的码(起飞/巡航/断联WARN/armed-idle)；
             * 链路失 → 本核本地：模式4(脱离飞机系统 >2s，已切本地 LoRa 兜底) = LORA_IDLE 0.5Hz 可辨别提示
             *          (用户要求：每 2s 响 150ms，人耳可辨别的一声声，非 WARN 急促告警；LoRa 锁/解锁确认音仍可穿插)；
             *          WAIT_LINK(等待 RS-485 未超时，尚未进 LoRa) = WAITING 等待连接提示音。 */
            uint8_t buzCode;
            if (chassisLinkIsAlive())
            {
                buzCode = CHASSIS_LINK_CMD_BUZZER(cmd);
            }
            else if (core2ControlRuntime.runState == CAR_RUN_MODE4)
            {
                buzCode = (uint8_t) CHASSIS_LINK_BUZZER_LORA_IDLE; /* 本地 LoRa 兜底：0.5Hz 可辨别提示(非急促告警) */
            }
            else
            {
                buzCode = (uint8_t) CHASSIS_LINK_BUZZER_WAITING; /* WAIT_LINK：等待连接提示音 */
            }
            /* 完整资格三声只接受Core0系统资格owner下发的码7；本核不再用局部C0/C1链路猜测。 */
            /* 单一所有者：仅 buzzerTick 写 BEEP。失控态注入仲裁器(最高优先常鸣)；LoRa 事件确认音由
             * loraNavControl 经 buzzerBeepEvent 提交(仲裁器 event>pattern 覆盖)，此处不再分 exclusive。 */
            buzzerSetPattern(buzCode);
            buzzerSetRunaway(motorControlIsRunawayLatched());
            buzzerTick();
        }
    }
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE)
    core2ControlRuntime.speedLoopDivider++;
    if (core2ControlRuntime.speedLoopDivider >= SPEED_LOOP_DIVIDER)
    {
        core2ControlRuntime.speedLoopDivider = 0u;
        chassisApplicationUpdateFeedback();
        updateTuneTarget();
        motorControlSpeedTick();
    }
    motorControlCurrentTick();
    motorControlStopWheelExcept(tuneModeGetSelectedWheel()); /* 仅驱动选中轮，非选中轮空闲 */
    motorControlOutput();
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST)
    core2ControlRuntime.speedLoopDivider++;
    if (core2ControlRuntime.speedLoopDivider >= SPEED_LOOP_DIVIDER)
    {
        core2ControlRuntime.speedLoopDivider = 0u;
        chassisApplicationUpdateFeedback();
    }
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT)
    core2ControlRuntime.speedLoopDivider++;
    if (core2ControlRuntime.speedLoopDivider >= SPEED_LOOP_DIVIDER)
    {
        core2ControlRuntime.speedLoopDivider = 0u;
        chassisApplicationUpdateFeedback();
        updateTuneTarget();
    }
    motorControlCurrentTick();
    motorControlStopWheelExcept(tuneModeGetSelectedWheel()); /* 仅驱动选中轮，非选中轮空闲 */
    motorControlOutput();
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP)
    core2ControlRuntime.speedLoopDivider++;
    if (core2ControlRuntime.speedLoopDivider >= SPEED_LOOP_DIVIDER)
    {
        core2ControlRuntime.speedLoopDivider = 0u;
        chassisApplicationUpdateFeedback();
        updateTuneTarget();
    }
    motorControlOutput();
#endif

#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE)
    /* TUNE：pattern 恒 SILENT(未 setPattern)，仅失控时由 buzzer 仲裁器常鸣。每拍 setRunaway+tick 恰一次。
     * 本块仅 TUNE 编译，与 PRODUCTION 在其 carRunState 分支内 tick 互斥；修复 TUNE 原 BEEP 未 init/失控无鸣缺口。 */
    buzzerSetRunaway(motorControlIsRunawayLatched());
    buzzerTick();
#endif
}

void whileProcess(void)
{
    if (!core2ControlRuntime.initReady) return;

    core2ParamSyncOwnerServicePoll();

    if (core2ControlRuntime.imuReady != 0u) IMUProcess();

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    /* 先消费交互：参数提交可在同一轮立即进入下方Apply，也不被共享镜像/串口处理拖延。 */
    chassisMenuInputTick();
#endif
    core2RuntimeServiceParamApply();

    /* 标志读-清在关中断临界区内完成，消除 ISR 置位与前台"读-判-清"间的竞态(防丢边沿)。
     * 临界区仅含单字节读+清零，极短；耗时的发送/刷屏在临界区外执行。
     * 用 PRIMASK 存-恢复，绝不用 SDK interrupt_global_disable/enable（坏计数器，与 ISR 高频临界区
     * 竞争会上漂致中断永久关闭整机卡死；详见 chassisLink.c 镜像段注释）。 */
    {
        uint32_t primask = __get_PRIMASK();
        uint8_t doDisplay;
        __disable_irq();
        doDisplay = core2ControlRuntime.displayDue;
        core2ControlRuntime.displayDue = 0u;
        __set_PRIMASK(primask);

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
        /* 核间共享内存桥接（RS-485/LoRa 收发已搬到 cm_7_1 通信核）：
         *   (1) 读 cm_7_1 发布的 commToControl（RS-485 命令 + LoRa 解码），刷新本地镜像——
         *       chassisLink/loraRemote 的 getter 经此镜像供 500µs ISR 读（SCB cache 操作只在此前台执行）。
         *   (2) 发布 controlToComm 应答快照：应答类型按 carRunState（LORA_LINKED→LoRa 运动 / 其它→遥测实速）+
         *       遥测实速 + 状态位。cm_7_1 收到 core1 MSG_COMMAND 请求后照发（请求-应答，半双工串行化）。
         * magic 门控防 __no_init 上电垃圾：cm_7_1 未就绪前镜像保持上电默认(IsAlive=0→WAIT_LINK，安全)。 */
        {
            commToControlStruct commSnap;
            controlToCommStruct ctrlSnap;
            chassisMotionCommandStruct loraCmd;
            chassisApplicationSnapshotStruct chassisSnapshot;
            uint8_t status = 0u;

            chassisApplicationGetSnapshot(&chassisSnapshot);
            loraCmd.vx = 0.0f;
            loraCmd.vy = 0.0f;
            loraCmd.wz = 0.0f;

            if (coreDataReadCommToControl(&commSnap) != 0u &&
                ((core2ControlRuntime.commSeen == 0u) ||
                    (commSnap.seq != core2ControlRuntime.lastCommSeq)))
            {
                core2ControlRuntime.lastCommSeq = commSnap.seq;
                core2ControlRuntime.lastCommTickMs = core2ControlRuntime.loopMs;
                core2ControlRuntime.commSeen = 1u;
                core2ControlRuntime.commFresh = 1u;
                chassisLinkMirrorApply(&commSnap);
                loraRemoteMirrorApply(&commSnap);
                core2ControlRuntime.paramGlobalStateValid = (uint8_t) (
                    commSnap.paramGlobalStateValid != 0u &&
                    paramSyncGlobalStateIsValid(&commSnap.paramGlobalState) != 0u);
                if (core2ControlRuntime.paramGlobalRequestValid != 0u)
                {
                    uint8_t cancelReason =
                        core2ParamGlobalRequestCancellationReason(
                            &commSnap.paramGlobalState,
                            core2ControlRuntime.paramGlobalStateValid,
                            &core2ControlRuntime.paramGlobalRequest,
                            core2ControlRuntime.paramGlobalRequestCoordinatorBoot);
                    if (cancelReason != PARAM_SYNC_GLOBAL_ERROR_NONE)
                        cancelPendingParamGlobalRequest(cancelReason);
                }
                if (core2ControlRuntime.paramGlobalStateValid != 0u)
                {
                    core2ControlRuntime.paramGlobalState =
                        commSnap.paramGlobalState;
                    if (core2ControlRuntime.paramGlobalRequestValid != 0u &&
                        paramSyncGlobalStateMatchesRequest(
                            &commSnap.paramGlobalState,
                            &core2ControlRuntime.paramGlobalRequest) != 0u)
                    {
                        core2ParamGlobalUiSnapshot ui;
                        ui.state = core2ControlRuntime.paramGlobalUiState;
                        ui.phase = core2ControlRuntime.paramGlobalUiPhase;
                        ui.target = core2ControlRuntime.paramGlobalUiTarget;
                        ui.error = core2ControlRuntime.paramGlobalUiError;
                        ui.action = core2ControlRuntime.paramGlobalUiAction;
                        ui.slot = core2ControlRuntime.paramGlobalUiSlot;
                        ui.slotUiState = core2ControlRuntime.paramGlobalSlotUiState;
                        ui.reserved = 0u;
                        ui.eventSequence = core2ControlRuntime.paramGlobalUiEventSequence;
                        if (core2ParamGlobalUiObserve(&commSnap.paramGlobalState,
                            &core2ControlRuntime.paramGlobalRequest,
                            &core2ControlRuntime.paramGlobalRequestValid,
                            &ui) != 0u)
                        {
                            core2ControlRuntime.paramGlobalUiState = ui.state;
                            core2ControlRuntime.paramGlobalUiPhase = ui.phase;
                            core2ControlRuntime.paramGlobalUiTarget = ui.target;
                            core2ControlRuntime.paramGlobalUiError = ui.error;
                            core2ControlRuntime.paramGlobalUiAction = ui.action;
                            core2ControlRuntime.paramGlobalUiSlot = ui.slot;
                            core2ControlRuntime.paramGlobalSlotUiState = ui.slotUiState;
                            if (core2ControlRuntime.paramGlobalRequestValid == 0u)
                            {
                                core2ControlRuntime.paramGlobalRequestCoordinatorBoot = 0u;
                                core2ControlRuntime.paramGlobalUiEventSequence++;
                                if (core2ControlRuntime.paramGlobalUiEventSequence == 0u)
                                    core2ControlRuntime.paramGlobalUiEventSequence = 1u;
                            }
                        }
                    }
                }
            }
            if ((core2ControlRuntime.commFresh != 0u) &&
                ((uint32_t) (core2ControlRuntime.loopMs - core2ControlRuntime.lastCommTickMs) >=
                    LORA_LINK_TIMEOUT_MS))
            {
                chassisLinkMirrorInvalidate();
                loraRemoteMirrorInvalidate();
                core2ControlRuntime.commFresh = 0u;
                core2ControlRuntime.paramGlobalStateValid = 0u;
                cancelPendingParamGlobalRequest(PARAM_SYNC_GLOBAL_ERROR_ROUTE);
            }

            /* 授权位只反映基础运行门；姿态故障通过独立位上报，不撤销底盘授权。 */
            if (core2ControlRuntime.runState == CAR_RUN_FOLLOW_485)
            {
                if (core2ControlRuntime.rs485ControlEnabled &&
                    core2ControlRuntime.rs485ControlLaunched &&
                    !core2ControlRuntime.rs485ControlEstop)
                {
                    status |= CHASSIS_LINK_STATUS_ENABLED;
                    status |= CHASSIS_LINK_STATUS_LAUNCHED;
                }
                else if (core2ControlRuntime.rs485ControlEstop ||
                         core2ControlRuntime.rs485ControlEnabled ||
                         core2ControlRuntime.rs485ControlLaunched)
                {
                    status |= CHASSIS_LINK_STATUS_ESTOP;
                }
                if (loraRemoteGetRemoteTakeoffReq()) status |= CHASSIS_LINK_STATUS_MODE2_LORA_LAND_REQ;
            }
            else if (chassisSnapshot.yawRateEnabled)
            {
                status |= CHASSIS_LINK_STATUS_ENABLED;
            }
            if (chassisSnapshot.attitudeFaultActive)
                status |= CHASSIS_LINK_STATUS_ATTITUDE_FAULT;
            if (chassisLinkIsAlive()) status |= CHASSIS_LINK_STATUS_LINK_OK;
            if ((core2ControlRuntime.runState == CAR_RUN_LORA_LINKED) ||
                (core2ControlRuntime.runState == CAR_RUN_MODE4))
            {
                uint8_t driveGate = 0u;
                if (core2ControlRuntime.runState == CAR_RUN_MODE4)
                {
                    driveGate = loraRemoteIsUnlocked();
                }
                else
                {
                    driveGate = core2ControlRuntime.effectiveLoraLaunchGate;
                }
                loraCmd = loraRemoteGetMotionForGate(driveGate);
            }

            memset(&ctrlSnap, 0, sizeof(ctrlSnap));
            ctrlSnap.magic = CORE2_CTRL_READY_MAGIC;
            ctrlSnap.seq = ++core2ControlRuntime.controlPublishSeq;
            ctrlSnap.replyType = (core2ControlRuntime.runState == CAR_RUN_LORA_LINKED)
                                     ? (uint8_t) CHASSIS_LINK_MSG_LORA_MOTION
                                     : (uint8_t) CHASSIS_LINK_MSG_TELEMETRY;
            ctrlSnap.status = status;
            ctrlSnap.takeoffReq = loraRemoteGetRemoteTakeoffReq(); /* 后备：cm_7_1 通常用本地新鲜值 */
            ctrlSnap.padding0 = 0u;
            ctrlSnap.teleVx = chassisSnapshot.actualSpeed.vx;
            ctrlSnap.teleVy = chassisSnapshot.actualSpeed.vy;
            ctrlSnap.teleWz = chassisSnapshot.actualSpeed.wz;
            ctrlSnap.loraCmdVx = loraCmd.vx;
            ctrlSnap.loraCmdVy = loraCmd.vy;
            ctrlSnap.loraCmdWz = loraCmd.wz;
            ctrlSnap.paramGlobalRequest =
                core2ControlRuntime.paramGlobalRequest;
            ctrlSnap.paramGlobalRequestSeq =
                core2ControlRuntime.paramGlobalRequestSequence;
            ctrlSnap.paramGlobalRequestValid =
                core2ControlRuntime.paramGlobalRequestValid;
            coreDataWriteControlToComm(&ctrlSnap);
        }
#else
        /* TUNE 调参固件：comm 仍在 cm_7_0 本地（chassisLink 真实实现）。原请求-应答遥测保留。 */
#if (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST)
        loraRemotePoll(); /* 前台 owner 接收 SDK 已解析的完整 LoRa 帧并发布业务快照 */
#endif
        chassisLinkPoll();
        if (chassisLinkCommandReceived())
        {
            chassisApplicationSnapshotStruct chassisSnapshot;
            uint8_t status = 0u;
            chassisApplicationGetSnapshot(&chassisSnapshot);
            if (chassisSnapshot.yawRateEnabled)
            {
                status |= CHASSIS_LINK_STATUS_ENABLED;
            }
            if (chassisSnapshot.attitudeFaultActive)
                status |= CHASSIS_LINK_STATUS_ATTITUDE_FAULT;
            if (chassisLinkIsAlive()) status |= CHASSIS_LINK_STATUS_LINK_OK;
            chassisLinkSendTelemetry(
                chassisSnapshot.actualSpeed.vx,
                chassisSnapshot.actualSpeed.vy,
                chassisSnapshot.actualSpeed.wz,
                status);
        }
#endif

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
        chassisMenuRenderTick(doDisplay);
#endif
#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE)
        if (doDisplay)
        {
            tuneDisplayUpdate();
        }
#endif
    }

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    /* 生产态 5 键已由 chassisMenuInputTick 接管（菜单导航 + HOME亮度快调）；lightStripKeyScan 不再挂载。
     * LoRa 前台处理(状态机/导航/显示)仅在 LoRa 激活态(模式3 源=LoRa 或 失链兜底模式4)运行，
     * 与 pitProcess0 的 loraNavControlPit500us 门控一致(FOLLOW_485/WAIT_LINK 不服务 LoRa)。 */
    if ((core2ControlRuntime.runState == CAR_RUN_LORA_LINKED) ||
        (core2ControlRuntime.runState == CAR_RUN_MODE4))
    {
        loraNavControlWhile();
    }
    /* 合并Flash保存放到本轮通信、渲染和业务处理之后，避免阻塞新按键反馈。 */
    chassisMenuServiceDeferred();
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT) || (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP)
    tuneWheelKeyScan(); /* 调参选轮态：KEY_2..5 直选 FL/FR/BL/BR，KEY_1 复位默认轮（灯条已灭）*/
#endif
}

void core2RuntimeGetSnapshot(core2RuntimeSnapshotStruct *out)
{
    if (out == 0) return;
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    uint32_t irqWasEnabled = NVIC_GetEnableIRQ(CPUIntIdx2_IRQn);
    carRunStateEnum state;
    NVIC_DisableIRQ(CPUIntIdx2_IRQn);
    __DMB();
    state = core2ControlRuntime.runState;
    out->seq = core2ControlRuntime.runStateSeq;
    out->valid = core2ControlRuntime.initReady;
    out->runState = (uint8_t) state;
    out->standalone = (state == CAR_RUN_MODE4) ? 1u : 0u;
    out->core1LinkReady = chassisLinkIsAlive();
    out->core0ViaCore1Ready = chassisLinkGetCore0Alive();
    out->commandFresh = core2ControlRuntime.commFresh;
    out->enabled = core2ControlRuntime.rs485ControlEnabled;
    out->estop = core2ControlRuntime.rs485ControlEstop;
    out->launched = core2ControlRuntime.rs485ControlLaunched;
    out->rejoin = core2ControlRuntime.rejoinActive;
    __DMB();
    if (irqWasEnabled != 0u) NVIC_EnableIRQ(CPUIntIdx2_IRQn);
#else
    out->seq = 0u;
    out->valid = 0u;
    out->runState = 0u;
    out->standalone = 0u;
    out->core1LinkReady = 0u;
    out->core0ViaCore1Ready = 0u;
    out->commandFresh = 0u;
    out->enabled = 0u;
    out->estop = 0u;
    out->launched = 0u;
    out->rejoin = 0u;
#endif
}
