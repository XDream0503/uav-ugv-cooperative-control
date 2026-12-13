/*
 * core1 核间共享内存 (cm_7_0 链路核 ↔ cm_7_1 菜单/视觉核)
 *
 * 物理区域: section .global_ram_data
 *   startAddr = 0x28001000, size = 0x2000 (core1 此段经 .map 确认空闲)
 *   保留地址须避开: mt9v03x_h_num @ 0x28006BF0, mt9v03x_w_num @ 0x28006BF2 (远离, 无冲突)
 *
 * 用途:
 *   - status 区: core0 经核间 UART 把链路、飞控和系统状态发给 cm_7_0，cm_7_1按值读取。
 *   - pose 区: core0 经核间 UART 把灯板同坐标/方向发给 core1 cm_7_0, cm_7_1 规划核读出生成车坐标误差。
 *   key/pose 均同时携带链路在线语义或用于链路在线门控。core1 内 cm_7_0→cm_7_1 单向。
 *
 * 双核 D-Cache 一致性 (Cortex-M7, cache line=32B), 照搬 core0 coreDataTransfer:
 *   写方 memcpy→SCB_CleanDCache_by_Addr；key/KVM安全快照读方最多三次双读一致校验，失败整帧清零。
 *   握手 32 位 magic 防 __no_init 上电垃圾。
 */
#ifndef _CORE_DATA_TRANSFER_H_
#define _CORE_DATA_TRANSFER_H_

#include <stddef.h>
#include <stdint.h>

#include "paramSyncMailbox.h"
#include "paramSyncGlobal.h"

#define CORE1_DATA_KEY_ADDR    (0x28001000u)
#define CORE1_DATA_READY_MAGIC (0x5A5AA5A6u)

/* cm_7_0 链路核 → cm_7_1 菜单核 (32 字节, 单 cache line)
 *   - linkUp: core0 链路在线(心跳未超时)=1; cm_7_1 据此判断远程操控可用 + 断联保护
 *   - core2LinkLost: core1 cm_7_0 观测到 RS-485↔core2 断联=1, 供 cm_7_1 HOME HUD 显示
 *   - ready: = MAGIC 表示 cm_7_0 链路核已初始化(防 __no_init 上电垃圾) */
typedef struct
{
    uint32_t ready;    /* = CORE1_DATA_READY_MAGIC */
    uint8_t linkUp;    /* 1=core0 链路在线(心跳未超时) */
    uint8_t controlActive; /* 1=core0 处于远程模式(正用按键操控 core1); 0=core0 本地模式 */
    /* core0 飞控状态(经 CORE0_STATUS 帧, 供 cm_7_1 RGB 状态灯)。cm_7_0 写 cm_7_1 读。 */
    uint8_t core0SafetyState; /* 0x00 DISARM/0x01 CLOSED_LOOP/0x02 PROTECT/0xFE ARMING/0xFF IMUFAIL */
    uint8_t core0ArmProgress; /* arming 进度 0~100 */
    uint8_t core0StatusFlags; /* UART_LINK_C0_FLAG_*: cm70Ready/velValid/targetValid/tofHealthy */
    uint8_t core0StatusValid; /* 1=已收到过 core0 CORE0_STATUS 帧(否则上面三字段无意义) */
    /* 空地系统模式 + RGB 意图(经 CORE0_STATUS sysCtrl, 供 cm_7_1 菜单显示 + rgbAnimator)。cm_7_0 写 cm_7_1 读。 */
    uint8_t core0SystemMode;  /* 空地系统模式 1/2/3(0=未设) */
    uint8_t core0RgbIntent;   /* RGB 意图码(UART_LINK_RGB_*, 供 cm_7_1 rgbAnimator) */
    uint8_t core2LinkLost;    /* 1=core1 RS-485↔core2 断联；0=在线/未判失联 */
    uint8_t core0AltReached;  /* CORE0_STATUS sysCtrl bit5；仅statusValid时有意义 */
    uint8_t padding[18];
} keyEventToMenuStruct;

typedef char coreData_keyEvent_size_assert[(sizeof(keyEventToMenuStruct) == 32u) ? 1 : -1];
typedef char coreData_keyEvent_align_assert[((CORE1_DATA_KEY_ADDR % 32u) == 0u) ? 1 : -1];

/* cm_7_0 调用: 写按键事件/链路状态 (Clean) */
void coreDataWriteKeyEvent(const keyEventToMenuStruct* src);
/* cm_7_1 调用: 读按键事件/链路状态 (Invalidate) */
void coreDataReadKeyEvent(keyEventToMenuStruct* dst);
/* 事务读：成功返回1；连续三轮读碰撞时返回0且不修改dst。 */
uint8_t coreDataTryReadKeyEvent(keyEventToMenuStruct* dst);

/* ============================================================
 * core0 位姿区: cm_7_0 链路核 → cm_7_1 规划/显示核
 *   cm_7_0 收 CORE0_POSE 帧后写本区；cm_7_1 规划核按 epoch/flags 与 heading 置信度分别锁存/保持。
 *   地址接在 keyEventRegion 后一个 cache line, 与 planRegion 保持大间隔。
 * ============================================================ */
#define CORE1_DATA_C0POSE_ADDR  (0x28001020u)
#define CORE1_DATA_KVM_STATUS_ADDR  (0x28001040u)
#define CORE1_DATA_KVM_INGRESS_ADDR (0x28001060u)
#define CORE1_DATA_PARAM_GLOBAL_REQUEST_ADDR (0x28001080u)
#define CORE1_DATA_PARAM_GLOBAL_STATE_ADDR   (0x280010A0u)
#define CORE1_DATA_PARAM_OBSERVER3_ADDR      (0x280010C0u)
#define CORE1_DATA_PARAM_OBSERVER4_ADDR      (0x280010E0u)
#define CORE1_DATA_PLAN_ADDR    (0x28001100u)
#define CORE1_C0POSE_READY_MAGIC (0xA55A5AA5u)

typedef struct
{
    uint32_t magic;          /* = CORE1_C0POSE_READY_MAGIC */
    uint32_t seq32;          /* core1 本地接收 CORE0_POSE 帧计数，每帧 +1 */
    uint8_t  poseEpoch;      /* core0 链路初始化 epoch，变更即清旧锁存 */
    uint8_t  confidenceQ8;   /* core0 方向置信度 Q0.8 */
    uint8_t  flags;          /* UART_LINK_POSE_FLAG_* */
    uint8_t  uartSeq;        /* 原始 CORE0_POSE 帧 seq，调试用 */
    uint16_t xQ8;            /* core0 灯板 X，同坐标 Q8.8 */
    uint16_t yQ8;            /* core0 灯板 Y，同坐标 Q8.8 */
    float    orientationRad; /* core0 灯板方向 rad */
    uint32_t padding[3];
} core0PoseToVisionStruct;

typedef char coreData_c0pose_size_assert[(sizeof(core0PoseToVisionStruct) == 32u) ? 1 : -1];
typedef char coreData_c0pose_align_assert[((CORE1_DATA_C0POSE_ADDR % 32u) == 0u) ? 1 : -1];
typedef char coreData_c0pose_after_key_assert[(CORE1_DATA_KEY_ADDR + sizeof(keyEventToMenuStruct) <= CORE1_DATA_C0POSE_ADDR) ? 1 : -1];
typedef char coreData_plan_after_c0pose_assert[(CORE1_DATA_C0POSE_ADDR + sizeof(core0PoseToVisionStruct) <= CORE1_DATA_PLAN_ADDR) ? 1 : -1];

/* cm_7_1 KVM router → cm_7_0 UART owner。 */
typedef struct
{
    uint32_t magic;
    uint32_t routerSession;
    uint32_t targetSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t ackEventSeq;
    uint16_t core3AgeMs;
    uint8_t target;
    uint8_t activeTarget;
    uint8_t menuStates;
    uint8_t flags;
    uint8_t ackResult;
    uint8_t paramTargetMask; /* cm7_1实时确认的 Core1/Core3/Core4 参数能力位。 */
} core1KvmStatusStruct;

/* cm_7_0 UART owner → cm_7_1 KVM router。 */
typedef struct
{
    uint32_t magic;
    uint32_t targetSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t eventSeq;
    uint32_t leaseMs;
    uint32_t updateSeq;
    uint8_t target;
    uint8_t keyId;
    uint8_t keyState;
    uint8_t flags;
} core1KvmIngressStruct;

#define CORE1_KVM_INGRESS_CONTROL_VALID (1u << 0)
#define CORE1_KVM_INGRESS_EVENT_VALID   (1u << 1)
#define CORE1_KVM_INGRESS_EVENT_EDGE    (1u << 2)

typedef char coreData_kvm_status_size_assert[(sizeof(core1KvmStatusStruct) == 32u) ? 1 : -1];
typedef char coreData_kvm_ingress_size_assert[(sizeof(core1KvmIngressStruct) == 32u) ? 1 : -1];
typedef char coreData_kvm_status_align_assert[((CORE1_DATA_KVM_STATUS_ADDR % 32u) == 0u) ? 1 : -1];
typedef char coreData_kvm_ingress_align_assert[((CORE1_DATA_KVM_INGRESS_ADDR % 32u) == 0u) ? 1 : -1];
typedef char coreData_kvm_status_after_pose_assert[(CORE1_DATA_C0POSE_ADDR + sizeof(core0PoseToVisionStruct) <= CORE1_DATA_KVM_STATUS_ADDR) ? 1 : -1];
typedef char coreData_kvm_ingress_after_status_assert[(CORE1_DATA_KVM_STATUS_ADDR + sizeof(core1KvmStatusStruct) <= CORE1_DATA_KVM_INGRESS_ADDR) ? 1 : -1];
typedef char coreData_plan_after_kvm_ingress_assert[(CORE1_DATA_KVM_INGRESS_ADDR + sizeof(core1KvmIngressStruct) <= CORE1_DATA_PLAN_ADDR) ? 1 : -1];

#define CORE1_PARAM_GLOBAL_MAGIC (0x50474C42u)
#define CORE1_PARAM_OBSERVER_MAGIC (0x504F4252u)
#define CORE1_PARAM_OBSERVER_FLAG_READY         (1u << 0)
#define CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID (1u << 1)
#define CORE1_PARAM_OBSERVER_ALLOWED_FLAGS \
    (CORE1_PARAM_OBSERVER_FLAG_READY | CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID)
typedef struct
{
    uint32_t magic;
    paramSyncGlobalRequest value;
    uint8_t padding[16];
} core1ParamGlobalRequestStruct;
typedef struct
{
    uint32_t magic;
    paramSyncGlobalState value;
} core1ParamGlobalStateStruct;
/* cm_7_1 Observer UART owner -> cm_7_0 gateway。每个来源独占一个 cache
 * line，发布链路能力新鲜度及尚未被协调器确认的板端请求。 */
typedef struct
{
    uint32_t magic;
    uint32_t producerBootGeneration;
    uint32_t publishSequence;
    uint32_t peerSession;
    paramSyncGlobalRequest request;
    uint8_t source;
    uint8_t flags;
    uint8_t reserved[2];
} core1ParamObserverBridgeStruct;
typedef char coreData_param_global_request_size_assert[(sizeof(core1ParamGlobalRequestStruct) == 32u) ? 1 : -1];
typedef char coreData_param_global_state_size_assert[(sizeof(core1ParamGlobalStateStruct) == 32u) ? 1 : -1];
typedef char coreData_param_observer_size_assert[(sizeof(core1ParamObserverBridgeStruct) == 32u) ? 1 : -1];
typedef char coreData_param_global_request_align_assert[((CORE1_DATA_PARAM_GLOBAL_REQUEST_ADDR & 31u) == 0u) ? 1 : -1];
typedef char coreData_param_global_state_align_assert[((CORE1_DATA_PARAM_GLOBAL_STATE_ADDR & 31u) == 0u) ? 1 : -1];
typedef char coreData_param_observer3_align_assert[((CORE1_DATA_PARAM_OBSERVER3_ADDR & 31u) == 0u) ? 1 : -1];
typedef char coreData_param_observer4_align_assert[((CORE1_DATA_PARAM_OBSERVER4_ADDR & 31u) == 0u) ? 1 : -1];
typedef char coreData_param_global_after_kvm_assert[((CORE1_DATA_KVM_INGRESS_ADDR + sizeof(core1KvmIngressStruct)) <= CORE1_DATA_PARAM_GLOBAL_REQUEST_ADDR) ? 1 : -1];
typedef char coreData_param_observer3_after_state_assert[((CORE1_DATA_PARAM_GLOBAL_STATE_ADDR + sizeof(core1ParamGlobalStateStruct)) <= CORE1_DATA_PARAM_OBSERVER3_ADDR) ? 1 : -1];
typedef char coreData_param_observer4_after_observer3_assert[((CORE1_DATA_PARAM_OBSERVER3_ADDR + sizeof(core1ParamObserverBridgeStruct)) <= CORE1_DATA_PARAM_OBSERVER4_ADDR) ? 1 : -1];
typedef char coreData_param_observer_before_plan_assert[((CORE1_DATA_PARAM_OBSERVER4_ADDR + sizeof(core1ParamObserverBridgeStruct)) <= CORE1_DATA_PLAN_ADDR) ? 1 : -1];

static inline uint8_t coreDataParamObserverBridgeIsValid(
    const core1ParamObserverBridgeStruct *value)
{
    uint8_t requestValid;
    if (value == 0 || value->magic != CORE1_PARAM_OBSERVER_MAGIC ||
        value->producerBootGeneration == 0u || value->publishSequence == 0u ||
        (value->source != 3u && value->source != 4u) ||
        (value->flags & (uint8_t) ~CORE1_PARAM_OBSERVER_ALLOWED_FLAGS) != 0u ||
        value->reserved[0] != 0u || value->reserved[1] != 0u)
        return 0u;
    requestValid = (uint8_t) ((value->flags &
        CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID) != 0u);
    if ((value->flags & CORE1_PARAM_OBSERVER_FLAG_READY) != 0u)
    {
        if (value->peerSession == 0u) return 0u;
    }
    else if (value->peerSession != 0u || requestValid != 0u)
        return 0u;
    if (requestValid != 0u)
        return (uint8_t) (paramSyncGlobalRequestIsValid(&value->request) != 0u &&
            value->request.origin == value->source);
    return (uint8_t) (value->request.producerBootGeneration == 0u &&
        value->request.sequence == 0u && value->request.origin == 0u &&
        value->request.action == 0u && value->request.slot == 0u &&
        value->request.reserved == 0u);
}

void coreDataWriteParamGlobalRequest(const paramSyncGlobalRequest *src);
uint8_t coreDataTryReadParamGlobalRequest(paramSyncGlobalRequest *dst);
void coreDataWriteParamGlobalState(const paramSyncGlobalState *src);
uint8_t coreDataTryReadParamGlobalState(paramSyncGlobalState *dst);

void coreDataWriteParamObserverBridge(
    const core1ParamObserverBridgeStruct *src);
uint8_t coreDataTryReadParamObserverBridge(uint8_t source,
    core1ParamObserverBridgeStruct *dst);

void coreDataWriteKvmStatus(const core1KvmStatusStruct* src);
uint8_t coreDataTryReadKvmStatus(core1KvmStatusStruct* dst);
void coreDataWriteKvmIngress(const core1KvmIngressStruct* src);
void coreDataReadKvmIngress(core1KvmIngressStruct* dst);

/* cm_7_0 调用: 写 core0 位姿快照 (Clean) */
void coreDataWriteCore0Pose(const core0PoseToVisionStruct* src);
/* cm_7_1 调用: 读 core0 位姿快照 (Invalidate) */
void coreDataReadCore0Pose(core0PoseToVisionStruct* dst);
uint8_t coreDataTryReadCore0Pose(core0PoseToVisionStruct* dst);

/* ============================================================
 * 反向区: cm_7_1 规划核(beaconNavigator) → cm_7_0 链路核(派发)
 *   cm_7_1 把选中信标算出的统一运动意图 vx/vy/wz 写本区, cm_7_0 读出后按空地系统
 *   模式派发: 模式2 → RS-485(MSG_COMMAND) 给 core2 执行 + MOTION 帧抄送 core0 前馈。
 *   方向与 keyEventRegion 相反(cm_7_1 单写 Clean, cm_7_0 单读 Invalidate)。
 *   地址另起一 cache line, 与 32B 的 keyEventRegion(0x28001000) 无重叠。
 * ============================================================ */
#define CORE1_PLAN_READY_MAGIC (0xA5A55A5Cu)
typedef enum
{
    CORE1_PLAN_STATE_IDLE = 0u,
    CORE1_PLAN_STATE_TRACK = 2u,
    CORE1_PLAN_STATE_STARTUP_FORWARD = 3u,
    CORE1_PLAN_STATE_SEARCH = 4u
} core1PlanStateEnum;

typedef enum
{
    CORE1_PLAN_SOURCE_NONE = 0u,
    CORE1_PLAN_SOURCE_CORE1 = 1u,
    CORE1_PLAN_SOURCE_CORE3 = 3u,
    CORE1_PLAN_SOURCE_CORE4 = 4u
} core1PlanSourceEnum;

static inline uint8_t core1PlanStateSourceValid(uint8_t state,
    uint8_t sourceId)
{
    if (state == CORE1_PLAN_STATE_TRACK)
    {
        return (uint8_t) ((sourceId == CORE1_PLAN_SOURCE_CORE1) ||
            (sourceId == CORE1_PLAN_SOURCE_CORE3) ||
            (sourceId == CORE1_PLAN_SOURCE_CORE4));
    }
    return (uint8_t) (((state == CORE1_PLAN_STATE_IDLE) ||
        (state == CORE1_PLAN_STATE_STARTUP_FORWARD) ||
        (state == CORE1_PLAN_STATE_SEARCH)) &&
        (sourceId == CORE1_PLAN_SOURCE_NONE));
}

static inline uint8_t core1PlanYawAllowed(uint8_t state, uint8_t sourceId)
{
    return (uint8_t) (((state == CORE1_PLAN_STATE_SEARCH) &&
        (sourceId == CORE1_PLAN_SOURCE_NONE)) ||
        ((state == CORE1_PLAN_STATE_TRACK) &&
         ((sourceId == CORE1_PLAN_SOURCE_CORE3) ||
          (sourceId == CORE1_PLAN_SOURCE_CORE4))));
}

typedef enum
{
    REQUIRED_VISION_FAULT_NONE = 0u,
    REQUIRED_VISION_FAULT_CAMERA = 1u,
    REQUIRED_VISION_FAULT_LINK = 2u,
    REQUIRED_VISION_FAULT_BRIDGE = 3u,
    REQUIRED_VISION_FAULT_PROTOCOL = 4u,
    REQUIRED_VISION_FAULT_CONFIG = 5u,
    REQUIRED_VISION_FAULT_CALIBRATION = 6u,
    REQUIRED_VISION_FAULT_POSE = 7u
} requiredVisionFaultClassEnum;

#define REQUIRED_VISION_SOURCE_NONE  (0u)
#define REQUIRED_VISION_SOURCE_CORE0 (1u)
#define REQUIRED_VISION_SOURCE_CORE1 (2u)
#define REQUIRED_VISION_SOURCE_CORE3 (3u)
#define REQUIRED_VISION_SOURCE_CORE4 (4u)

/* cm_7_1 规划核 → cm_7_0 链路核 (64 字节, 2 cache line)
 *   - magic: = CORE1_PLAN_READY_MAGIC 表示规划核已写过(防 __no_init 上电垃圾)
 *   - seq:   每次规划更新 +1, cm_7_0 据 seq 变化判数据新鲜(超时无变化→零速)
 *   - state: beaconNavigatorStateEnum (0 IDLE/2 TRACK/3 首灯前等待或直行/4 SEARCH)
 *   - valid: 1=vx/vy/wz 可下发; 0=应作零速处理
 *   - target / err 字段: 观测量(供 cm_7_1 上屏 + 调试), targetX/Y/Size 为continuity控制点/面积；
 *     EdgeHold时targetSize为最后目标面积，不一定来自当前fresh观测。
 *     cm_7_0 派发读取state/sourceId/valid/vx/vy/wz并对TRACK yaw二次门控。 */
typedef struct
{
    uint32_t magic;       /* = CORE1_PLAN_READY_MAGIC */
    uint32_t seq;         /* 规划更新边沿计数 */
    uint8_t  state;       /* 运动调度状态机当前态 */
    uint8_t  valid;       /* 1=运动意图有效可下发 */
    uint8_t  beaconCount; /* 当前确认信标数(观测) */
    uint8_t  sourceId;    /* TRACK来源：1=C1、3=C3、4=C4；其他状态为0 */
    uint16_t targetX;     /* continuity 控制点 X(实测或保持) */
    uint16_t targetY;     /* continuity 控制点 Y(实测或保持) */
    uint16_t targetSize;  /* continuity 目标面积 */
    uint16_t padding1;
    float    errX;        /* 像素误差 X(观测) */
    float    errY;        /* 像素误差 Y(观测) */
    float    vx;          /* 规划输出: 前向速度意图 */
    float    vy;          /* 规划输出: 横向速度意图 */
    float    wz;          /* 规划输出: 偏航角速度意图 */
    /* 运行时派发控制（cm_7_1 从 visionParams 填, cm_7_0 派发门控用；取代原编译期宏）。 */
    uint8_t  dispatchEnable;  /* 1=允许模式2下发运动(总开关) */
    uint8_t  motionUnlocked;  /* 模式2本次altReached episode已通过启动门 */
    uint16_t planTimeoutMs;   /* cm_7_0 判规划 seq 新鲜度超时(ms) */
    uint8_t  requiredVisionFault;
    uint8_t  startupPhase;    /* takeoffMotionPhaseEnum，仅Core1双核内部观测 */
    uint8_t  beaconSearching; /* 1=continuity正在寻灯 */
    uint8_t  beaconSearchTimedOut; /* 1=当前寻灯episode已超时 */
    uint32_t takeoffMotionEpoch;    /* 每次模式2 altReached新episode递增 */
    uint32_t publishGeneration;     /* 共享区奇偶事务代数；调用方不赋值 */
    uint8_t  faultSource;
    uint8_t  faultClass;
    uint8_t  poseStage;
    uint8_t  paddingTail;
    uint32_t producerBootGeneration; /* cm_7_1启动代次；先于seq判新鲜，0非法 */
} planToLinkStruct;

/* 跨核运动计划的完整派发语义。除state/source结构合法外，还要求valid为精确1，
 * 并按状态限制不应出现的运动轴，防止共享区损坏后把非法平移或yaw送到底盘。 */
static inline uint8_t core1PlanMotionSemanticsValid(
    const planToLinkStruct *plan)
{
    if ((plan == 0) || (plan->valid != 1u) ||
        (core1PlanStateSourceValid(plan->state, plan->sourceId) == 0u) ||
        (plan->state == CORE1_PLAN_STATE_IDLE))
    {
        return 0u;
    }
    if (plan->state == CORE1_PLAN_STATE_SEARCH)
    {
        return (uint8_t) ((plan->vx == 0.0f) && (plan->vy == 0.0f));
    }
    if (plan->state == CORE1_PLAN_STATE_STARTUP_FORWARD)
    {
        return (uint8_t) ((plan->vy == 0.0f) && (plan->wz == 0.0f));
    }
    if ((plan->state == CORE1_PLAN_STATE_TRACK) &&
        (plan->sourceId == CORE1_PLAN_SOURCE_CORE1))
    {
        return (uint8_t) (plan->wz == 0.0f);
    }
    return 1u;
}

/* cm7_0派发语义提取器：调用前仍须完成三轴有限数/幅值门；这里把任何
 * state/source/valid/轴语义冲突归零，合法计划仍对yaw做来源白名单。 */
static inline uint8_t core1PlanExtractMotion(const planToLinkStruct *plan,
    float *vx, float *vy, float *wz)
{
    if ((vx == 0) || (vy == 0) || (wz == 0)) return 0u;
    *vx = *vy = *wz = 0.0f;
    if (core1PlanMotionSemanticsValid(plan) == 0u) return 0u;
    *vx = plan->vx;
    *vy = plan->vy;
    *wz = core1PlanYawAllowed(plan->state, plan->sourceId) ? plan->wz : 0.0f;
    return 1u;
}

/* 跨核 ABI 固定 64 字节（两核 cm_7_0/cm_7_1 须同步烧录同一布局）。改字段务必守住 64B。 */
typedef char coreDataTransfer_planToLink_size_assert[(sizeof(planToLinkStruct) == 64u) ? 1 : -1];
typedef char coreDataTransfer_plan_source_offset_assert[
    (offsetof(planToLinkStruct, sourceId) == 11u) ? 1 : -1];
typedef char coreDataTransfer_plan_vx_offset_assert[
    (offsetof(planToLinkStruct, vx) == 28u) ? 1 : -1];
typedef char coreDataTransfer_plan_wz_offset_assert[
    (offsetof(planToLinkStruct, wz) == 36u) ? 1 : -1];

/* cm_7_1 调用: 写规划运动意图 (Clean) */
uint32_t coreDataGetPlanBootGeneration(void);
void coreDataWritePlan(const planToLinkStruct* src);
/* cm_7_0 调用: 读规划运动意图 (Invalidate) */
uint8_t coreDataReadPlan(planToLinkStruct* dst);

typedef char coreData_plan_before_param_sync_assert[
    ((CORE1_DATA_PLAN_ADDR + sizeof(planToLinkStruct)) <=
        PARAM_SYNC_MAILBOX_REGION_ADDR) ? 1 : -1];
typedef char coreData_param_sync_region_end_assert[
    ((PARAM_SYNC_MAILBOX_REGION_ADDR + PARAM_SYNC_MAILBOX_REGION_BYTES) <=
        0x28002000u) ? 1 : -1];

#endif  /* _CORE_DATA_TRANSFER_H_ */
