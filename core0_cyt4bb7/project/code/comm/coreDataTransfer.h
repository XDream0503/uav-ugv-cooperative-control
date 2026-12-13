/*
 * 核间共享内存 (cm_7_0 飞控 ↔ cm_7_1 视觉)
 *
 * 物理区域: section .global_ram_data
 *   startAddr = 0x28001000, size = 0x2000 (0x28001000 ~ 0x28002FFF)
 *   保留地址须避开: mt9v03x_h_num @ 0x28006BF0, mt9v03x_w_num @ 0x28006BF2
 *
 * 双核 D-Cache 一致性约定 (Cortex-M7, cache line = 32 字节):
 *   - 两个传输方向放在各自独立、32 字节对齐、互不共享 cache line 的区域,
 *     避免 false-sharing (一核 clean 把另一核刚写的字节冲掉)。
 *   - 写方: memcpy 进共享区 → SCB_CleanDCache_by_Addr (把脏行刷回 RAM)。
 *   - 读方: SCB_InvalidateDCache_by_Addr (丢弃过期缓存) → memcpy 出。
 *   - 握手用 32 位 magic (CORE_DATA_READY_MAGIC), 防 __no_init 上电垃圾误判。
 *
 *   visionToFlight @ 0x28001000 (cm_7_1 写, cm_7_0 读)
 *   flightToVision @ 0x28001100 (cm_7_0 写, cm_7_1 读)   两区相距 256B, 绝不共享 line
 */
#ifndef CORE_DATA_TRANSFER_H
#define CORE_DATA_TRANSFER_H

#include <stdint.h>

#include "flightParams.h"
#include "paramSyncMailbox.h"
#include "paramSyncGlobal.h"

#define CORE_DATA_VISION_ADDR (0x28001000u)
#define CORE_DATA_FLIGHT_ADDR (0x28001100u)
#define CORE_DATA_KVM_STATUS_ADDR (0x28001140u)
#define CORE_DATA_PARAM_GLOBAL_STATE_ADDR   (0x28001160u)
#define CORE_DATA_PARAM_GLOBAL_REQUEST_ADDR (0x28001180u)
#define CORE_DATA_FLIGHT_MARKER_ADDR         (0x280011C0u)
#define CORE_DATA_PARAM_ADDR  (0x28001200u)
/* 0x28001300 不可用: paramRegion(paramToFlightStruct≈448B)从 0x28001200 起跨过该 256B 边界,
 * 故 ^ 灯板视觉调试快照另起 0x28001400(paramRegion 止于 ~0x280013C0, 独立 cache line, 编译期断言守护)。 */
#define CORE_DATA_VISDBG_ADDR (0x28001400u)
#define CORE_DATA_READY_MAGIC (0x5A5AA5A6u)

#define CORE0_FAULT_REASON_NONE              (0u)
#define CORE0_FAULT_REASON_PROTECT_ATTITUDE  (1u)
#define CORE0_FAULT_REASON_LAND_C1_LINK      (2u)
#define CORE0_FAULT_REASON_LAND_C2_LINK      (3u)
#define CORE0_FAULT_REASON_REQUIRED_VISION   (4u)
#define CORE0_FAULT_REASON_LAND_LORA_MODE3   (5u)
#define CORE0_FAULT_REASON_LAND_LORA_MODE2   (6u)
#define CORE0_FAULT_REASON_LAND_TOF_FAILSAFE (7u)
#define CORE0_FAULT_REASON_LAND_C2_ATTITUDE  (8u)
#define CORE0_FAULT_REASON_VISION_FLAG       (0x80u)
#define CORE0_FAULT_REASON_VISION(source, faultClass) \
    ((uint8_t) (CORE0_FAULT_REASON_VISION_FLAG | (((source) & 0x07u) << 3) | ((faultClass) & 0x07u)))
#define CORE0_FAULT_REASON_VISION_SOURCE(reason) ((uint8_t) (((reason) >> 3) & 0x07u))
#define CORE0_FAULT_REASON_VISION_CLASS(reason)  ((uint8_t) ((reason) & 0x07u))

/* cm_7_0 飞控 safetyState 跨核约定的非枚举值（区别于枚举 0=DISARM/1=CLOSED_LOOP/2=PROTECTED）：
 * cm_7_0 写、cm_7_1 菜单读，单一真相源（消除两 TU 各自硬编码 0xFE/0xFF）。 */
#define FLIGHT_SAFETY_TOF_INIT (0xFDu) /* ToF 上电复位与初始化重试中 */
#define FLIGHT_SAFETY_ARMING   (0xFEu) /* arming 进行中（ESC 上电阻塞期）*/
#define FLIGHT_SAFETY_IMUFAIL  (0xFFu) /* IMU 初始化失败挂起 */

/* flightToVision.systemPhase：运行owner裁决，菜单只读显示。 */
#define CORE_UX_PHASE_LINK_WAIT  (2u)
#define CORE_UX_PHASE_HOME       (3u)
#define CORE_UX_PHASE_REJOIN     (4u)
#define CORE_UX_PHASE_STANDALONE (5u)

/* 启动健康清单位。failedMask 只记录具有可靠返回值的初始化失败；void 型 SDK
 * 只能进入 unverifiedMask，禁止伪造成 FAIL。两核各自填本地位后由屏幕 owner 合并。 */
#define CORE0_INIT_FAIL_IMU          (0x01u)
#define CORE0_INIT_FAIL_TOF          (0x02u)
#define CORE0_INIT_FAIL_OPTICAL_FLOW (0x04u)
#define CORE0_INIT_FAIL_CAMERA       (0x08u)

/* cm_7_1 视觉 → cm_7_0 飞控 (32 字节, 单 cache line) */
typedef struct
{
    float visionErrX;          /* 像素误差 X (目标中点可调), 已乘极性 */
    float visionErrY;          /* 像素误差 Y */
    float visionYawErr;        /* ^ 朝向误差 (rad, wrapToPi), 已乘极性 */
    uint8_t visionTargetValid; /* 1=锁定有效, 0=丢失 */
    uint8_t padding0[3];
    uint32_t cm71Ready; /* = CORE_DATA_READY_MAGIC 表示 cm_7_1 初始化完成 */
    uint32_t visionSeq; /* 每发布一帧 +1，cm_7_0 据此判新鲜度（陈旧则弃用误差） */
    float visionVelX;   /* 原始质心按实测帧间隔差分后的低通速度 X (px/s)，已乘极性 */
    float visionVelY;   /* 原始质心按实测帧间隔差分后的低通速度 Y (px/s)，已乘极性 */
} visionToFlightStruct;

/* cm_7_0 飞控 → cm_7_1 视觉 (64 字节, 2 cache line; 调试显示用) */
typedef struct
{
    float pitch;         /* rad */
    float roll;          /* rad */
    float yaw;           /* rad */
    float altMm;         /* 定高距离 mm */
    float baseThr;       /* 基准油门 % */
    float motorPct[4];   /* FL/FR/BL/BR 油门 % */
    uint8_t safetyState; /* 安全状态机枚举 */
    uint8_t armProgress; /* arming 进度 0~100 */
    uint8_t tofHealthy;  /* = altitudeHoldIsHealthy()：1=链路活&&测距可信&&突变保护未悬挂(可发车)；
                          * 0 覆盖 init 失败/无效 range_status/距离越界/突变悬挂/链路失活 */
    uint8_t startupStateValid; /* 1=ARMING/TOF_INIT 启动状态有效；不等价于最终初始化完成 */
    uint32_t cm70Ready; /* = CORE_DATA_READY_MAGIC 表示 cm_7_0 初始化完成 */
    /* 速度观测器状态（KF 机体水平航向系 m/s，发车页显示），保持64B/2 cache line。 */
    float velX;         /* KF 前向速度 m/s（axis[0]） */
    float velY;         /* KF 右向速度 m/s（axis[1]） */
    uint8_t velValid;   /* 1=KF 估计可信（velocityEstimatorIsValid） */
    uint8_t padding1[3];
    uint8_t core1LinkUp;   /* 远程菜单: 1=core1 核间链路在线(cm_7_0 crossCoreLink 心跳未超时)，供 cm_7_1 菜单断联保护/禁发车 */
    uint8_t core2LinkLost; /* 1=core1 已报告 RS-485↔core2 断联；供 cm_7_1 发车页显示/禁发车 */
    uint8_t requiredVisionFault; /* 1=Core1报告任一必需视觉故障 */
    uint8_t systemPhase;   /* 2=LINK_WAIT 3=HOME 4=REJOIN 5=STANDALONE */
    uint8_t primaryReason; /* 0=READY 1=C1 2=C2 3=VISION 4=C2 ATT */
    uint8_t initFailedMask;     /* CORE0_INIT_FAIL_*，cm_7_0 可观测失败 */
    uint8_t initUnverifiedMask; /* 无可靠自检的活动外设；只显示 CHECK */
    uint8_t latchedFaultReason; /* CORE0_FAULT_REASON_*；cm_7_0 首因锁存，K5 ACK 清除 */
} flightToVisionStruct;

typedef char coreData_flightToVision_size_assert[(sizeof(flightToVisionStruct) == 64u) ? 1 : -1];

/* cm_7_0 链路核 → cm_7_1 菜单核：独立 KVM 状态 cache line。 */
typedef struct
{
    uint32_t magic;
    uint32_t targetSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t ackEventSeq;
    uint32_t statusSeq;
    uint16_t core3AgeMs;
    uint8_t target;
    uint8_t activeTarget;
    uint8_t menuStates;
    uint8_t flags;
    uint8_t ackResult;
} kvmStatusToMenuStruct;

typedef char coreData_kvm_status_size_assert[(sizeof(kvmStatusToMenuStruct) == 32u) ? 1 : -1];
typedef char coreData_kvm_status_align_assert[((CORE_DATA_KVM_STATUS_ADDR % 32u) == 0u) ? 1 : -1];
typedef char coreData_kvm_status_after_flight_assert[(CORE_DATA_FLIGHT_ADDR + sizeof(flightToVisionStruct) <= CORE_DATA_KVM_STATUS_ADDR) ? 1 : -1];

#define CORE_DATA_PARAM_GLOBAL_MAGIC (0x50474C42u)
typedef struct
{
    uint32_t magic;
    paramSyncGlobalState value;
} coreDataParamGlobalStateStruct;
typedef struct
{
    uint32_t magic;
    paramSyncGlobalRequest value;
    uint8_t padding[16];
} coreDataParamGlobalRequestStruct;
typedef char coreData_param_global_state_size_assert[(sizeof(coreDataParamGlobalStateStruct) == 32u) ? 1 : -1];
typedef char coreData_param_global_request_size_assert[(sizeof(coreDataParamGlobalRequestStruct) == 32u) ? 1 : -1];
typedef char coreData_param_global_state_align_assert[((CORE_DATA_PARAM_GLOBAL_STATE_ADDR & 31u) == 0u) ? 1 : -1];
typedef char coreData_param_global_request_align_assert[((CORE_DATA_PARAM_GLOBAL_REQUEST_ADDR & 31u) == 0u) ? 1 : -1];
typedef char coreData_param_global_after_kvm_assert[
    ((CORE_DATA_KVM_STATUS_ADDR + sizeof(kvmStatusToMenuStruct)) <=
        CORE_DATA_PARAM_GLOBAL_STATE_ADDR) ? 1 : -1];
typedef char coreData_param_global_state_before_request_assert[
    ((CORE_DATA_PARAM_GLOBAL_STATE_ADDR + sizeof(coreDataParamGlobalStateStruct)) <=
        CORE_DATA_PARAM_GLOBAL_REQUEST_ADDR) ? 1 : -1];

/* flightToVision跨两条cache line，独立marker提供odd/even发布事务。 */
typedef struct
{
    uint32_t magic;
    uint32_t reserved;
    uint32_t generation;
    uint8_t padding[20];
} coreDataFlightMarkerStruct;
typedef char coreData_flight_marker_size_assert[(sizeof(coreDataFlightMarkerStruct) == 32u) ? 1 : -1];
typedef char coreData_flight_marker_align_assert[((CORE_DATA_FLIGHT_MARKER_ADDR & 31u) == 0u) ? 1 : -1];
typedef char coreData_flight_marker_after_param_global_assert[
    ((CORE_DATA_PARAM_GLOBAL_REQUEST_ADDR + sizeof(coreDataParamGlobalRequestStruct)) <=
        CORE_DATA_FLIGHT_MARKER_ADDR) ? 1 : -1];
typedef char coreData_flight_marker_before_param_assert[
    ((CORE_DATA_FLIGHT_MARKER_ADDR + sizeof(coreDataFlightMarkerStruct)) <=
        CORE_DATA_PARAM_ADDR) ? 1 : -1];

/* cm_7_1 菜单 → cm_7_0 飞控 (参数热重载 + 指令通道) @ 0x28001200
 *   - params: 全量飞控参数，cm_7_0 在 paramSeq 变化时整块 apply 热重载
 *   - paramSeq: 参数 dirty 计数器，cm_7_1 每次下发参数 +1
 *   - cmdLaunchSeq: 发车指令边沿计数器，cm_7_0 检测增量触发起控
 *   - cmdStandbySeq: 回待机指令边沿计数器，cm_7_0 检测增量触发 CLOSED_LOOP→DISARMED
 *   - cmdClearSeq: 清空/恢复默认指令边沿计数器（参数已在 params 内回默认）
 *   - cm71BootEpoch: cm_7_1 每次启动由共享区上一帧 cm71BootEpoch+1 派生（共享区跨 cm_7_1
 *     复位保留，故单调递增，每次复位必不同）。cm_7_0 据"epoch 变化 或 任一 seq 相对 last
 *     回退"判定对端复位，只重同步 lastParamSeq/lastCmd*Seq，绝不产生发车/热重载，杜绝
 *     cm_7_1 重启把计数器回退(N→0)被误判成新边沿（会清突变悬挂 + 误恢复闭环）。
 *   - cm71ParamReady: 由共享区owner写入的奇偶事务token；调用方不得自行赋值或解释
 * 单向 (cm_7_1 写 / cm_7_0 读)，整块 clean/invalidate。注意这不是硬件原子事务：本结构
 * 跨多 cache line，cm_7_0 读到的是某次写之后的一致快照（写方整块 clean、读方整块
 * invalidate），靠 epoch/seq 边沿与回退判据防误触发，而非依赖单拍原子性。
 * 起始 0x28001200 与 flightToVision(0x28001100) 相距 256B，独立 cache line。 */
typedef struct
{
    flightParamsStruct params;
    uint32_t paramSeq;
    uint32_t cmdLaunchSeq;
    uint32_t cmdStandbySeq;
    uint32_t cmdClearSeq;
    uint32_t cm71BootEpoch;
    uint32_t cm71ParamReady;    /* 私有事务token；仅coreDataTransfer读写 */
    uint32_t kvmRouteEpoch;      /* 每次切目标递增；旧 route 的事件/ACK 自动失效 */
    uint32_t kvmEventSeq;        /* 当前 route 内事件序号，0=尚无事件 */
    uint8_t  kvmTarget;          /* 0=Core0, 1=Core1, 3=Core3 */
    uint8_t  kvmKeyId;           /* 0..4 = K1..K5 */
    uint8_t  kvmKeyState;        /* menuKeyStateEnum: 1=SHORT 2=LONG */
    uint8_t  kvmFlags;           /* bit0=本 route 有待确认事件 */
} paramToFlightStruct;

typedef char coreData_flight_params_size_assert[(sizeof(flightParamsStruct) == 420u) ? 1 : -1];
typedef char coreData_param_to_flight_size_assert[(sizeof(paramToFlightStruct) == 456u) ? 1 : -1];

/* cm_7_1 视觉 → cm_7_0 (^ 灯板轮廓快照, 单向) @ 0x28001400
 *   cm_7_1 每帧从chevronDetector写本区；cm_7_0用于Policy事实与Core0 Pose，不连接串口调试输出。
 *   结构跨两条cache line，写方以magic BUSY→payload→READY两阶段提交；读方还校验前后seq，
 *   TryRead碰撞失败不得修改last-good。seq每个已提交帧+1并跳过0。
 *   与 paramRegion(0x28001200)独立 cache line, 无 false-sharing。字段布局按 4 字节对齐(padding0 补 selectedSize 后空隙)。 */
typedef struct
{
    uint32_t magic; /* = CORE_DATA_READY_MAGIC 表示 cm_7_1 已写过 */
    uint32_t seq;   /* 每个已提交帧+1并跳过0；同时参与事务一致性确认 */
    uint8_t  trackingState;  /* OM_TRACK_SEARCHING/ACQUIRING/LOCKED/LOST_HOLDING */
    uint8_t  contourCount;   /* 有效闭合轮廓数 */
    uint8_t  selectedIndex;  /* 选中轮廓索引 */
    uint8_t  targetLost;     /* 1=目标本体丢失(无候选/Hu超阈/触边) */
    uint16_t selectedCenterX; /* 选中轮廓原始质心 X */
    uint16_t selectedCenterY; /* 选中轮廓原始质心 Y */
    float    filteredCenterX; /* 发布质心 X（字段名保留；默认不过滤） */
    float    filteredCenterY; /* 发布质心 Y（字段名保留；默认不过滤） */
    uint16_t selectedSize;   /* 选中轮廓像素数 */
    uint8_t  orientationFresh; /* 1=本帧朝向样本被接受且已有可信基线 */
    uint8_t  padding0;       /* 对齐: 补 selectedSize 后到 selectedHuDistance 的 4 字节边界 */
    float    selectedHuDistance;   /* 选中轮廓 Hu 距离(0=未参与 Hu) */
    float    orientation;          /* 朝向 rad(-PI~PI) */
    float    orientationConfidence;/* 本帧朝向置信度 0~1(低置信只拒绝朝向更新) */
    uint8_t  orientProtectState;   /* OM_ORIENT_NORMAL/SUSPENDED */
    uint8_t  orientSpikeFrameCount;/* 朝向跳变保护确认帧计数 */
    uint8_t  lostFrameCount;
    uint8_t  lockFrameCount;
} visionDebugToFlightStruct;

/* 编译期断言(照搬 core1 typedef-char 负长度惯用法): 地址不与 paramRegion 重叠 + 32 字节对齐 + 不越共享段尾 + 结构不超 128B。 */
typedef char coreData_visdbg_after_param_assert[(CORE_DATA_PARAM_ADDR + sizeof(paramToFlightStruct) <= CORE_DATA_VISDBG_ADDR) ? 1 : -1];
typedef char coreData_visdbg_align_assert[((CORE_DATA_VISDBG_ADDR % 32u) == 0u) ? 1 : -1];
typedef char coreData_visdbg_end_assert[(CORE_DATA_VISDBG_ADDR + sizeof(visionDebugToFlightStruct) <= 0x28003000u) ? 1 : -1];
typedef char coreData_visdbg_exact_size_assert[(sizeof(visionDebugToFlightStruct) == 44u) ? 1 : -1];
typedef char coreData_visdbg_size_assert[(sizeof(visionDebugToFlightStruct) <= 128u) ? 1 : -1];
typedef char coreData_visdbg_before_param_sync_assert[
    ((CORE_DATA_VISDBG_ADDR + sizeof(visionDebugToFlightStruct)) <=
        PARAM_SYNC_MAILBOX_REGION_ADDR) ? 1 : -1];
typedef char coreData_param_sync_region_end_assert[
    ((PARAM_SYNC_MAILBOX_REGION_ADDR + PARAM_SYNC_MAILBOX_REGION_BYTES) <=
        0x28002000u) ? 1 : -1];

/* cm_7_1 调用: 写参数+指令 (Clean) */
void coreDataWriteParamToFlight(const paramToFlightStruct* src);
/* cm_7_0 调用: 读参数+指令 (Invalidate) */
uint8_t coreDataReadParamToFlight(paramToFlightStruct* dst);


/* cm_7_1 调用: 写视觉结果 (Clean) */
void coreDataWriteVisionToFlight(const visionToFlightStruct* src);
/* cm_7_0 调用: 读视觉结果 (Invalidate) */
void coreDataReadVisionToFlight(visionToFlightStruct* dst);

/* cm_7_0 调用: 写飞控调试数据 (Clean) */
void coreDataWriteFlightToVision(const flightToVisionStruct* src);
/* marker事务读：成功返回1并返回已确认的非零偶数generation；
 * 未提交/读写碰撞时返回0，且不修改dst或generation。 */
uint8_t coreDataTryReadFlightToVision(flightToVisionStruct* dst,
    uint32_t* generation);

void coreDataWriteKvmStatusToMenu(const kvmStatusToMenuStruct* src);
/* 事务读：成功返回1；连续三轮读碰撞时返回0且不修改dst。 */
uint8_t coreDataTryReadKvmStatusToMenu(kvmStatusToMenuStruct* dst);

/* cm_7_0链路核与cm_7_1菜单核之间的全局五槽事务状态/请求桥。 */
void coreDataWriteParamGlobalState(const paramSyncGlobalState *src);
void coreDataClearParamGlobalState(void);
uint8_t coreDataTryReadParamGlobalState(paramSyncGlobalState *dst);
void coreDataWriteParamGlobalRequest(const paramSyncGlobalRequest *src);
uint8_t coreDataTryReadParamGlobalRequest(paramSyncGlobalRequest *dst);

/* cm_7_1 调用: 写 ^ 灯板视觉调试快照 (Clean) */
void coreDataWriteVisionDebugToFlight(const visionDebugToFlightStruct* src);
/* cm_7_0调用：一致性事务读；成功返回1，碰撞/未提交返回0且不修改dst。 */
uint8_t coreDataTryReadVisionDebugToFlight(visionDebugToFlightStruct* dst);

#endif  // CORE_DATA_TRANSFER_H
