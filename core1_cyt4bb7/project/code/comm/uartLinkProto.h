#ifndef _UART_LINK_PROTO_H_
#define _UART_LINK_PROTO_H_

/*
 * SYNC: core0 ↔ core1 两份 uartLinkProto.c/.h 必须逐字节同源。改任一份后 diff 校验另一份。
 *
 * 帧族（按 type 定长解析，HEAD/TAIL 不变）：
 *   基础帧 6 字节  [HEAD|type|seq|value|xor|TAIL]
 *     - PING/ACK/HEARTBEAT：原有，value 留白
 *   状态帧 14 字节 [HEAD|type|seq|beaconLo|beaconHi|linkFlags|faultSource|faultClass|producerBootSession(4)|xor|TAIL]
 *     - STATUS(0x40)：core1→core0 回传信标数、链路标志和通用必需视觉故障来源/类别
 *       linkFlags bit1=core2LinkLost(core1 测 RS-485↔core2 断联，core0 据此聚合缓降并禁 K5 发车)；
 *       linkFlags bit2=mode2LoraLandReq(模式2调试 LoRa 双肩键缓降请求，仅转 manualLand，不请求起飞)；
 *       linkFlags bit3=requiredVisionFault(任一必需视觉故障；plan缺失/停更或必需视觉链路、相机、配置、标定故障均fail-closed，由core0聚合缓降并禁K5发车)；
 *       与心跳同周期(200ms)常发，不受 MOTION 帧 gotMotion 门控影响(故 core2 断联上报走此帧而非 MOTION flags)
 *   core0 状态帧 10 字节 [HEAD|0x44|seq|safetyState|armProgress|statusFlags|sysCtrl|buzzer|crc8|TAIL]
 *     - CORE0_STATUS(0x44)：core0→core1 回传 飞控安全态 + arming 进度 + 状态位(供 RGB 状态灯)
 *       + sysCtrl(空地系统模式/RGB意图/到顶标志) + buzzer(蜂鸣模式码，core1 中转 RS-485 给 core2 buzzer 库 pattern 层播放)
 *   core0 位姿帧 16 字节 [HEAD|0x42|seq|epoch|xQ8(2)|yQ8(2)|yaw(4)|confQ8|flags|xor|TAIL]
 *     - CORE0_POSE(0x42)：core0→core1 回传 core0 视觉灯板同坐标/方向，供 core1 车坐标误差生成和屏幕叠加
 *   运动帧 22 字节 [HEAD|0x51|seq|vx(4)|vy(4)|wz(4)|flags|producerBootSession(4)|crc8|TAIL]
 *     - MOTION(0x51)：core1→core0 运动前馈 vx/vy/wz（3×float 小端，来源=core1 规划(beaconNavigator) 或 LoRa 遥控转发）
 *       + flags(bit0=remoteTakeoffReq：模式3 车 LoRa S3+S4 请求，core0 按 TKO 阶段解释为起飞或缓降)
 *   CORE0_STATUS/MOTION 使用 CRC-8/ATM(poly=0x07, init=0)，覆盖 type+seq+payload；
 *   其余帧保持 xor = type ^ seq ^ 其余 payload 各字节。
 *   字节序：多字节字段显式按字节小端拼装，不依赖结构体布局。
 */

#include <stdint.h>
#include "paramSyncGlobal.h"

#define UART_LINK_RX_SESSION_REJECT (0u)
#define UART_LINK_RX_SESSION_ACCEPT (1u)
#define UART_LINK_RX_SESSION_REBIND (2u)

/* Core0只在STATUS已进入离线栅栏时允许任意非零producer session重绑。
 * 在线期间其它session一律拒绝，避免延迟旧帧抢占当前producer。 */
static inline uint8_t uartLinkRxSessionClassify(uint8_t statusFenced,
    uint32_t currentSession, uint32_t incomingSession)
{
    if (incomingSession == 0u) return UART_LINK_RX_SESSION_REJECT;
    if (statusFenced != 0u) return UART_LINK_RX_SESSION_REBIND;
    return (incomingSession == currentSession) ? UART_LINK_RX_SESSION_ACCEPT : UART_LINK_RX_SESSION_REJECT;
}

#define UART_LINK_BAUDRATE (4000000u)

#define UART_LINK_FRAME_HEAD (0xA5u)
#define UART_LINK_FRAME_TAIL (0x5Au)

#define UART_LINK_FRAME_LENGTH        (6u)  /* 基础帧（PING/ACK/HEARTBEAT） */
#define UART_LINK_FRAME_LENGTH_STATUS (14u) /* STATUS含故障事实及Core1启动身份 */
typedef char uartLink_status_frame_length_assert[(UART_LINK_FRAME_LENGTH_STATUS == 14u) ? 1 : -1];
#define UART_LINK_FRAME_LENGTH_C0STATUS    (10u) /* core0 状态帧（CORE0_STATUS 0x44，含 sysCtrl+buzzer） */
#define UART_LINK_FRAME_LENGTH_C0POSE      (16u) /* core0 位姿帧 [HEAD|0x42|seq|epoch|xQ8|yQ8|yaw|conf|flags|xor|TAIL] */
#define UART_LINK_FRAME_LENGTH_MOTION      (22u) /* 运动帧含Core1启动身份 */
#define UART_LINK_FRAME_LENGTH_KVM_CONTROL (20u)
#define UART_LINK_FRAME_LENGTH_KVM_EVENT   (24u)
#define UART_LINK_FRAME_LENGTH_KVM_STATUS  (28u)
#define UART_LINK_FRAME_LENGTH_PARAM       (28u)
#define UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_REQUEST (17u)
#define UART_LINK_FRAME_LENGTH_PARAM_GLOBAL_STATE   (33u)
#define UART_LINK_PARAM_DATA_BYTES         (12u)
#define UART_LINK_FRAME_LENGTH_MAX         (33u)

#define UART_LINK_TYPE_PING             (0x10u)
#define UART_LINK_TYPE_ACK              (0x11u)
#define UART_LINK_TYPE_HEARTBEAT        (0x20u)
#define UART_LINK_TYPE_KVM_CONTROL      (0x31u) /* core0→core1 KVM 路由租约 */
#define UART_LINK_TYPE_KVM_EVENT        (0x32u) /* core0→core1 KVM exactly-once 事件 */
#define UART_LINK_TYPE_STATUS           (0x40u) /* core1→core0 状态回传 */
#define UART_LINK_TYPE_CORE0_STATUS     (0x44u) /* core0→core1 飞控状态；CRC-8/ATM */
#define UART_LINK_TYPE_CORE0_POSE       (0x42u) /* core0→core1 灯板同坐标/方向，供 core1 车坐标误差和屏幕叠加 */
#define UART_LINK_TYPE_KVM_STATUS       (0x43u) /* core1→core0 KVM 菜单状态与终态 ACK */
#define UART_LINK_TYPE_MOTION           (0x51u) /* core1→core0 运动前馈指令；CRC-8/ATM */
#define UART_LINK_TYPE_PARAM_REQUEST    (0x60u)
#define UART_LINK_TYPE_PARAM_RESPONSE   (0x61u)
#define UART_LINK_TYPE_PARAM_GLOBAL_STATE   (0x62u)
#define UART_LINK_TYPE_PARAM_GLOBAL_REQUEST (0x63u)
#define UART_LINK_PARAM_TRANSPORT_BEGIN (0x80u)
#define UART_LINK_PARAM_TRANSPORT_MORE  (0x40u)
#define UART_LINK_PARAM_OWNER_RESTART   (0x20u)
#define UART_LINK_PARAM_STATUS_MASK     (0x3Fu)
#define UART_LINK_PARAM_OP_POLL         (0x7Fu)

/* 三目标 KVM 线值。Core3 使用物理节点编号 3，禁止压缩成索引 2。 */
#define UART_LINK_KVM_TARGET_CORE0 (0u)
#define UART_LINK_KVM_TARGET_CORE1 (1u)
#define UART_LINK_KVM_TARGET_CORE3 (3u)
#define UART_LINK_KVM_TARGET_CORE4 (4u)
#define UART_LINK_KVM_TARGET_NONE  (0xFFu)

/* KVM_STATUS flags。HOME 位只有对应 VALID 且状态未陈旧时才可用于 K5 判定。 */
#define UART_LINK_KVM_FLAG_ROUTE_ACCEPTED (0x01u)
#define UART_LINK_KVM_FLAG_LEASE_VALID    (0x02u)
#define UART_LINK_KVM_FLAG_CORE1_VALID    (0x04u)
#define UART_LINK_KVM_FLAG_CORE1_HOME     (0x08u)
#define UART_LINK_KVM_FLAG_CORE3_VALID    (0x10u)
#define UART_LINK_KVM_FLAG_CORE3_HOME     (0x20u)
#define UART_LINK_KVM_FLAG_ACK_TERMINAL   (0x40u)
#define UART_LINK_KVM_FLAG_PEER_RESTART   (0x80u)

/* KVM 终态/拒绝结果。同一 boot session 内重复事件只重放 ACK，不重复副作用。 */
#define UART_LINK_KVM_ACK_NONE                  (0u)
#define UART_LINK_KVM_ACK_EXECUTED              (1u)
#define UART_LINK_KVM_ACK_DUPLICATE             (2u)
#define UART_LINK_KVM_ACK_UNHANDLED             (3u)
#define UART_LINK_KVM_ACK_BUSY                  (4u)
#define UART_LINK_KVM_ACK_GLOBAL_EVENT_REJECTED (5u)
#define UART_LINK_KVM_ACK_NO_LEASE              (6u)
#define UART_LINK_KVM_ACK_WRONG_TARGET          (7u)
#define UART_LINK_KVM_ACK_STALE_ROUTE           (8u)
#define UART_LINK_KVM_ACK_GAP                   (9u)
#define UART_LINK_KVM_ACK_OLD_EVENT             (10u)
#define UART_LINK_KVM_ACK_BAD_PAYLOAD           (11u)
#define UART_LINK_KVM_ACK_PEER_RESTART          (12u)

/* STATUS 的 linkFlags 位定义（core1→core0；core1 cm_7_0 发，core0 crossCoreLinkPoll 取） */
#define UART_LINK_STATUS_FLAG_LINK_OK               (0x01u) /* bit0：core1 认为核间链路在线 */
#define UART_LINK_STATUS_FLAG_CORE2_LOST            (0x02u) /* bit1：core1 测 RS-485↔core2 断联(>core1 RS485 超时)，core0 缓降聚合用 */
#define UART_LINK_STATUS_FLAG_MODE2_LORA_LAND_REQ   (0x04u) /* bit2：模式2 LoRa 双肩键调试缓降请求 */
#define UART_LINK_STATUS_FLAG_REQUIRED_VISION_FAULT (0x08u)
#define UART_LINK_STATUS_FLAG_BEACON_SEARCHING      (0x10u) /* bit4：Core1 正在执行寻灯 */
#define UART_LINK_STATUS_FLAG_BEACON_SEARCH_TIMEOUT (0x20u) /* bit5：本次寻灯已超时 */
#define UART_LINK_STATUS_FLAG_BEACON_VALID          (0x40u) /* bit6：beaconCount/寻灯字段来自fresh计划 */
#define UART_LINK_STATUS_FLAG_CORE2_ATTITUDE_FAULT  (0x80u) /* bit7：Core2姿态诊断故障 */

/* CORE0_STATUS 的 statusFlags 位定义 */
#define UART_LINK_C0_FLAG_CM70_READY   (0x01u) /* cm_7_0 初始化完成 */
#define UART_LINK_C0_FLAG_VEL_VALID    (0x02u) /* 速度估计有效 */
#define UART_LINK_C0_FLAG_TARGET_VALID (0x04u) /* ^灯板视觉目标锁定 */
#define UART_LINK_C0_FLAG_TOF_HEALTHY  (0x08u) /* ToF 定高健康 */
#define UART_LINK_C0_FLAG_LAUNCHED     (0x10u) /* 飞控已发车(safetyState==CLOSED_LOOP)：core1 读此位中转为 RS-485 cmd LAUNCH 给 core2 */

/* CORE0_STATUS 的 sysCtrl 字节位布局（core0 填 / core1 取）：
 *   bit0-1 = systemMode；bit2-4 = rgbIntent；bit5 = altReached；
 *   bit6-7 = padding，发送端恒为0，接收端不得赋予业务语义。 */
#define UART_LINK_SYS_MODE_MASK   (0x03u)
#define UART_LINK_SYS_RGB_SHIFT   (2u)
#define UART_LINK_SYS_RGB_MASK    (0x07u) /* 取值: (sysCtrl>>SHIFT)&MASK */
#define UART_LINK_SYS_ALT_REACHED (0x20u)
/* 空地系统模式线值（systemMode，CORE0_STATUS sysCtrl bit0-1；core0/core1 共用，本宏为语义单一真相源）：
 *   1=车不动 2=RS-485 自主(车随视觉误差) 3=LoRa 转发(车 LoRa 遥控)。0=未设。 */
#define UART_LINK_SYS_MODE_CAR_STILL  (1u)
#define UART_LINK_SYS_MODE_RS485_AUTO (2u)
#define UART_LINK_SYS_MODE_LORA_FWD   (3u)

/* rgbIntent 意图码（core0 产生 → core1 rgbAnimator 渲染；3 bit，0..7） */
#define UART_LINK_RGB_NORMAL          (0u) /* 无动画，走 core1 原状态灯优先级链 */
#define UART_LINK_RGB_TKO_WAIT        (1u) /* 起飞 5s 等待：快闪频率渐增→常亮 */
#define UART_LINK_RGB_TKO_RAMP        (2u) /* 起飞 2s 爬高：常亮→线性渐灭 */
#define UART_LINK_RGB_DISCONNECT_WARN (3u) /* 断联告警：加速闪烁 */

/* MOTION 帧 flags 字节位定义（core2 → core1 → core0 反向信号；core1 中转填位）*/
#define UART_LINK_MOTION_FLAG_TAKEOFF_REQ (0x01u) /* 模式3 车 LoRa S3+S4 请求：TKO_IDLE 起飞，WAIT/RAMP/CRUISE 缓降 */

/* CORE0_POSE flags 位定义（位置与 heading 独立资格；confidence 仅作 heading 更新门控）。 */
#define UART_LINK_POSE_FLAG_TRACK_LOCKED           (0x01u) /* bit0：core0 视觉跟踪锁定 */
#define UART_LINK_POSE_FLAG_TARGET_LOST            (0x02u) /* bit1：core0 视觉报告丢失 */
#define UART_LINK_POSE_FLAG_POSITION_NUMERIC_VALID (0x04u) /* bit2：x/y 数值与范围有效 */
#define UART_LINK_POSE_FLAG_POSITION_FRESH         (0x08u) /* bit3：本帧位置可作为 core1 位姿候选 */
#define UART_LINK_POSE_FLAG_HEADING_FRESH          (0x10u) /* bit4：本帧方向样本独立有效 */

/* buzzer 蜂鸣模式码（core0 产生 → core1 中转 RS-485 → core2 buzzer 库 pattern 层播放；与 chassisLink CHASSIS_LINK_BUZZER_* 同值 SYNC） */
#define UART_LINK_BUZZER_SILENT      (0u)
#define UART_LINK_BUZZER_1HZ         (1u) /* 起飞上升期：每秒一次 */
#define UART_LINK_BUZZER_LONG        (2u) /* 到顶：长鸣一声 */
#define UART_LINK_BUZZER_3S          (3u) /* 巡航：每 3s 短促一声 */
#define UART_LINK_BUZZER_WARN        (4u) /* 断联告警：急促鸣 */
#define UART_LINK_BUZZER_ARMED_IDLE  (5u) /* 模式3 已 arm 待车 S3+S4 请求：每 ~2s 短鸣警示"已待命"(桨在转) */
#define UART_LINK_BUZZER_WAITING     (6u) /* 等待连接：每 ~3s 短鸣(core2 本地 WAIT_RS485 用；core0 不下发此码) */
#define UART_LINK_BUZZER_THREE_BEEPS (7u) /* 完整系统资格上升沿：三声一次 */

typedef enum
{
    UART_LINK_PROTO_STATUS_OK = 0u,
    UART_LINK_PROTO_STATUS_FRAME_READY,
    UART_LINK_PROTO_STATUS_INVALID_PARAM,
    UART_LINK_PROTO_STATUS_TYPE_ERROR,
    UART_LINK_PROTO_STATUS_CHECK_ERROR,
    UART_LINK_PROTO_STATUS_TAIL_ERROR
} uartLinkProtoStatusEnum;

typedef struct
{
    uint8_t type;
    uint8_t sequence;
    uint8_t value;                /* 基础帧 payload */
    uint16_t beaconCount;         /* STATUS 帧：信标数 */
    uint8_t linkFlags;            /* STATUS 帧：链路标志 */
    uint8_t faultSource;          /* STATUS：必需视觉故障来源，0=无 */
    uint8_t faultClass;           /* STATUS：必需视觉故障类别，0=无 */
    uint32_t producerBootSession; /* STATUS/MOTION：Core1 cm7_0启动身份，0非法 */
    uint8_t safetyState;          /* CORE0_STATUS 帧：飞控安全态 */
    uint8_t armProgress;          /* CORE0_STATUS 帧：arming 进度 0~100 */
    uint8_t statusFlags;          /* CORE0_STATUS 帧：状态位(UART_LINK_C0_FLAG_*) */
    uint8_t sysCtrl;              /* CORE0_STATUS 帧：空地系统模式/RGB意图/到顶标志(UART_LINK_SYS_*) */
    uint8_t buzzer;               /* CORE0_STATUS 帧：蜂鸣模式码(UART_LINK_BUZZER_*，中转 core2 buzzer 库 pattern 层播放) */
    uint8_t poseEpoch;            /* CORE0_POSE 帧：core0 链路初始化 epoch，变更表示 core0 重启/共享区需重新锁存 */
    uint16_t poseXQ8;             /* CORE0_POSE 帧：core0 灯板 X，同坐标 Q8.8 */
    uint16_t poseYQ8;             /* CORE0_POSE 帧：core0 灯板 Y，同坐标 Q8.8 */
    float poseOrientationRad;     /* CORE0_POSE 帧：灯板方向 rad，范围约 [-pi, pi] */
    uint8_t poseConfidenceQ8;     /* CORE0_POSE 帧：方向置信度 Q0.8（0..255） */
    uint8_t poseFlags;            /* CORE0_POSE 帧：flags(UART_LINK_POSE_FLAG_*) */
    float motionVx;               /* MOTION 帧：速度指令 vx；core0 速度前馈直用，pitch 前馈用其指令微分 */
    float motionVy;               /* MOTION 帧：速度指令 vy；core0 速度前馈直用，roll 前馈用其指令微分 */
    float motionWz;               /* MOTION 帧：角速度指令 wz；core0 yaw 前馈直通 */
    uint8_t motionFlags;          /* MOTION 帧：flags(UART_LINK_MOTION_FLAG_*，bit0=remoteTakeoffReq) */
    /* KVM_CONTROL/EVENT/STATUS：显式字段按帧类型编码，禁止裸结构体传输。 */
    uint32_t kvmTargetSession; /* 目标路由 owner boot session echo，重启后旧事件拒绝 */
    uint32_t kvmRouteSession;  /* Core0 cm7_1 菜单 boot epoch */
    uint32_t kvmRouteEpoch;    /* 每次切目标递增 */
    uint32_t kvmEventSeq;      /* 每 route epoch 从 1 起；STATUS 中为最后终态 ACK seq */
    uint16_t kvmLeaseMs;       /* CONTROL 租约上限 */
    uint16_t kvmCore3AgeMs;    /* STATUS：Core3 菜单状态年龄 */
    uint8_t kvmTarget;
    uint8_t kvmActiveTarget;
    uint8_t kvmKeyId;
    uint8_t kvmKeyState;
    uint8_t kvmMenuStates; /* STATUS：低4位 Core1、高4位 Core3 原始菜单态 */
    uint8_t kvmFlags;
    uint8_t kvmAckResult;
    uint32_t paramRequestId;
    uint16_t paramOffset;
    uint8_t paramOp;
    uint8_t paramReserved;
    uint8_t paramTarget;
    uint8_t paramStatus;
    uint8_t paramLength;
    uint8_t paramData[UART_LINK_PARAM_DATA_BYTES];
    paramSyncGlobalRequest paramGlobalRequest;
    paramSyncGlobalState paramGlobalState;
} uartLinkFrameStruct;

typedef struct
{
    uint8_t index;
    uint8_t expectLen; /* 收到 type 后据此定帧长（0=未定，等 type 字节） */
    uint8_t buffer[UART_LINK_FRAME_LENGTH_MAX];
} uartLinkParserStruct;

void uartLinkProtoInit(uartLinkParserStruct *parser);
uint8_t uartLinkProtoChecksum(const uartLinkFrameStruct *frame);
uartLinkProtoStatusEnum uartLinkProtoEncode(const uartLinkFrameStruct *frame, uint8_t *buffer, uint8_t bufferSize);
uartLinkProtoStatusEnum uartLinkProtoInputByte(uartLinkParserStruct *parser, uint8_t data, uartLinkFrameStruct *frame);

#endif /* _UART_LINK_PROTO_H_ */
