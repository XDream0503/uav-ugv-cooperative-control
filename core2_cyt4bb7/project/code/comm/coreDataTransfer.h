/*
 * core2 核间共享内存 (cm_7_1 通信核 ↔ cm_7_0 控制核)
 *
 * 物理区域: section .global_ram_data
 *   startAddr = 0x28001000, size = 0x2000（core2 .icf 已定义，与 core0/core1 同源空闲段）
 *
 * 背景: RS-485(THVD1450/UART4) 与 LoRa(loraRemote/UART1) 的收发整体搬到空闲的 cm_7_1（通信核），
 *   cm_7_1 重新启用中断驱动 RX（库 uart_query_byte 依赖 RX ISR 填软件缓冲），其 UART 中断风暴只会
 *   拖慢空闲的 cm_7_1，cm_7_0 的 500µs 控制环被彻底隔离。两核经本共享内存桥接高层状态。
 *
 * 方向:
 *   commToControl  (cm_7_1 → cm_7_0): RS-485 解码命令 + LoRa 原始摇杆/解锁/边沿，控制核按本地参数映射后驱动电机。
 *   controlToComm  (cm_7_0 → cm_7_1): 应答快照（应答类型 + 遥测实速 + 已应用 LoRa 运动命令），通信核收到 core1 请求后照发。
 *
 * 双核 D-Cache 一致性 (Cortex-M7, cache line=32B), 照搬 core0/core1 coreDataTransfer:
 *   写方 memcpy→SCB_CleanDCache_by_Addr; 读方 SCB_InvalidateDCache_by_Addr→memcpy。
 *   握手 32 位 magic 防 __no_init 上电垃圾; recordSeq/replaySeq 单调计数跨核交付单按边沿（不可 read-and-clear）。
 *   两区相隔 256B(0x100) 各占独立 cache line，无伪共享。
 */
#ifndef _CORE2_DATA_TRANSFER_H_
#define _CORE2_DATA_TRANSFER_H_

#include <stdint.h>

#include "paramSyncMailbox.h"
#include "paramSyncGlobal.h"

/* ============================================================
 * 区 A: cm_7_1 通信核 → cm_7_0 控制核 (commToControl)
 * ============================================================ */
#define CORE2_COMM_TO_CTRL_ADDR (0x28001000u)
#define CORE2_COMM_READY_MAGIC  (0x5A5AA5A4u)

typedef struct
{
    uint32_t magic;       /* = CORE2_COMM_READY_MAGIC，cm_7_1 初始化完成后置位（防 __no_init 上电垃圾） */
    uint32_t seq;         /* 事务开始代数，由coreDataTransfer owner填写 */

    /* ---- RS-485 命令快照（由 core1 MSG_COMMAND 解码）---- */
    float    cmdVx;       /* core1 目标 vx */
    float    cmdVy;       /* core1 目标 vy */
    float    cmdWz;       /* core1 目标 wz */
    uint8_t  cmd;         /* CHASSIS_LINK_CMD_*（ESTOP/ENABLE/LAUNCH/CORE0_ALIVE） */
    uint8_t  sysByte;     /* CHASSIS_LINK_SYS_*（控制源位 + 蜂鸣码） */
    uint8_t  linkAlive;   /* 1=RS-485 链路活（cm_7_1 侧 age 未超时） */
    uint8_t  padding0;

    /* ---- LoRa 解码快照（cm_7_1 本地解码 + chord/边沿状态机）----
     * 只跨核传原始摇杆，cm_7_0 的 loraRemote owner 用 runtime 下发的窄配置映射，避免双核参数不一致。 */
    int16_t  loraVxRaw;   /* joystick[1]：左摇杆上下 */
    int16_t  loraVyRaw;   /* joystick[0]：左摇杆左右，右推为 +vy */
    int16_t  loraWzRaw;   /* joystick[2]：右摇杆左右 */
    int16_t  loraRawPad;  /* 对齐填充：3×int16 摇杆后补到 8 字节边界 */
    uint8_t  loraUnlocked;   /* loraRemoteIsUnlocked() */
    uint8_t  loraLinkAlive;  /* loraRemoteIsLinkAlive() */
    uint8_t  takeoffReq;     /* loraRemoteGetRemoteTakeoffReq()（联机 S3+S4 请求；模式2/3 由上层链路分流） */
    uint8_t  padding1;

    /* ---- 单按边沿以单调 seq 计数交付（不可跨核 read-and-clear）----
     * cm_7_1 每检测到一次单按上升沿 +1；cm_7_0 保留各自 last-consumed，正增量触发一次。
     * 容忍发布(~1ms)与消费(~500µs ISR)节拍差，无丢/无重；boot 首见基线同步防伪边沿。 */
    uint32_t recordSeq;   /* S4 单按边沿计数 */
    uint32_t replaySeq;   /* S3 单按边沿计数 */

    uint32_t paramGlobalStateSeq;
    paramSyncGlobalState paramGlobalState;
    uint8_t  paramGlobalStateValid;
    uint8_t  padding2[15];
    uint32_t publishConfirm; /* 事务结束代数，必须与seq相等且为偶数 */
} commToControlStruct;

typedef char core2_comm_to_control_size_assert[(sizeof(commToControlStruct) == 96u) ? 1 : -1];

/* cm_7_1 调用：发布通信→控制快照 (Clean) */
void coreDataWriteCommToControl(const commToControlStruct* src);
/* cm_7_0 调用：读取通信→控制快照 (Invalidate) */
uint8_t coreDataReadCommToControl(commToControlStruct* dst);

/* ============================================================
 * 区 B: cm_7_0 控制核 → cm_7_1 通信核 (controlToComm)
 *   另起 cache line，与 64B 的 commToControl(0x28001000) 无重叠。
 * ============================================================ */
#define CORE2_CTRL_TO_COMM_ADDR (0x28001100u)
#define CORE2_CTRL_READY_MAGIC  (0xA5A55A5Bu)

typedef struct
{
    uint32_t magic;       /* = CORE2_CTRL_READY_MAGIC */
    uint32_t seq;         /* 事务开始代数，由coreDataTransfer owner填写 */

    uint8_t  replyType;   /* 应答类型 = CHASSIS_LINK_MSG_TELEMETRY | CHASSIS_LINK_MSG_LORA_MOTION */
    uint8_t  status;      /* 遥测状态位（ENABLED/LINK_OK/ESTOP/LAUNCHED），TELEMETRY 用 */
    uint8_t  takeoffReq;  /* LORA_MOTION payload[13] bit0（cm_7_1 通常用本地新鲜值，此为后备） */
    uint8_t  padding0;

    float    teleVx;      /* TELEMETRY: 编码器正解算实速 vx */
    float    teleVy;      /* TELEMETRY: 实速 vy */
    float    teleWz;      /* TELEMETRY: 陀螺 yawRate */

    float    loraCmdVx;   /* LORA_MOTION: cm_7_0 按本地参数映射并实际应用的 LoRa vx(m/s) */
    float    loraCmdVy;
    float    loraCmdWz;

    paramSyncGlobalRequest paramGlobalRequest;
    uint32_t paramGlobalRequestSeq;
    uint8_t  paramGlobalRequestValid;
    uint8_t  padding1[7];
    uint32_t publishConfirm; /* 事务结束代数，必须与seq相等且为偶数 */
} controlToCommStruct;

typedef char core2_control_to_comm_size_assert[(sizeof(controlToCommStruct) == 64u) ? 1 : -1];
typedef char core2_comm_to_control_alignment_assert[((CORE2_COMM_TO_CTRL_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core2_control_to_comm_alignment_assert[((CORE2_CTRL_TO_COMM_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core2_shared_regions_nonoverlap_assert[
    ((CORE2_COMM_TO_CTRL_ADDR + sizeof(commToControlStruct)) <= CORE2_CTRL_TO_COMM_ADDR) ? 1 : -1];
typedef char core2_control_before_param_sync_assert[
    ((CORE2_CTRL_TO_COMM_ADDR + sizeof(controlToCommStruct)) <=
        PARAM_SYNC_MAILBOX_REGION_ADDR) ? 1 : -1];
typedef char core2_param_sync_region_end_assert[
    ((PARAM_SYNC_MAILBOX_REGION_ADDR + PARAM_SYNC_MAILBOX_REGION_BYTES) <=
        0x28002000u) ? 1 : -1];

/* cm_7_0 调用：发布应答快照 (Clean) */
void coreDataWriteControlToComm(const controlToCommStruct* src);
/* cm_7_1 调用：读取应答快照 (Invalidate) */
uint8_t coreDataReadControlToComm(controlToCommStruct* dst);

#endif  /* _CORE2_DATA_TRANSFER_H_ */
