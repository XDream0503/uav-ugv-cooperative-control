#include "core1Loop.h"

#include "configCore2Build.h" /* CORE2_BUILD_MODE / AG_CAR_RS485_WAIT_MS */
#include "configChassisRemote.h"

#include "zf_driver_pit.h"

/*
 * core2 cm_7_1 = 通信核（生产固件）。
 *
 * 把 RS-485(THVD1450/UART4) 与 LoRa(loraRemote/UART1) 的收发整体放到本空闲核：
 *   - 中断驱动 RX：UART4随ISR搬入THVD本地ring，UART1保留逐飞缓冲，前台 Poll 解析；
 *   - RS-485/LoRa 的 RX 中断风暴只拖慢本核，cm_7_0 的 500µs 控制 PIT 被彻底隔离（历史卡死根因消除）。
 * 经 coreDataTransfer 共享内存与 cm_7_0 控制核桥接：
 *   - 发布 commToControl：RS-485 命令快照 + LoRa 解码运动/解锁/单按边沿(seq)；
 *   - 读取 controlToComm：应答类型 + 遥测实速，收到 core1 MSG_COMMAND 请求后照发（请求-应答）。
 *
 * 调参固件(CORE2_BUILD_TUNE) 下本核保持空占位（comm 仍在 cm_7_0，调参不联机）。
 */

#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)

#include <string.h>

#include "chassisLink.h"
#include "loraRemote.h"
#include "coreDataTransfer.h"

#define COMM_TICK_PERIOD_US (1000u) /* PIT_CH2：1ms tick 驱动链路年龄 + LoRa 超时/chord/edge 状态机 */

typedef struct
{
    volatile uint8_t initReady;
    volatile uint32_t rs485DeadMs;
    volatile uint32_t recordSeq;
    volatile uint32_t replaySeq;
    uint32_t publishSeq;
    volatile uint32_t tickMs;
    controlToCommStruct controlSnapshot;
    uint32_t lastControlSeq;
    uint32_t lastControlTickMs;
    uint8_t controlSeen;
} core2CommRuntimeContextStruct;

static core2CommRuntimeContextStruct core2CommRuntime = {0};

void processInit(void)
{
    chassisLinkInit();  /* 真实实现：thvd1450Init（cm_7_1 内已开 UART4 RX 中断 + DE=P13_7） */
    loraRemoteInit();   /* 真实实现：lora3a22_init + 开 UART1 RX 中断 + 状态复位 */

    pit_us_init(PIT_CH2, COMM_TICK_PERIOD_US); /* 1ms tick → pit0_ch2_isr → pitProcess0 */
    core2CommRuntime.initReady = 1u;
}

void pitProcess0(void)
{
    uint8_t standalone;

    if (!core2CommRuntime.initReady) return;

    chassisLinkTickMs(); /* RS-485 链路年龄 +1ms */

    /* 本核失链计时（与 cm_7_0 同语义）：用于 standalone(模式4 脱机) 判定。 */
    if (chassisLinkIsAlive())
    {
        core2CommRuntime.rs485DeadMs = 0u;
    }
    else if (core2CommRuntime.rs485DeadMs < AG_CAR_RS485_WAIT_MS)
    {
        core2CommRuntime.rs485DeadMs++;
    }

    /* standalone=1（模式4 脱机）：S3+S4 chord 切换本地解锁；=0（模式2/3 联机）：chord 置双肩键请求。
     * 与 cm_7_0 carRunState 的模式4 判据一致（RS-485 失链 >AG_CAR_RS485_WAIT_MS），具体语义由上层系统模式解释。 */
    standalone = (core2CommRuntime.rs485DeadMs >= AG_CAR_RS485_WAIT_MS) ? 1u : 0u;
    loraRemoteTickMs(standalone); /* 超时维护 + chord/edge 状态机 */
    core2CommRuntime.tickMs++;

    /* 单按边沿（read-and-clear）转单调 seq，跨核交付给 cm_7_0（防 read-and-clear 跨核竞态）。 */
    if (loraRemoteRecordEdge()) core2CommRuntime.recordSeq++;
    if (loraRemoteReplayEdge()) core2CommRuntime.replaySeq++;
}

void whileProcess(void)
{
    commToControlStruct out;
    controlToCommStruct reply;
    chassisLinkCommandStruct cmd;
    loraRemoteSnapshotStruct loraSnapshot;
    paramSyncGlobalState paramGlobalState;
    uint8_t controlFresh;

    if (!core2CommRuntime.initReady) return;

    /* 1. 前台排空 RX（UART4本地ring/UART1逐飞缓冲），解析帧/LoRa 摇杆。 */
    loraRemotePoll();
    chassisLinkPoll();

    /* 2. 构建并发布 commToControl（cm_7_1 → cm_7_0）。 */
    chassisLinkGetCommand(&cmd);
    loraRemoteGetSnapshot(&loraSnapshot);
    memset(&out, 0, sizeof(out));
    out.magic = CORE2_COMM_READY_MAGIC;
    out.seq = ++core2CommRuntime.publishSeq;
    out.cmdVx = cmd.vx;
    out.cmdVy = cmd.vy;
    out.cmdWz = cmd.wz;
    out.cmd = cmd.cmd;
    out.sysByte = cmd.sysByte;
    out.linkAlive = chassisLinkIsAlive();
    out.loraVxRaw = loraSnapshot.joystick[1];
    out.loraVyRaw = loraSnapshot.joystick[0];
    out.loraWzRaw = loraSnapshot.joystick[2];
    out.loraUnlocked = loraSnapshot.unlocked;
    out.loraLinkAlive = loraSnapshot.linkAlive;
    out.takeoffReq = loraSnapshot.takeoffReq;
    out.recordSeq = core2CommRuntime.recordSeq;
    out.replaySeq = core2CommRuntime.replaySeq;
    if (chassisLinkGetParamGlobalState(&paramGlobalState) != 0u)
    {
        out.paramGlobalState = paramGlobalState;
        out.paramGlobalStateSeq = paramGlobalState.sequence;
        out.paramGlobalStateValid = 1u;
    }
    coreDataWriteCommToControl(&out);

    /* 前台持续刷新控制核应答缓存；事务失败或停更超过500ms时统一按无效处理。 */
    if (coreDataReadControlToComm(&reply) != 0u &&
        ((core2CommRuntime.controlSeen == 0u) || (reply.seq != core2CommRuntime.lastControlSeq)))
    {
        core2CommRuntime.controlSnapshot = reply;
        core2CommRuntime.lastControlSeq = reply.seq;
        core2CommRuntime.lastControlTickMs = core2CommRuntime.tickMs;
        core2CommRuntime.controlSeen = 1u;
    }
    controlFresh = (uint8_t) (core2CommRuntime.controlSeen != 0u &&
        (uint32_t) (core2CommRuntime.tickMs -
                    core2CommRuntime.lastControlTickMs) < LORA_LINK_TIMEOUT_MS);
    if (core2CommRuntime.controlSeen != 0u)
    {
        chassisLinkSetParamGlobalRequest(
            &core2CommRuntime.controlSnapshot.paramGlobalRequest,
            (uint8_t) (controlFresh != 0u &&
                core2CommRuntime.controlSnapshot.paramGlobalRequestValid != 0u));
    }
    /* 3. RS-485 请求-应答：收到 core1 的 MSG_COMMAND 才回一帧应答（半双工总线由 core1 命令串行化）。
     * 应答类型/遥测由 cm_7_0 经 controlToComm 决定；LoRa 运动使用 cm_7_0 按本地参数映射后的命令，
     * 避免通信核编译期默认值与控制核菜单/flash 参数不一致。
     * controlToComm magic 未就绪（cm_7_0 还没发布）时回遥测零值，保持 core1 视为链路在。 */
    if (chassisLinkCommandReceived())
    {
        uint8_t replyValid;
        replyValid = controlFresh;
        if (replyValid != 0u) reply = core2CommRuntime.controlSnapshot;
        else memset(&reply, 0, sizeof(reply));

        if (replyValid && reply.replyType == CHASSIS_LINK_MSG_LORA_MOTION)
        {
            chassisMotionCommandStruct fallback = loraRemoteGetMotion();
            float vx = reply.loraCmdVx;
            float vy = reply.loraCmdVy;
            float wz = reply.loraCmdWz;
            if (reply.seq == 0u)
            {
                vx = fallback.vx;
                vy = fallback.vy;
                wz = fallback.wz;
            }
            chassisLinkSendLoraMotion(vx, vy, wz, loraSnapshot.takeoffReq,
                (uint8_t) ((reply.status & CHASSIS_LINK_STATUS_ATTITUDE_FAULT) != 0u));
        }
        else
        {
            float vx = replyValid ? reply.teleVx : 0.0f;
            float vy = replyValid ? reply.teleVy : 0.0f;
            float wz = replyValid ? reply.teleWz : 0.0f;
            uint8_t status = replyValid ? reply.status : 0u;
            chassisLinkSendTelemetry(vx, vy, wz, status);
        }
    }
}

#else  /* CORE2_BUILD_TUNE：cm_7_1 空占位（comm 仍在 cm_7_0） */

static volatile uint8_t core2CommRuntimeInitReady = 0u;

void processInit(void)
{
    core2CommRuntimeInitReady = 1u;
}

void pitProcess0(void)
{
    if (!core2CommRuntimeInitReady) return;
}

void whileProcess(void)
{
    if (!core2CommRuntimeInitReady) return;
}

#endif
