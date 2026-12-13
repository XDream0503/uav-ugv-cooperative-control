#include "chassisLink.h"

#include "configChassisRemote.h" /* LORA_LINK_TIMEOUT_MS */
#include "configCore2Build.h"    /* CORE2_BUILD_MODE */

/*
 * core2 ↔ core1 RS-485 链路层。双实现按「核 + 固件」选择（IAR 预定义 CY_CORE_CM7_0/CM7_1）：
 *
 *   [cm_7_0 控制核 + 生产固件] → 镜像实现：不拥有 UART4。RS-485 收发已搬到 cm_7_1 通信核，
 *       本核仅通过 coreDataTransfer 共享内存读 cm_7_1 发布的命令快照。getter API 不变，
 *       由 whileProcess 调 chassisLinkMirrorApply 刷新本地镜像，500µs ISR 临界区读，防撕裂。
 *
 *   [cm_7_1 通信核（任何固件） / cm_7_0 调参固件] → 真实 UART4 实现（THVD1450 帧层）：
 *       cm_7_1 中断驱动 RX（ISR 从逐飞暂存搬入THVD本地ring）+ 前台 thvd1450Poll 排空解析；
 *       cm_7_0 调参固件沿用原行为（comm 仍在 cm_7_0，调参不依赖联机）。
 */

#if defined(CY_CORE_CM7_0) && (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)

/* ===================== cm_7_0 生产态：共享内存镜像实现 ===================== */
#include "coreDataTransfer.h"
#include "zf_common_interrupt.h"

/* volatile：whileProcess 临界区写、500µs ISR 临界区读；volatile 保证逐字段真实内存访问。
 *
 * 临界区用 __get_PRIMASK/__disable_irq/__set_PRIMASK（PRIMASK 存-恢复），**绝不用 SDK 的
 * interrupt_global_disable/enable**：后者是有 bug 的全局计数器(interrupt_global_flag)而非 PRIMASK 存恢复，
 * disable 返回计数器、enable 仅当传 0 才开中断。500µs ISR 高频在此读 linkMirror(GetCommand) 时，若 ISR
 * 恰在前台 enable() 的 __enable_irq() 与 flag++ 之间抢入并自做一次 disable/enable，计数器会上漂；漂到 2
 * 后下一次 disable/enable 不再开中断 → 中断永久关闭 → PIT ISR 不再触发 → 整机卡死(FOLLOW_485 每拍调
 * GetCommand 必现，core0Loop.c 旧注释已实测记录)。PRIMASK 存恢复无此计数器、可重入、ISR 安全。 */
static volatile chassisLinkCommandStruct linkMirror; /* whileProcess 刷新、500µs ISR 临界区读 */
static volatile uint8_t linkAliveMirror = 0u;        /* cm_7_1 发布的链路存活，ISR 直读（单字节原子） */

static void chassisLinkMirrorClearUnsafe(void)
{
    linkMirror.vx = 0.0f;
    linkMirror.vy = 0.0f;
    linkMirror.wz = 0.0f;
    linkMirror.cmd = 0u;
    linkMirror.sysByte = 0u;
    linkMirror.fresh = 0u;
    linkMirror.ageMs = LORA_LINK_TIMEOUT_MS;
    linkAliveMirror = 0u;
}

void chassisLinkInit(void)
{
    chassisLinkMirrorClearUnsafe();
}

void chassisLinkMirrorInvalidate(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    chassisLinkMirrorClearUnsafe();
    __set_PRIMASK(primask);
}

/* whileProcess 调：把 cm_7_1 共享内存命令快照整块应用到本地镜像（短临界区，防 ISR 读撕裂）。
 * 仅在 magic 有效时由 core0Loop 调用。 */
void chassisLinkMirrorApply(const commToControlStruct* s)
{
    uint32_t primask;
    if (0 == s) return;
    primask = __get_PRIMASK();
    __disable_irq();
    linkMirror.vx = s->cmdVx;
    linkMirror.vy = s->cmdVy;
    linkMirror.wz = s->cmdWz;
    linkMirror.cmd = s->cmd;
    linkMirror.sysByte = s->sysByte;
    linkMirror.ageMs = s->linkAlive ? 0u : LORA_LINK_TIMEOUT_MS;
    linkAliveMirror = s->linkAlive ? 1u : 0u;
    __set_PRIMASK(primask);
}

void chassisLinkGetCommand(chassisLinkCommandStruct* out)
{
    uint32_t primask;
    if (0 == out) return;
    primask = __get_PRIMASK();
    __disable_irq();
    *out = linkMirror;
    __set_PRIMASK(primask);
}

uint8_t chassisLinkIsAlive(void)
{
    return linkAliveMirror;
}

uint8_t chassisLinkGetCore0Alive(void)
{
    return (linkAliveMirror && (linkMirror.cmd & CHASSIS_LINK_CMD_CORE0_ALIVE)) ? 1u : 0u;
}

/* cm_7_0 生产态不拥有 UART4：以下为 API 完整性的空实现（不应被本核调用）。 */
void chassisLinkTickMs(void)
{
}
void chassisLinkPoll(void)
{
}
uint8_t chassisLinkCommandReceived(void)
{
    return 0u;
}
void chassisLinkSendTelemetry(float vx, float vy, float yawRate, uint8_t status)
{
    (void) vx;
    (void) vy;
    (void) yawRate;
    (void) status;
}
void chassisLinkSendLoraMotion(float vx, float vy, float wz,
    uint8_t remoteTakeoffReq, uint8_t attitudeFault)
{
    (void) vx;
    (void) vy;
    (void) wz;
    (void) remoteTakeoffReq;
    (void) attitudeFault;
}

#else /* defined(CY_CORE_CM7_1) || (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) */

/* ===================== 真实 UART4 实现（THVD1450 帧层） ===================== */

#include <math.h>
#include <string.h>

#include "THVD1450.h"
#include "THVD1450_protocol.h"
#include "chassisLinkInternal.h"
#include "chassisLinkWireInternal.h"
#include "chassisParamProtocol.h"
#include "paramSyncMailbox.h"
#include "zf_common_interrupt.h"

/*
 *   遥测：手填 payload[0]=类型 + 3×float(小端) + status，经 thvd1450SendBytes 发送（半双工 DE 自管理）。
 *   遥控：thvd1450ReadFrame 取帧，校验 payload[0]==MSG_COMMAND，解出 vx/vy/wz + cmd。
 *   float↔bytes 用 memcpy（不依赖对齐/不违反严格别名）。
 *
 * 命令快照发布：前台 Poll 解析到本地 pending，再在单个关中断临界区内整块发布到 linkCommand，
 *   读方 GetCommand 同样在临界区内整块快照——消除前台逐字段写 vs 读方逐字段读的撕裂
 *   （否则可能读到"新 vx + 旧 wz"的跨帧混合命令）。
 */

#define CHASSIS_LINK_CMD_TIMEOUT_MS   (LORA_LINK_TIMEOUT_MS) /* 遥控超时判链路丢失，复用 LoRa 超时常量 */
#define CHASSIS_LINK_CMD_SANITY_LIMIT (100.0f)               /* 协议层异常值保护；真实限速在 chassisApplication 层 */
#define CHASSIS_LINK_PARAM_GLOBAL_LOST_MS (300u)
#define CHASSIS_LINK_PARAM_TRANSPORT_TIMEOUT_MS (600u)

static chassisLinkCommandStruct linkCommand;    /* 命令快照（前台整块发布，读方整块读，临界区保护）*/
static volatile uint32_t linkCommandAgeMs = 0u; /* 距上次有效遥控帧的 ms（TickMs 累加，收到帧清零）*/
static uint32_t paramRequestSequence;
static uint32_t paramBridgeBootGeneration;
static paramSyncMailboxRequest paramAssembly;
static paramSyncMailboxResponse paramCachedResponse;
static uint32_t paramWireRequest;
static uint32_t paramOwnerBootGeneration;
static uint32_t paramOwnerResponseSequence;
static uint16_t paramExpectedBytes;
static uint16_t paramReceivedBytes;
static uint8_t paramAssemblyActive;
static uint8_t paramCachedResponseValid;
static volatile uint32_t paramQuietMs;
static uint8_t paramGlobalStateBytes[CHASSIS_PARAM_GLOBAL_STATE_BYTES];
static uint8_t paramGlobalRequestBytes[CHASSIS_PARAM_GLOBAL_REQUEST_BYTES];
static paramSyncGlobalState paramGlobalState;
static paramSyncGlobalRequest paramGlobalRequest;
static uint32_t paramGlobalStateAgeMs;
static uint8_t paramGlobalStateStreamSequence, paramGlobalStateMask;
static uint8_t paramGlobalRequestStreamSequence, paramGlobalRequestFragmentIndex;
static uint8_t paramGlobalStateValid, paramGlobalRequestValid;
#if defined(__ICCARM__)
__no_init uint32_t core2ParamBridgeBootRetained;
__no_init uint32_t core2ParamBridgeBootInverseRetained;
#else
static uint32_t core2ParamBridgeBootRetained;
static uint32_t core2ParamBridgeBootInverseRetained;
#endif

static void chassisLinkResetParamTransport(void)
{
    memset(&paramAssembly, 0, sizeof(paramAssembly));
    memset(&paramCachedResponse, 0, sizeof(paramCachedResponse));
    paramWireRequest = 0u;
    paramExpectedBytes = 0u;
    paramReceivedBytes = 0u;
    paramAssemblyActive = 0u;
    paramCachedResponseValid = 0u;
    paramQuietMs = CHASSIS_LINK_PARAM_TRANSPORT_TIMEOUT_MS;
}

static uint8_t chassisLinkSequenceAdvanced(uint32_t candidate,
    uint32_t reference)
{
    uint32_t delta = candidate - reference;
    return (uint8_t) ((delta != 0u) && (delta < 0x80000000u));
}

static void chassisLinkRefreshOwnerResponseBaseline(void)
{
    paramSyncMailboxResponse response;
    if (paramSyncMailboxTryReadResponse(&response) == 0u) return;
    paramOwnerBootGeneration = response.producerBootGeneration;
    paramOwnerResponseSequence = response.sequence;
}

static void chassisLinkSendParamGlobalRequestFragment(void)
{
    chassisParamGlobalFragment fragment;
    uint8_t payload[CHASSIS_PARAM_GLOBAL_FRAME_BYTES];
    uint8_t count = (uint8_t) ((CHASSIS_PARAM_GLOBAL_REQUEST_BYTES +
        CHASSIS_PARAM_GLOBAL_DATA_BYTES - 1u) /
        CHASSIS_PARAM_GLOBAL_DATA_BYTES);
    uint8_t offset, remaining;
    if (paramGlobalRequestValid == 0u) return;
    memset(&fragment, 0, sizeof(fragment));
    fragment.streamSequence = paramGlobalRequestStreamSequence;
    fragment.fragmentIndex = paramGlobalRequestFragmentIndex;
    fragment.fragmentCount = count;
    offset = (uint8_t) (fragment.fragmentIndex * CHASSIS_PARAM_GLOBAL_DATA_BYTES);
    remaining = (uint8_t) (CHASSIS_PARAM_GLOBAL_REQUEST_BYTES - offset);
    fragment.length = (remaining > CHASSIS_PARAM_GLOBAL_DATA_BYTES) ?
        CHASSIS_PARAM_GLOBAL_DATA_BYTES : remaining;
    memcpy(fragment.data, &paramGlobalRequestBytes[offset], fragment.length);
    if ((chassisParamGlobalFragmentEncode(
             CHASSIS_LINK_MSG_PARAM_GLOBAL_REQUEST, &fragment, payload) != 0u) &&
        (thvd1450SendBytes(payload, sizeof(payload)) == THVD1450_STATUS_OK))
    {
        paramGlobalRequestFragmentIndex++;
        if (paramGlobalRequestFragmentIndex >= count)
            paramGlobalRequestFragmentIndex = 0u;
    }
}

static void chassisLinkHandleParamGlobalState(const thvd1450FrameStruct *frame)
{
    chassisParamGlobalFragment fragment;
    uint8_t count = (uint8_t) ((CHASSIS_PARAM_GLOBAL_STATE_BYTES +
        CHASSIS_PARAM_GLOBAL_DATA_BYTES - 1u) /
        CHASSIS_PARAM_GLOBAL_DATA_BYTES);
    uint8_t offset;
    if (chassisParamGlobalFragmentDecode(frame->payload, frame->length,
            CHASSIS_LINK_MSG_PARAM_GLOBAL_STATE, &fragment) == 0u) return;
    if (fragment.streamSequence != paramGlobalStateStreamSequence)
    {
        paramGlobalStateStreamSequence = fragment.streamSequence;
        paramGlobalStateMask = 0u;
    }
    offset = (uint8_t) (fragment.fragmentIndex * CHASSIS_PARAM_GLOBAL_DATA_BYTES);
    if ((fragment.fragmentCount == count) &&
        ((uint16_t) offset + fragment.length <= CHASSIS_PARAM_GLOBAL_STATE_BYTES))
    {
        memcpy(&paramGlobalStateBytes[offset], fragment.data, fragment.length);
        paramGlobalStateMask |= (uint8_t) (1u << fragment.fragmentIndex);
        if (paramGlobalStateMask == (uint8_t) ((1u << count) - 1u))
        {
            if (paramSyncGlobalDecodeState(paramGlobalStateBytes,
                    &paramGlobalState) != 0u)
            {
                paramGlobalStateValid = 1u;
                paramGlobalStateAgeMs = 0u;
                if (((paramGlobalState.flags & PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u) &&
                    (paramGlobalState.requestBootGeneration ==
                        paramGlobalRequest.producerBootGeneration) &&
                    (paramGlobalState.requestSequence == paramGlobalRequest.sequence))
                    paramGlobalRequestValid = 0u;
            }
            paramGlobalStateMask = 0u;
        }
    }
    else
    {
        paramGlobalStateMask = 0u;
    }
    chassisLinkSendParamGlobalRequestFragment();
}

static uint8_t chassisLinkPublishParamAssembly(void)
{
    paramAssemblyActive = 0u;
    paramAssembly.dataLength = paramExpectedBytes;
    paramRequestSequence++;
    if (paramRequestSequence == 0u) paramRequestSequence = 1u;
    paramAssembly.producerBootGeneration = paramBridgeBootGeneration;
    paramAssembly.sequence = paramRequestSequence;
    paramAssembly.transactionId = paramRequestSequence;
    paramAssembly.offset = paramRequestSequence;
    paramAssembly.slot = (paramExpectedBytes != 0u) ? paramAssembly.data[0] : 0u;
    if (paramSyncMailboxPublishRequest(&paramAssembly) == 0u)
    {
        chassisLinkResetParamTransport();
        return 0u;
    }
    paramQuietMs = 0u;
    return 1u;
}

static void chassisLinkHandleParamRequest(const thvd1450FrameStruct* frame)
{
    chassisParamFrame wire;
    chassisParamFrame reply;
    paramSyncMailboxResponse response;
    uint8_t payload[CHASSIS_PARAM_FRAME_BYTES];
    uint8_t i;
    if (chassisParamDecode(frame->payload, frame->length,
            CHASSIS_LINK_MSG_PARAM_REQUEST, &wire) == 0u) return;
    paramQuietMs = 0u;
    reply = wire;
    reply.status = CHASSIS_PARAM_STATUS_PENDING;
    reply.length = 0u;
    if (wire.op == CHASSIS_PARAM_OP_POLL)
    {
        uint16_t remaining;
        if ((wire.target != 2u) || (wire.reserved != 0u) ||
            (wire.requestId == 0u) ||
            (wire.requestId != paramWireRequest))
        {
            reply.status = PARAM_SYNC_STATUS_REJECTED;
        }
        else
        {
        if ((!paramCachedResponseValid) &&
            paramSyncMailboxTryReadResponse(&response) &&
            (response.transactionId == paramAssembly.transactionId) &&
            (response.offset == paramAssembly.offset) &&
            (response.op == paramAssembly.op) &&
            (response.slot == paramAssembly.slot) &&
            (response.target == paramAssembly.target))
        {
            if ((response.producerBootGeneration == 0u) ||
                ((paramOwnerBootGeneration != 0u) &&
                 (response.producerBootGeneration !=
                    paramOwnerBootGeneration)))
            {
                if (response.producerBootGeneration != 0u)
                {
                    paramOwnerBootGeneration = response.producerBootGeneration;
                    paramOwnerResponseSequence = response.sequence;
                }
                chassisLinkResetParamTransport();
                reply.status = CHASSIS_PARAM_OWNER_RESTART;
            }
            else if ((paramOwnerBootGeneration != 0u) &&
                     (chassisLinkSequenceAdvanced(response.sequence,
                          paramOwnerResponseSequence) == 0u))
            {
                /* Shared response is a non-consuming latest snapshot.  The
                 * response observed before this request is only a baseline;
                 * accepting it would replay an old owner result after either
                 * side restarts with repeated wire/request identities. */
            }
            else
            {
                paramOwnerBootGeneration = response.producerBootGeneration;
                paramOwnerResponseSequence = response.sequence;
                paramCachedResponse = response;
                paramCachedResponseValid = 1u;
            }
        }
        if (paramCachedResponseValid &&
            (paramCachedResponse.transactionId == paramAssembly.transactionId))
        {
            reply.op = paramCachedResponse.op;
            reply.reserved = 0u;
            reply.target = paramCachedResponse.target;
            reply.status = (uint8_t) (paramCachedResponse.status &
                                      CHASSIS_PARAM_STATUS_MASK);
            reply.offset = wire.offset;
            if (wire.offset > paramCachedResponse.dataLength)
            {
                reply.status = PARAM_SYNC_STATUS_INVALID;
            }
            else
            {
                remaining = (uint16_t) (paramCachedResponse.dataLength - wire.offset);
                reply.length = (remaining > CHASSIS_PARAM_DATA_BYTES) ? CHASSIS_PARAM_DATA_BYTES : (uint8_t) remaining;
                for (i = 0u; i < reply.length; i++)
                    reply.data[i] = paramCachedResponse.data[wire.offset + i];
                if (remaining > reply.length)
                    reply.status |= CHASSIS_PARAM_TRANSPORT_MORE;
            }
        }
        }
    }
    else if ((wire.status & CHASSIS_PARAM_TRANSPORT_BEGIN) != 0u)
    {
        if ((wire.target != 2u) || (wire.reserved != 0u) ||
            (wire.offset > PARAM_SYNC_MAILBOX_DATA_MAX))
        {
            chassisLinkResetParamTransport();
            reply.status = PARAM_SYNC_STATUS_REJECTED;
        }
        else if ((wire.requestId == paramWireRequest) &&
                 (wire.op == paramAssembly.op) &&
                 (wire.reserved == 0u) &&
                 (wire.target == paramAssembly.target) &&
                 (wire.offset == paramExpectedBytes))
        {
            /* 丢失应答后的 BEGIN 重传必须保持已接收进度与 owner 应答。 */
        }
        else
        {
            /* 新事务发布前只读取一次owner response作为反重放基线；禁止在
             * 每轮UART排空前扫描512B共享邮箱。 */
            chassisLinkRefreshOwnerResponseBaseline();
            chassisLinkResetParamTransport();
            memset(&paramAssembly, 0, sizeof(paramAssembly));
            paramWireRequest = wire.requestId;
            paramExpectedBytes = wire.offset;
            paramReceivedBytes = 0u;
            paramAssembly.op = wire.op;
            paramAssembly.target = wire.target;
            paramAssemblyActive = 1u;
            paramQuietMs = 0u;
            if ((paramExpectedBytes == 0u) &&
                (chassisLinkPublishParamAssembly() == 0u))
                reply.status = PARAM_SYNC_STATUS_FAILED;
        }
    }
    else if ((wire.requestId == paramWireRequest) &&
             (wire.op == paramAssembly.op) && (wire.reserved == 0u) &&
             (wire.target == paramAssembly.target) &&
             ((uint32_t) wire.offset + wire.length <= paramExpectedBytes))
    {
        if (wire.offset < paramReceivedBytes)
        {
            if (((uint32_t) wire.offset + wire.length > paramReceivedBytes) ||
                (memcmp(&paramAssembly.data[wire.offset], wire.data,
                     wire.length) != 0))
            {
                chassisLinkResetParamTransport();
                reply.status = PARAM_SYNC_STATUS_INVALID;
            }
        }
        else if (paramAssemblyActive && wire.offset == paramReceivedBytes)
        {
            memcpy(&paramAssembly.data[paramReceivedBytes], wire.data, wire.length);
            paramReceivedBytes = (uint16_t) (paramReceivedBytes + wire.length);
            if (paramReceivedBytes == paramExpectedBytes)
            {
                if (chassisLinkPublishParamAssembly() == 0u)
                    reply.status = PARAM_SYNC_STATUS_FAILED;
            }
        }
        else
        {
            chassisLinkResetParamTransport();
            reply.status = PARAM_SYNC_STATUS_INVALID;
        }
    }
    else
    {
        chassisLinkResetParamTransport();
        reply.status = PARAM_SYNC_STATUS_INVALID;
    }
    if (chassisParamEncode(CHASSIS_LINK_MSG_PARAM_RESPONSE, &reply, payload))
        (void) thvd1450SendBytes(payload, CHASSIS_PARAM_FRAME_BYTES);
}

/* 遥控量有限性 + 粗幅值校验：vx/vy=m/s，wz=rad/s。
 * 这里仅拒绝 NaN/Inf/极端异常帧，真实 RS-485 独立限速在 chassisApplicationApplyCommandWithLimit。 */
uint8_t chassisLinkCommandValid(float vx, float vy, float wz)
{
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) return 0u;
    if (vx > CHASSIS_LINK_CMD_SANITY_LIMIT || vx < -CHASSIS_LINK_CMD_SANITY_LIMIT) return 0u;
    if (vy > CHASSIS_LINK_CMD_SANITY_LIMIT || vy < -CHASSIS_LINK_CMD_SANITY_LIMIT) return 0u;
    if (wz > CHASSIS_LINK_CMD_SANITY_LIMIT || wz < -CHASSIS_LINK_CMD_SANITY_LIMIT) return 0u;
    return 1u;
}

void chassisLinkDecodeCommand(const thvd1450FrameStruct* frame,
    chassisLinkCommandDecodeStruct* decoded)
{
    decoded->vx = 0.0f;
    decoded->vy = 0.0f;
    decoded->wz = 0.0f;
    decoded->cmd = 0u;
    decoded->sysByte = 0u;
    decoded->valid = 0u;

    if (frame->length < CHASSIS_LINK_COMMAND_BASE_LENGTH || frame->payload[CHASSIS_LINK_TYPE_OFFSET] != CHASSIS_LINK_MSG_COMMAND)
    {
        return;
    }

    chassisLinkWireDecodeVector(frame->payload,
        &decoded->vx, &decoded->vy, &decoded->wz);
    if (!chassisLinkCommandValid(decoded->vx, decoded->vy, decoded->wz)) return;

    decoded->cmd = frame->payload[CHASSIS_LINK_CONTROL_OFFSET];
    decoded->sysByte = (frame->length >= CHASSIS_LINK_COMMAND_LENGTH)
                           ? frame->payload[CHASSIS_LINK_SYSBYTE_OFFSET]
                           : 0u;
    decoded->valid = 1u;
}

static void chassisLinkSendReply(uint8_t type, float vx, float vy, float wz, uint8_t control)
{
    uint8_t payload[CHASSIS_LINK_TELEMETRY_LENGTH];
    chassisLinkWireEncodeVector(payload, type, vx, vy, wz);
    payload[CHASSIS_LINK_CONTROL_OFFSET] = control;
    thvd1450SendBytes(payload, (uint8_t) sizeof(payload)); /* 阻塞发送，内部切 DE */
}

void chassisLinkInit(void)
{
    uint32_t nextBootInverse;
    paramSyncMailboxRequest previousRequest;

    thvd1450Init();
    paramBridgeBootGeneration = chassisLinkNextParamBridgeBootGeneration(
        core2ParamBridgeBootRetained, core2ParamBridgeBootInverseRetained,
        &nextBootInverse);
    paramRequestSequence = 0u;
    if (paramSyncMailboxTryReadRequest(&previousRequest) != 0u)
    {
        /* Work RAM survives a single-core reset.  Use the actual last
         * published mailbox identity as the new baseline, not only __no_init
         * retained state, so cold/torn bridge restarts cannot reproduce the
         * owner service's (producerBoot, sequence) de-dup tuple. */
        paramBridgeBootGeneration = previousRequest.producerBootGeneration + 1u;
        if (paramBridgeBootGeneration == 0u)
            paramBridgeBootGeneration = 1u;
        nextBootInverse = ~paramBridgeBootGeneration;
        paramRequestSequence = previousRequest.sequence;
    }
    core2ParamBridgeBootRetained = paramBridgeBootGeneration;
    core2ParamBridgeBootInverseRetained = nextBootInverse;
    chassisLinkResetParamTransport();
    paramOwnerBootGeneration = 0u;
    paramOwnerResponseSequence = 0u;
    chassisLinkRefreshOwnerResponseBaseline();
    memset(paramGlobalStateBytes, 0, sizeof(paramGlobalStateBytes));
    memset(paramGlobalRequestBytes, 0, sizeof(paramGlobalRequestBytes));
    memset(&paramGlobalState, 0, sizeof(paramGlobalState));
    memset(&paramGlobalRequest, 0, sizeof(paramGlobalRequest));
    paramGlobalStateAgeMs = CHASSIS_LINK_PARAM_GLOBAL_LOST_MS;
    paramGlobalStateStreamSequence = 0u;
    paramGlobalStateMask = 0u;
    paramGlobalRequestStreamSequence = 0u;
    paramGlobalRequestFragmentIndex = 0u;
    paramGlobalStateValid = 0u;
    paramGlobalRequestValid = 0u;
    linkCommand.vx = 0.0f;
    linkCommand.vy = 0.0f;
    linkCommand.wz = 0.0f;
    linkCommand.cmd = 0u;
    linkCommand.sysByte = 0u;
    linkCommand.fresh = 0u;
    linkCommand.ageMs = CHASSIS_LINK_CMD_TIMEOUT_MS;
    linkCommandAgeMs = CHASSIS_LINK_CMD_TIMEOUT_MS;
}

void chassisLinkSendTelemetry(float vx, float vy, float yawRate, uint8_t status)
{
    chassisLinkSendReply(CHASSIS_LINK_MSG_TELEMETRY, vx, vy, yawRate, status);
}

void chassisLinkSendLoraMotion(float vx, float vy, float wz,
    uint8_t remoteTakeoffReq, uint8_t attitudeFault)
{
    uint8_t flags = remoteTakeoffReq ? CHASSIS_LINK_LORA_FLAG_TAKEOFF_REQ : 0u;
    if (attitudeFault != 0u) flags |= CHASSIS_LINK_LORA_FLAG_ATTITUDE_FAULT;
    chassisLinkSendReply(CHASSIS_LINK_MSG_LORA_MOTION, vx, vy, wz, flags);
}

void chassisLinkPoll(void)
{
    thvd1450FrameStruct frame;
    chassisLinkCommandStruct pending;
    uint8_t gotValid = 0u;

    /* 参数桥缓存只允许覆盖一次有界的重传窗口。Core1 网关重启时会先
     * 静默等待超过该窗口；因此即使其 __no_init 事务号因冷启动或写裂
     * 从 1 重新开始，也不能命中本核上一会话的缓存响应。控制链失联时
     * 同步撤销缓存，避免无主会话长期保留。这里只在前台改组装状态，
     * 1 ms Tick 仅推进 volatile 年龄，避免 ISR/前台竞争。 */
    if (((paramQuietMs >= CHASSIS_LINK_PARAM_TRANSPORT_TIMEOUT_MS) ||
         (linkCommandAgeMs >= CHASSIS_LINK_CMD_TIMEOUT_MS)) &&
        ((paramWireRequest != 0u) || (paramAssemblyActive != 0u) ||
         (paramCachedResponseValid != 0u)))
    {
        chassisLinkResetParamTransport();
    }
    thvd1450Poll(); /* 排空 UART 接收 ring 喂 parser */

    pending.vx = 0.0f;
    pending.vy = 0.0f;
    pending.wz = 0.0f;
    pending.cmd = 0u;
    pending.sysByte = 0u;

    /* 取尽当前队列中所有帧，保留最新一条有效 MSG_COMMAND（ReadFrame 成功返回 STATUS_OK，无帧返回 NO_FRAME）。
     * 有限性 + 幅值校验任一不过 → 丢弃该帧，不刷新链路年龄（等同未收到，维持失链急停）。 */
    while (thvd1450ReadFrame(&frame) == THVD1450_STATUS_OK)
    {
        chassisLinkCommandDecodeStruct decoded;
        if ((frame.length == CHASSIS_PARAM_FRAME_BYTES) &&
            (frame.payload[0] == CHASSIS_LINK_MSG_PARAM_REQUEST))
        {
            chassisLinkHandleParamRequest(&frame);
            continue; /* 参数帧绝不刷新 command freshness。 */
        }
        if ((frame.length == CHASSIS_PARAM_GLOBAL_FRAME_BYTES) &&
            (frame.payload[0] == CHASSIS_LINK_MSG_PARAM_GLOBAL_STATE))
        {
            chassisLinkHandleParamGlobalState(&frame);
            continue; /* 全核参数状态与控制命令新鲜度正交。 */
        }
        chassisLinkDecodeCommand(&frame, &decoded);
        if (decoded.valid)
        {
            pending.vx = decoded.vx;
            pending.vy = decoded.vy;
            pending.wz = decoded.wz;
            pending.cmd = decoded.cmd;
            pending.sysByte = decoded.sysByte;
            gotValid = 1u;
        }
    }

    if (gotValid)
    {
        /* 整块发布命令快照 + 清链路年龄（单临界区，防读方读到跨帧混合命令）。fresh 仅前台用，临界区外置。
         * PRIMASK 存-恢复，绝不用 SDK interrupt_global_disable/enable（坏计数器：前台 Poll 与 PIT 读
         * 高频交错会令 interrupt_global_flag 上漂致中断永久关闭、整机卡死；详见 cm_7_0 镜像段注释）。 */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        linkCommand.vx = pending.vx;
        linkCommand.vy = pending.vy;
        linkCommand.wz = pending.wz;
        linkCommand.cmd = pending.cmd;
        linkCommand.sysByte = pending.sysByte;
        linkCommandAgeMs = 0u;
        __set_PRIMASK(primask);
        linkCommand.fresh = 1u;
    }
    else
    {
        linkCommand.fresh = 0u;
    }
}

void chassisLinkTickMs(void)
{
    /* 1ms 累加链路年龄，饱和于超时阈值（uint32 不回卷）*/
    if (linkCommandAgeMs < CHASSIS_LINK_CMD_TIMEOUT_MS)
    {
        linkCommandAgeMs++;
    }
    if (paramQuietMs < CHASSIS_LINK_PARAM_TRANSPORT_TIMEOUT_MS)
        paramQuietMs++;
    if (paramGlobalStateAgeMs < CHASSIS_LINK_PARAM_GLOBAL_LOST_MS)
        paramGlobalStateAgeMs++;
}

void chassisLinkGetCommand(chassisLinkCommandStruct* out)
{
    uint32_t primask;
    if (out == 0) return;
    /* 整块快照（与 Poll 的整块发布对称），消除读到跨帧混合命令的撕裂。
     * PRIMASK 存-恢复，绝不用 SDK interrupt_global_disable/enable（坏计数器，详见镜像段注释）。 */
    primask = __get_PRIMASK();
    __disable_irq();
    out->vx = linkCommand.vx;
    out->vy = linkCommand.vy;
    out->wz = linkCommand.wz;
    out->cmd = linkCommand.cmd;
    out->sysByte = linkCommand.sysByte;
    out->ageMs = linkCommandAgeMs;
    __set_PRIMASK(primask);
    out->fresh = linkCommand.fresh;
}

uint8_t chassisLinkGetParamGlobalState(paramSyncGlobalState *state)
{
    if ((state == 0) || (paramGlobalStateValid == 0u) ||
        (paramGlobalStateAgeMs >= CHASSIS_LINK_PARAM_GLOBAL_LOST_MS) ||
        (paramSyncGlobalStateIsValid(&paramGlobalState) == 0u)) return 0u;
    *state = paramGlobalState;
    return 1u;
}

void chassisLinkSetParamGlobalRequest(const paramSyncGlobalRequest *request,
    uint8_t valid)
{
    if ((valid == 0u) || (request == 0) ||
        (paramSyncGlobalRequestIsValid(request) == 0u) ||
        (request->origin != 2u))
    {
        paramGlobalRequestValid = 0u;
        return;
    }
    if ((paramGlobalRequestValid == 0u) ||
        (request->producerBootGeneration !=
            paramGlobalRequest.producerBootGeneration) ||
        (request->sequence != paramGlobalRequest.sequence))
    {
        paramGlobalRequest = *request;
        paramSyncGlobalEncodeRequest(request, paramGlobalRequestBytes);
        paramGlobalRequestStreamSequence++;
        if (paramGlobalRequestStreamSequence == 0u)
            paramGlobalRequestStreamSequence = 1u;
        paramGlobalRequestFragmentIndex = 0u;
    }
    paramGlobalRequestValid = 1u;
}

uint8_t chassisLinkIsAlive(void)
{
    return (linkCommandAgeMs < CHASSIS_LINK_CMD_TIMEOUT_MS) ? 1u : 0u;
}

uint8_t chassisLinkGetCore0Alive(void)
{
    /* core1 经 RS-485 cmd bit4 转告"core0 核间链路活"。485 失链时不信陈旧位 → 0。
     * linkCommand.cmd 单字节读原子（Poll 在临界区整块发布），无需关中断。 */
    if (!chassisLinkIsAlive()) return 0u;
    return (linkCommand.cmd & CHASSIS_LINK_CMD_CORE0_ALIVE) ? 1u : 0u;
}

uint8_t chassisLinkCommandReceived(void)
{
    /* fresh 由 chassisLinkPoll 每次置：收到有效命令=1，否则=0。供请求-应答触发应答帧。 */
    return linkCommand.fresh;
}

#endif /* gate */
