#include "loraRemote.h"

#include "configChassisRemote.h"
#include "configCore2Build.h" /* CORE2_BUILD_MODE */

/*
 * LoRa3A22 双摇杆遥控适配层。双实现按「核 + 固件」选择（IAR 预定义 CY_CORE_CM7_0/CM7_1）：
 *
 *   [cm_7_0 控制核 + 生产固件] → 镜像实现：不拥有 UART1。LoRa 收发/解码/chord 状态机已搬到
 *       cm_7_1 通信核，本核仅通过 coreDataTransfer 读 cm_7_1 发布的 LoRa 解码快照。getter API 不变，
 *       由 whileProcess 调 loraRemoteMirrorApply 刷新；单按边沿经 recordSeq/replaySeq 单调计数交付。
 *
 *   [cm_7_1 通信核（任何固件） / cm_7_0 调参固件] → 真实 UART1 实现：cm_7_1 中断驱动 RX
 *       （ISR 填 SeekFree 软件缓冲）+ 前台 loraRemotePoll 排空解析 + 1ms tick 维护超时/chord/edge。
 */

/* 摇杆原始值 -> 物理量。
 * 死区内强制 0; 死区外把 [DEADZONE, RANGE] 线性映射到 [0, MAX]; 超出 RANGE 钳位。 */
static float loraRemoteStickToFloat(int16_t raw, float maxOutput, float deadzone)
{
    float magnitude;
    float direction;
    float scale;
    float result;

    if (maxOutput <= 0.0f) return 0.0f;
    if (deadzone < 0.0f) deadzone = 0.0f;
    if (deadzone >= (float) LORA_STICK_RANGE) return 0.0f;

    if (raw >= 0)
    {
        direction = 1.0f;
        magnitude = (float) raw;
    }
    else
    {
        direction = -1.0f;
        magnitude = (float) (-(int32_t) raw);
    }

    if (magnitude <= deadzone)
        return 0.0f;
    if (magnitude >= (float) LORA_STICK_RANGE)
        return (direction > 0.0f) ? maxOutput : -maxOutput;

    scale = (magnitude - deadzone) / ((float) LORA_STICK_RANGE - deadzone);
    result = scale * maxOutput;
    return (direction > 0.0f) ? result : -result;
}

chassisMotionCommandStruct loraRemoteMapRawMotion(
    loraRemoteRawMotionStruct raw,
    float vMaxMps,
    float wzMaxRadps,
    float deadzone)
{
    chassisMotionCommandStruct command;
    command.vx = LORA_VX_INPUT_DIR * loraRemoteStickToFloat(raw.vxRaw, vMaxMps, deadzone);
    command.vy = LORA_VY_INPUT_DIR * loraRemoteStickToFloat(raw.vyRaw, vMaxMps, deadzone);
    command.wz = LORA_WZ_INPUT_DIR * loraRemoteStickToFloat(raw.wzRaw, wzMaxRadps, deadzone);
    return command;
}

#if defined(CY_CORE_CM7_0) && (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)

/* ===================== cm_7_0 生产态：共享内存镜像实现 ===================== */
#include "coreDataTransfer.h"
#include "zf_common_interrupt.h"

/* volatile：whileProcess 临界区写、500µs ISR(loraRemoteGetMotion) 临界区读。临界区已是编译屏障，
 * volatile 再保证逐字段真实内存访问（60A 电机安全裕度，与 chassisLink linkMirror 同处理）。 */
static volatile loraRemoteRawMotionStruct loraRawMirror = {0, 0, 0};
static volatile uint8_t loraUnlockedMirror = 0u;
static volatile uint8_t loraLinkAliveMirror = 0u;
static volatile uint8_t loraTakeoffReqMirror = 0u;
static volatile uint8_t loraRemoteRecordEdgePending = 0u; /* 前台 apply 置，500µs ISR 读-清 */
static volatile uint8_t loraRemoteReplayEdgePending = 0u;
static uint32_t loraLastRecordSeq = 0u; /* 仅前台 apply 访问 */
static uint32_t loraLastReplaySeq = 0u;
static uint8_t loraMirrorInited = 0u; /* 首次 apply 同步 seq 基线，防 boot 伪边沿 */
static float loraVMaxMps = LORA_V_MAX_MPS;
static float loraWzMaxRadps = LORA_WZ_MAX_RADPS;
static float loraStickDeadzone = (float) LORA_STICK_DEADZONE;

static void loraRemoteMirrorClearUnsafe(void)
{
    loraRawMirror.vxRaw = 0;
    loraRawMirror.vyRaw = 0;
    loraRawMirror.wzRaw = 0;
    loraUnlockedMirror = 0u;
    loraLinkAliveMirror = 0u;
    loraTakeoffReqMirror = 0u;
    loraRemoteRecordEdgePending = 0u;
    loraRemoteReplayEdgePending = 0u;
}

void loraRemoteInit(void)
{
    loraRemoteMirrorClearUnsafe();
    loraLastRecordSeq = 0u;
    loraLastReplaySeq = 0u;
    loraMirrorInited = 0u;
}

void loraRemoteApplyParams(const loraRemoteParamViewStruct *params)
{
    if (params == 0) return;
    loraVMaxMps = params->vMaxMps;
    loraWzMaxRadps = params->wzMaxRadps;
    loraStickDeadzone = params->stickDeadzone;
}

void loraRemoteMirrorInvalidate(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    loraRemoteMirrorClearUnsafe();
    __set_PRIMASK(primask);
    loraMirrorInited = 0u;
}

/* whileProcess 调：把 cm_7_1 发布的 LoRa 解码快照刷新到本地镜像。仅 magic 有效时调用。 */
void loraRemoteMirrorApply(const commToControlStruct* s)
{
    uint32_t primask;
    if (0 == s) return;

    /* PRIMASK 存-恢复，绝不用 SDK interrupt_global_disable/enable（坏计数器，ISR 高频用会上漂致中断
     * 永久关闭整机卡死；详见 chassisLink.c 镜像段注释）。 */
    primask = __get_PRIMASK();
    __disable_irq();
    loraRawMirror.vxRaw = s->loraVxRaw;
    loraRawMirror.vyRaw = s->loraVyRaw;
    loraRawMirror.wzRaw = s->loraWzRaw;
    loraUnlockedMirror = s->loraUnlocked;
    loraLinkAliveMirror = s->loraLinkAlive;
    loraTakeoffReqMirror = s->takeoffReq;
    __set_PRIMASK(primask);

    /* 单按边沿：seq 正增量触发一次。首次 apply 同步基线（不触发），防 cm_7_1 早启时 boot 伪边沿。 */
    if (!loraMirrorInited)
    {
        loraLastRecordSeq = s->recordSeq;
        loraLastReplaySeq = s->replaySeq;
        loraMirrorInited = 1u;
    }
    else
    {
        if (s->recordSeq != loraLastRecordSeq)
        {
            loraRemoteRecordEdgePending = 1u;
            loraLastRecordSeq = s->recordSeq;
        }
        if (s->replaySeq != loraLastReplaySeq)
        {
            loraRemoteReplayEdgePending = 1u;
            loraLastReplaySeq = s->replaySeq;
        }
    }
}

chassisMotionCommandStruct loraRemoteGetMotion(void)
{
    return loraRemoteGetMotionForGate(loraUnlockedMirror);
}

chassisMotionCommandStruct loraRemoteGetMotionForGate(uint8_t driveGate)
{
    chassisMotionCommandStruct c;
    loraRemoteRawMotionStruct raw;
    c.vx = 0.0f;
    c.vy = 0.0f;
    c.wz = 0.0f;
    if (!driveGate || !loraLinkAliveMirror) return c;
    raw = loraRemoteGetRawMotion();
    c = loraRemoteMapRawMotion(
        raw,
        loraVMaxMps,
        loraWzMaxRadps,
        loraStickDeadzone);
    return c;
}

uint8_t loraRemoteIsLinkAlive(void)
{
    return loraLinkAliveMirror;
}
uint8_t loraRemoteIsUnlocked(void)
{
    return loraUnlockedMirror;
}
uint8_t loraRemoteGetRemoteTakeoffReq(void)
{
    return loraTakeoffReqMirror;
}

loraRemoteRawMotionStruct loraRemoteGetRawMotion(void)
{
    loraRemoteRawMotionStruct raw;
    uint32_t primask = __get_PRIMASK(); /* 绝不用 SDK interrupt_global_*（坏计数器，ISR 高频致卡死）*/
    __disable_irq();
    raw.vxRaw = loraRawMirror.vxRaw;
    raw.vyRaw = loraRawMirror.vyRaw;
    raw.wzRaw = loraRawMirror.wzRaw;
    __set_PRIMASK(primask);
    return raw;
}

/* cm_7_0 生产态不拥有 UART1：以下为 API 完整性的空实现（不应被本核调用）。 */
void loraRemotePoll(void)
{
}
void loraRemoteTickMs(uint8_t standalone)
{
    (void) standalone;
}

void loraRemoteGetSnapshot(loraRemoteSnapshotStruct *out)
{
    uint8_t i;
    uint32_t primask;

    if (0 == out) return;
    for (i = 0u; i < 4u; i++)
    {
        out->joystick[i] = 0;
        out->key[i] = 0u;
        out->switchKey[i] = 0u;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    out->joystick[0] = loraRawMirror.vyRaw;
    out->joystick[1] = loraRawMirror.vxRaw;
    out->joystick[2] = loraRawMirror.wzRaw;
    out->frameSeq = 0u;
    out->linkAlive = loraLinkAliveMirror;
    out->unlocked = loraUnlockedMirror;
    out->takeoffReq = loraTakeoffReqMirror;
    __set_PRIMASK(primask);
}

#else /* defined(CY_CORE_CM7_1) || (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) */

/* ===================== 真实 UART1 实现 ===================== */

#include <string.h>

#include "zf_device_lora3a22.h"

#include "zf_common_interrupt.h"

static volatile uint8_t loraRemoteIsUnlockedFlag = 0u;
static volatile uint8_t loraRemoteRecordEdgePending = 0u;
static volatile uint8_t loraRemoteReplayEdgePending = 0u;

static volatile uint8_t loraRemotePrevS3 = 0u;
static volatile uint8_t loraRemotePrevS4 = 0u;
static volatile uint8_t loraRemoteChordArmed = 0u;
static volatile uint8_t loraRemoteKeyFramePrimed = 0u;
static volatile uint8_t loraRemoteModePrimed = 0u;
static volatile uint8_t loraRemoteLastStandalone = 0u;
static volatile uint8_t loraRemoteChordFrameCount = 0u;
static volatile uint8_t loraRemoteReleaseFrameCount = 0u;
static volatile uint32_t loraRemoteLastKeyFrameSeq = 0u;
static volatile uint32_t loraRemoteKeyTickMs = 0u;
static volatile uint32_t loraRemoteChordStartMs = 0u;
static volatile uint32_t loraRemoteReleaseStartMs = 0u;

static volatile uint16_t loraRemoteSilentMs = 0u;

/* 联机双肩键请求保持倒计时(1ms/tick)：覆盖至少三个200ms STATUS发布机会，降低单帧
 * 丢失/调度相位导致模式2人工缓降未送达的概率；归零后由低电平重新武装下一次请求。 */
#define LORA_TAKEOFF_REQ_HOLD_TICKS (700u)
static volatile uint16_t loraRemoteTakeoffReqTicks = 0u;

/* 前台轮询接收快照（cm_7_1 中断驱动 RX 填 SeekFree 软件缓冲，loraRemotePoll 前台逐字节解析后
 * 整块发布到 loraSnapshot；PIT 侧 Tick/GetMotion 临界区整块读，消除「前台写 18 字节 vs PIT 读」撕裂）。
 * loraParseBuf/Len 为前台解析状态，仅 loraRemotePoll 单上下文访问。 */
static volatile lora3a22_uart_transfer_dat_struct loraSnapshot;
static volatile uint32_t loraRemoteFrameSeq = 0u;
#if !(defined(CY_CORE_CM7_0) && (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) \
    && (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST))
static uint8_t loraParseBuf[LORA3A22_DATA_LEN];
static uint8_t loraParseLen = 0u;
#endif

void loraRemoteInit(void)
{
    lora3a22_init();

    /* 驱动静态初始化把 state_flag 置 1, 这里强制为 0
     * 避免上电瞬间还未收到第一帧就被当作链路存活
     */
    lora3a22_state_flag = 0u;
    lora3a22_finsh_flag = 0u;
    lora3a22_response_time = 0u;

    loraRemoteIsUnlockedFlag = 0u;
    loraRemoteRecordEdgePending = 0u;
    loraRemoteReplayEdgePending = 0u;
    loraRemotePrevS3 = 0u;
    loraRemotePrevS4 = 0u;
    loraRemoteChordArmed = 0u;
    loraRemoteKeyFramePrimed = 0u;
    loraRemoteModePrimed = 0u;
    loraRemoteLastStandalone = 0u;
    loraRemoteChordFrameCount = 0u;
    loraRemoteReleaseFrameCount = 0u;
    loraRemoteLastKeyFrameSeq = 0u;
    loraRemoteKeyTickMs = 0u;
    loraRemoteChordStartMs = 0u;
    loraRemoteReleaseStartMs = 0u;
    loraRemoteSilentMs = 0u;
    loraRemoteTakeoffReqTicks = 0u;
    loraRemoteFrameSeq = 0u;

    /* 中断驱动 RX：本实现运行在 cm_7_1 通信核（控制环在 cm_7_0，与此 UART 中断完全隔离），
     * 故重新启用 UART1 RX 中断——SeekFree uart_query_byte 依赖 RX ISR 填软件缓冲，否则
     * loraRemotePoll 永远排空不到字节。lora3a22_init 已注册轻量缓冲填充 ISR；前台 loraRemotePoll
     * 排空 + 解析，重活不在 ISR 内。RX 悬空/噪声的中断风暴只拖慢空闲的 cm_7_1，不影响 cm_7_0 500µs PIT。 */
    uart_rx_interrupt(LORA3A22_UART_INDEX, 1u);
#if !(defined(CY_CORE_CM7_0) && (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) \
    && (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST))
    loraParseLen = 0u;
#endif
    memset((void *) &loraSnapshot, 0, sizeof(loraSnapshot));
}

void loraRemoteApplyParams(const loraRemoteParamViewStruct *params)
{
    (void) params;
}

/* 前台轮询排空 UART1 LoRa FIFO + 逐字节解析（复刻 lora3a22_uart_callback 的起始位/长度/和校验，
 * 但在前台执行、用 uart_query_byte 返回值控制 byte budget）。解析成功整块发布到 loraSnapshot
 * （关中断临界区）+ 置 state/finsh 标志（驱动全局 vuint8，供 loraRemoteTickMs 维护超时）。 */
void loraRemotePoll(void)
{
#if defined(CY_CORE_CM7_0) && (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) \
    && (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST)
    uint32_t primask;

    /* cm_7_0 LoRa 调试固件沿用既有 SDK ISR 解析路径；前台 owner 只接收完整帧快照，
     * 不改变 ISR、UART FIFO 或驱动回调所有权。 */
    primask = __get_PRIMASK();
    __disable_irq();
    if (lora3a22_finsh_flag != 0u)
    {
        lora3a22_finsh_flag = 0u;
        memcpy((void *) &loraSnapshot, &lora3a22_uart_transfer, sizeof(loraSnapshot));
        loraRemoteFrameSeq++;
    }
    __set_PRIMASK(primask);
#else
    uint8_t budget = LORA_POLL_BYTE_BUDGET;
    uint8_t byte;

    while ((budget > 0u) && uart_query_byte(LORA3A22_UART_INDEX, &byte))
    {
        budget--;
        loraParseBuf[loraParseLen] = byte;
        loraParseLen++;

        if ((loraParseLen == 1u) && (loraParseBuf[0] != LORA3A22_FRAME_STAR))
        {
            loraParseLen = 0u; /* 起始位不符，丢弃重新对齐 */
            continue;
        }
        if (loraParseLen >= (uint8_t) LORA3A22_DATA_LEN)
        {
            uint8_t parity = loraParseBuf[1];
            uint8_t sum = 0u;
            uint8_t i;
            loraParseBuf[1] = 0u; /* 校验位本身不计入和（与驱动 callback 一致）*/
            for (i = 0u; i < (uint8_t) LORA3A22_DATA_LEN; i++)
            {
                sum = (uint8_t) (sum + loraParseBuf[i]);
            }
            if (sum == parity)
            {
                /* PRIMASK 存-恢复，绝不用 SDK interrupt_global_disable/enable（坏计数器：前台 Poll 与
                 * PIT 读高频交错令 interrupt_global_flag 上漂致中断永久关闭整机卡死；详见 chassisLink.c 注释）。 */
                uint32_t primask;
                loraParseBuf[1] = parity;
                primask = __get_PRIMASK();
                __disable_irq();
                memcpy((void *) &loraSnapshot, loraParseBuf, sizeof(loraSnapshot));
                loraRemoteFrameSeq++;
                __set_PRIMASK(primask);
                lora3a22_finsh_flag = 1u;
                lora3a22_state_flag = 1u;
            }
            loraParseLen = 0u;
        }
    }
#endif
}

void loraRemoteTickMs(uint8_t standalone)
{
    uint8_t curS3;
    uint8_t curS4;
    uint32_t frameSeq;
    lora3a22_uart_transfer_dat_struct snap;

    loraRemoteKeyTickMs++;

    /* 双肩键请求保持倒计时逐拍递减(链路丢失时也衰减，自然落沿)。 */
    if (loraRemoteTakeoffReqTicks > 0u)
    {
        loraRemoteTakeoffReqTicks--;
    }

    /* (1) 链路超时维护: 每收到一帧合法数据, 驱动会把 finsh_flag 与 state_flag
     * 同时置 1, 我们消费 finsh_flag 来重置静默计时;
     * 静默 >= 500ms 则强制 state_flag = 0
     */
    if (lora3a22_finsh_flag != 0u)
    {
        lora3a22_finsh_flag = 0u;
        loraRemoteSilentMs = 0u;
    }
    else if (loraRemoteSilentMs < LORA_LINK_TIMEOUT_MS)
    {
        loraRemoteSilentMs++;
        if (loraRemoteSilentMs >= LORA_LINK_TIMEOUT_MS)
        {
            lora3a22_state_flag = 0u;
        }
    }

    /* (2) 链路丢失: 强制 chord 抑制 + 清待消费边沿
     * 防止用户在断链时按住的键在恢复链路时产生伪边沿
     */
    if (lora3a22_state_flag == 0u)
    {
        loraRemoteIsUnlockedFlag = 0u;
        loraRemoteTakeoffReqTicks = 0u;
        loraRemotePrevS3 = 0u;
        loraRemotePrevS4 = 0u;
        loraRemoteChordArmed = 0u;
        loraRemoteKeyFramePrimed = 0u;
        loraRemoteModePrimed = 0u;
        loraRemoteChordFrameCount = 0u;
        loraRemoteReleaseFrameCount = 0u;
        loraRemoteRecordEdgePending = 0u;
        loraRemoteReplayEdgePending = 0u;
        return;
    }

    /* (3) chord / 单按边沿状态机：快照与发布序号同一临界区读取。只有真实新LoRa帧
     * 才能推进按键状态，禁止1ms PIT把一帧异常key值放大成数十个“连续样本”。 */
    {
        uint32_t primask = __get_PRIMASK(); /* 绝不用 SDK interrupt_global_*（坏计数器，详见 chassisLink.c 注释）*/
        __disable_irq();
        memcpy(&snap, (const void *) &loraSnapshot, sizeof(snap));
        frameSeq = loraRemoteFrameSeq;
        __set_PRIMASK(primask);
    }
    if ((loraRemoteKeyFramePrimed != 0u) &&
        (frameSeq == loraRemoteLastKeyFrameSeq)) return;
    loraRemoteLastKeyFrameSeq = frameSeq;
    loraRemoteKeyFramePrimed = 1u;

    curS3 = (snap.key[LORA_KEY_S3_INDEX] != 0u) ? 1u : 0u;
    curS4 = (snap.key[LORA_KEY_S4_INDEX] != 0u) ? 1u : 0u;

    /* standalone改变会改变组合键业务含义。模式边沿必须撤销旧候选，并重新经过全松武装。 */
    if ((loraRemoteModePrimed == 0u) ||
        (loraRemoteLastStandalone != (standalone ? 1u : 0u)))
    {
        loraRemoteModePrimed = 1u;
        loraRemoteLastStandalone = standalone ? 1u : 0u;
        loraRemoteChordArmed = 0u;
        loraRemoteChordFrameCount = 0u;
        loraRemoteReleaseFrameCount = 0u;
        loraRemotePrevS3 = curS3;
        loraRemotePrevS4 = curS4;
    }

    if (curS3 && curS4)
    {
        uint32_t confirmMs = standalone ?
            (uint32_t) LORA_CHORD_DEBOUNCE_MS :
            (uint32_t) LORA_LINKED_CHORD_CONFIRM_MS;
        loraRemoteReleaseFrameCount = 0u;
        if (loraRemoteChordArmed != 0u)
        {
            if (loraRemoteChordFrameCount == 0u)
            {
                loraRemoteChordStartMs = loraRemoteKeyTickMs;
                loraRemoteChordFrameCount = 1u;
            }
            else if (loraRemoteChordFrameCount < 0xFFu)
            {
                loraRemoteChordFrameCount++;
            }
            if ((loraRemoteChordFrameCount >= LORA_CHORD_MIN_FRESH_FRAMES) &&
                ((uint32_t) (loraRemoteKeyTickMs - loraRemoteChordStartMs) >= confirmMs))
            {
                if (standalone)
                {
                    loraRemoteIsUnlockedFlag ^= 1u;
                }
                else
                {
                    loraRemoteTakeoffReqTicks = LORA_TAKEOFF_REQ_HOLD_TICKS;
                }
                loraRemoteChordArmed = 0u;
                loraRemoteChordFrameCount = 0u;
                loraRemoteRecordEdgePending = 0u;
                loraRemoteReplayEdgePending = 0u;
            }
        }
    }
    else if (!curS3 && !curS4)
    {
        /* 上电、重连、模式边沿或一次组合键之后，必须由真实新帧证明全松，
         * 才重装下一次组合键资格。 */
        loraRemoteChordFrameCount = 0u;
        if (loraRemoteChordArmed == 0u)
        {
            if (loraRemoteReleaseFrameCount == 0u)
            {
                loraRemoteReleaseStartMs = loraRemoteKeyTickMs;
                loraRemoteReleaseFrameCount = 1u;
            }
            else if (loraRemoteReleaseFrameCount < 0xFFu)
            {
                loraRemoteReleaseFrameCount++;
            }
            if ((loraRemoteReleaseFrameCount >= LORA_CHORD_MIN_FRESH_FRAMES) &&
                ((uint32_t) (loraRemoteKeyTickMs - loraRemoteReleaseStartMs) >=
                    (uint32_t) LORA_CHORD_RELEASE_ARM_MS))
            {
                loraRemoteChordArmed = 1u;
            }
        }
    }
    else
    {
        /* 任一单键打断双键候选；只有已完成全松武装时才产生单按边沿。 */
        loraRemoteChordFrameCount = 0u;
        loraRemoteReleaseFrameCount = 0u;
        if ((loraRemoteChordArmed != 0u) && curS4 && !loraRemotePrevS4 && !curS3)
        {
            loraRemoteRecordEdgePending = 1u;
        }
        if ((loraRemoteChordArmed != 0u) && curS3 && !loraRemotePrevS3 && !curS4)
        {
            loraRemoteReplayEdgePending = 1u;
        }
    }

    loraRemotePrevS3 = curS3;
    loraRemotePrevS4 = curS4;
}

uint8_t loraRemoteIsLinkAlive(void)
{
    return (lora3a22_state_flag != 0u) ? 1u : 0u;
}

uint8_t loraRemoteIsUnlocked(void)
{
    return loraRemoteIsUnlockedFlag;
}

/* 联机双肩键请求电平(保持倒计时未归零即 1)。
 * 模式2由 TELEMETRY status bit4 上报为调试缓降；模式3由 MSG_LORA_MOTION flags bit0 上报。 */
uint8_t loraRemoteGetRemoteTakeoffReq(void)
{
    return (loraRemoteTakeoffReqTicks > 0u) ? 1u : 0u;
}

loraRemoteRawMotionStruct loraRemoteGetRawMotion(void)
{
    loraRemoteRawMotionStruct raw = {0, 0, 0};
    lora3a22_uart_transfer_dat_struct snap;
    uint32_t primask;

    /* loraSnapshot 临界区整块快照（前台 poll 写，本 PIT 读，防撕裂）。
     * PRIMASK 存-恢复，绝不用 SDK interrupt_global_*（坏计数器，详见 chassisLink.c 注释）。 */
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(&snap, (const void *) &loraSnapshot, sizeof(snap));
    __set_PRIMASK(primask);

    raw.vxRaw = snap.joystick[1];
    raw.vyRaw = snap.joystick[0];
    raw.wzRaw = snap.joystick[2];
    return raw;
}

chassisMotionCommandStruct loraRemoteGetMotionForGate(uint8_t driveGate)
{
    chassisMotionCommandStruct command = {0.0f, 0.0f, 0.0f};
    loraRemoteRawMotionStruct raw;

    if (lora3a22_state_flag == 0u || driveGate == 0u)
        return command;

    raw = loraRemoteGetRawMotion();
    return loraRemoteMapRawMotion(raw, LORA_V_MAX_MPS, LORA_WZ_MAX_RADPS, (float) LORA_STICK_DEADZONE);
}

chassisMotionCommandStruct loraRemoteGetMotion(void)
{
    return loraRemoteGetMotionForGate(loraRemoteIsUnlockedFlag);
}

void loraRemoteGetSnapshot(loraRemoteSnapshotStruct *out)
{
    lora3a22_uart_transfer_dat_struct snap;
    uint32_t frameSeq;
    uint8_t linkAlive;
    uint8_t unlocked;
    uint8_t takeoffReq;
    uint32_t primask;
    uint8_t i;

    if (0 == out) return;

    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(&snap, (const void *) &loraSnapshot, sizeof(snap));
    frameSeq = loraRemoteFrameSeq;
    linkAlive = (lora3a22_state_flag != 0u) ? 1u : 0u;
    unlocked = loraRemoteIsUnlockedFlag;
    takeoffReq = (loraRemoteTakeoffReqTicks > 0u) ? 1u : 0u;
    __set_PRIMASK(primask);

    for (i = 0u; i < 4u; i++)
    {
        out->joystick[i] = snap.joystick[i];
        out->key[i] = snap.key[i];
        out->switchKey[i] = snap.switch_key[i];
    }
    out->frameSeq = frameSeq;
    out->linkAlive = linkAlive;
    out->unlocked = unlocked;
    out->takeoffReq = takeoffReq;
}

#endif /* gate */

/* 两种编译分支各自拥有 volatile pending 状态；消费语义统一为单次读清。 */
uint8_t loraRemoteRecordEdge(void)
{
    uint8_t edge = loraRemoteRecordEdgePending;
    loraRemoteRecordEdgePending = 0u;
    return edge;
}

uint8_t loraRemoteReplayEdge(void)
{
    uint8_t edge = loraRemoteReplayEdgePending;
    loraRemoteReplayEdgePending = 0u;
    return edge;
}
