#include "rgbStatusLed.h"

#include "zf_driver_pwm.h"

#include "core1KvmRouter.h"
#include "uartLinkProto.h" /* UART_LINK_C0_FLAG_* 位定义 + UART_LINK_RGB_* 意图码 */
#include "rgbAnimator.h"   /* 起飞编排动画层（意图码→灯效）*/
#include "pinMap.h"        /* RGB 三路 TCPWM 通道令牌单一真相源 */

/*
 * core1 RGB 状态灯实现。共阳极低电平点亮 → 占空比反向(亮度% 越高 duty 越小)。
 * 最大亮度 30% 硬钳位。动效(闪烁/呼吸)由 PIT_CH2 10ms tick 每次 update 累加软生成。
 */

#define RGB_PWM_R   (RGB_LED_R_PWM)
#define RGB_PWM_G   (RGB_LED_G_PWM)
#define RGB_PWM_B   (RGB_LED_B_PWM)
#define RGB_PWM_FREQ_HZ (1000u)

#define RGB_MAX_BRIGHT_PCT (30u)  /* 最大亮度上限(用户要求) */
#define RGB_DIM_PCT        (8u)   /* "暗"档亮度(明暗维的暗) */

/* PIT_CH2 10ms tick 每次 update 自增, 决定动效相位(闪烁方波/呼吸三角波)。10ms 节拍稳定,
 * 相位阈值以"调用次数"计(如 flashOn(40) ≈ 400ms 半周期), 肉眼可辨即可。 */
static uint32_t rgbTick = 0u;

/* core0 核间链路"曾连接"锁存：区分上电从未连接(等待 core0, 红慢闪) vs 曾连接后断开(断联告警, 红快闪 WARN)。
 * rgbStatusLedInit 清 0；一旦 linkUp 见过 1 即锁存, 不复位(断联后保持告警, 重连后清意图自然恢复)。 */
static uint8_t everLinkedCore0 = 0u;
static uint8_t hardwareInitFaultActive = 0u;
static volatile uint32_t core0FactsPacked = 0u;

/* 亮度% → 占空比(共阳极反向 + 30% 硬钳位)。pct: 期望亮度 0~100。 */
static uint32_t brightToDuty(uint8_t pct)
{
    if (pct > RGB_MAX_BRIGHT_PCT) pct = RGB_MAX_BRIGHT_PCT; /* 硬钳位, 任何状态不超 30% */
    /* 共阳极: 亮度 pct% → 低电平时间 pct% → duty = PWM_DUTY_MAX*(100-pct)/100。 */
    return (uint32_t)(PWM_DUTY_MAX - (uint32_t) pct * (PWM_DUTY_MAX / 100u));
}

/* 设三路颜色(各通道期望亮度 0~100, 内部钳 30%)。 */
static void setRgb(uint8_t rPct, uint8_t gPct, uint8_t bPct)
{
    pwm_set_duty(RGB_PWM_R, brightToDuty(rPct));
    pwm_set_duty(RGB_PWM_G, brightToDuty(gPct));
    pwm_set_duty(RGB_PWM_B, brightToDuty(bPct));
}

/* 动效相位: 方波(闪烁)。periodTicks=半周期调用次数; 返回 1=亮相 0=灭相。 */
static uint8_t flashOn(uint32_t periodTicks)
{
    if (periodTicks == 0u) return 1u;
    return ((rgbTick / periodTicks) & 1u) ? 0u : 1u;
}

/* 动效相位: 三角波(呼吸), 返回 0~100 亮度系数。periodTicks=半周期。 */
static uint8_t breathePct(uint32_t periodTicks)
{
    if (periodTicks == 0u) return 100u;
    uint32_t ph = rgbTick % (periodTicks * 2u);
    uint32_t up = (ph < periodTicks) ? ph : (periodTicks * 2u - ph); /* 0..periodTicks 三角 */
    return (uint8_t)(up * 100u / periodTicks);
}

void rgbStatusLedInit(void)
{
    rgbTick = 0u;
    everLinkedCore0 = 0u;
    hardwareInitFaultActive = 0u;
    core0FactsPacked = 0u;
    rgbAnimInit(); /* 起飞编排动画层复位 */
    /* 共阳极: 初始全灭(duty=满, 高电平) 防上电乱闪。 */
    pwm_init(RGB_PWM_R, RGB_PWM_FREQ_HZ, PWM_DUTY_MAX);
    pwm_init(RGB_PWM_G, RGB_PWM_FREQ_HZ, PWM_DUTY_MAX);
    pwm_init(RGB_PWM_B, RGB_PWM_FREQ_HZ, PWM_DUTY_MAX);
}

void rgbStatusLedUpdate(uint8_t core1Ready, uint8_t menuStateVal, uint16_t beaconCount)
{
    (void) menuStateVal;
    (void) beaconCount;
    rgbTick++;

    /* 前台发布窄原子事实；PIT ISR禁止做D-cache事务和共享结构双读。 */
    uint32_t facts = core0FactsPacked;
    uint8_t shmReady = (uint8_t) (facts & 1u);
    uint8_t linkUp = (uint8_t) ((shmReady != 0u) && (((facts >> 1) & 1u) != 0u));
    uint8_t c0Valid = (uint8_t) ((shmReady != 0u) && (((facts >> 2) & 1u) != 0u));
    uint8_t c0Safety = (uint8_t) (facts >> 8);
    uint8_t c0Flags = (uint8_t) (facts >> 16);
    uint8_t c0RgbIntent = (uint8_t) (facts >> 24);

    uint8_t cm70Ready = (c0Valid && (c0Flags & UART_LINK_C0_FLAG_CM70_READY)) ? 1u : 0u;
    uint8_t velValid = (c0Valid && (c0Flags & UART_LINK_C0_FLAG_VEL_VALID)) ? 1u : 0u;
    uint8_t targetValid = (c0Valid && (c0Flags & UART_LINK_C0_FLAG_TARGET_VALID)) ? 1u : 0u;
    uint8_t kvmState = core1KvmRouterGetDisplayStateIsr();
    uint8_t desired = CORE1_KVM_DISPLAY_DESIRED(kvmState);
    uint8_t owner = CORE1_KVM_DISPLAY_OWNER(kvmState);

    /* 安全优先级先于起飞编排动画：本地硬故障/相机故障 > 飞控硬故障 >
     * 必需链路 > PROTECT > 初始化等待 > 起飞编排。 */
    if (!core1Ready)
    {
        setRgb(0u, 0u, 0u);
        return;
    }
    if (linkUp && c0Valid && c0Safety == 0xFFu)
    {
        uint8_t on = flashOn(10u);
        setRgb(on ? RGB_MAX_BRIGHT_PCT : 0u, 0u, 0u);
        return;
    }
    if (hardwareInitFaultActive != 0u)
    {
        uint32_t phase = rgbTick % 200u;
        uint8_t on = (uint8_t) ((phase < 10u) ||
            ((phase >= 25u) && (phase < 35u)));
        setRgb(on ? RGB_MAX_BRIGHT_PCT : 0u, 0u, 0u);
        return;
    }
    if (linkUp) everLinkedCore0 = 1u;
    if (!linkUp)
    {
        uint8_t on = flashOn(everLinkedCore0 ? 10u : 40u);
        setRgb(on ? RGB_MAX_BRIGHT_PCT : 0u, 0u, 0u);
        return;
    }
    if (c0Safety == 0x02u)
    {
        uint8_t on = flashOn(15u);
        setRgb(on ? RGB_MAX_BRIGHT_PCT : 0u, 0u,
            on ? RGB_MAX_BRIGHT_PCT : 0u);
        return;
    }
    if (!cm70Ready)
    {
        uint8_t b = breathePct(60u);
        setRgb((uint8_t)(RGB_MAX_BRIGHT_PCT * b / 100u),
            (uint8_t)(RGB_MAX_BRIGHT_PCT * b / 100u), 0u);
        return;
    }
    if (c0Safety == 0xFEu)
    {
        uint8_t on = flashOn(15u);
        setRgb(on ? RGB_MAX_BRIGHT_PCT : 0u,
            on ? RGB_MAX_BRIGHT_PCT : 0u, 0u);
        return;
    }

    /* ---- 起飞编排动画层(最高优先): core0 经 sysCtrl 下发 rgbIntent, 非 NORMAL 时本核自演动画 ----
     * 每拍喂意图(共享内存就绪才信, 否则 NORMAL)+推进相位; core1 就绪且意图有效时接管渲染并返回,
     * 否则放行下方原状态灯优先级链(NORMAL 时本层 inactive, 原灯照常)。 */
    {
        uint8_t intent;
        /* 链路上升沿已在安全优先级入口锁存。 */
        /* 意图选择(区分等待 vs 断联，并防陈旧意图残留)：
         *   共享内存未就绪 → NORMAL；
         *   链路在线 → 用 core0 下发意图(起飞编排 / core0 缓降下发的 DISCONNECT_WARN)；
         *   曾连接后断开 → 统一红快闪 DISCONNECT_WARN(断联告警；不沿用陈旧 core0 意图，防残留起飞动画)；
         *   上电从未连接 → NORMAL，放行下方优先级链 #3 红慢闪作"等待 core0 连接"指示。 */
        if (!shmReady)
        {
            intent = UART_LINK_RGB_NORMAL;
        }
        else if (linkUp)
        {
            intent = c0RgbIntent;
        }
        else
        {
            intent = everLinkedCore0 ? UART_LINK_RGB_DISCONNECT_WARN : UART_LINK_RGB_NORMAL;
        }
        rgbAnimSet(intent);
        rgbAnimTick();
        if (core1Ready && rgbAnimActive())
        {
            uint8_t ar;
            uint8_t ag;
            uint8_t ab;
            rgbAnimRender(&ar, &ag, &ab);
            setRgb(ar, ag, ab);
            return;
        }
    }

    /* 正常职责：KVM 颜色只表征实际输入 owner：C0白、C1绿、C3蓝、NONE黄。
     * pending 呼吸；目标不可达时黄快闪。目标无效仅插入短红缺口，速度无效降亮。 */
    {
        uint8_t bright = velValid ? RGB_MAX_BRIGHT_PCT : RGB_DIM_PCT;
        uint8_t r = 0u;
        uint8_t g = 0u;
        uint8_t b = 0u;
        uint8_t shown = owner;

        if (!targetValid && ((rgbTick % 100u) < 8u))
        {
            setRgb(bright, 0u, 0u);
            return;
        }
        if ((owner == CORE1_KVM_DISPLAY_TARGET_NONE) &&
            (desired != CORE1_KVM_DISPLAY_TARGET_NONE))
        {
            uint8_t on = flashOn(10u);
            setRgb(on ? bright : 0u, on ? bright : 0u, 0u);
            return;
        }
        if (desired != owner)
        {
            shown = desired;
            bright = (uint8_t) ((uint16_t) bright * breathePct(60u) / 100u);
        }
        if (shown == CORE1_KVM_DISPLAY_TARGET_CORE0) r = g = b = bright;
        else if (shown == CORE1_KVM_DISPLAY_TARGET_CORE1) g = bright;
        else if (shown == CORE1_KVM_DISPLAY_TARGET_CORE3) b = bright;
        else r = g = bright;
        setRgb(r, g, b);
    }
}

void rgbStatusLedSetHardwareInitFault(uint8_t active)
{
    hardwareInitFaultActive = active ? 1u : 0u;
}
void rgbStatusLedPublishCore0Facts(uint8_t ready, uint8_t linkUp,
    uint8_t statusValid, uint8_t safetyState, uint8_t statusFlags,
    uint8_t rgbIntent)
{
    core0FactsPacked = ((uint32_t) (ready != 0u)) |
        ((uint32_t) (linkUp != 0u) << 1) |
        ((uint32_t) (statusValid != 0u) << 2) |
        ((uint32_t) safetyState << 8) |
        ((uint32_t) statusFlags << 16) |
        ((uint32_t) rgbIntent << 24);
}
