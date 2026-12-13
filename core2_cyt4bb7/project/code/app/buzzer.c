#include "buzzer.h"

#include "pinMap.h"         /* BEEP_PIN */
#include "configChassisRemote.h" /* BEEP_TICKS_SHORT（短鸣脉宽，500µs/tick）*/
#include "chassisLink.h"    /* CHASSIS_LINK_BUZZER_* 码值 */
#include "zf_driver_gpio.h"

/*
 * 蜂鸣器单一所有者本体。详见 buzzer.h 顶注。
 *   BEEP_PIN 唯一写者：仅本文件 gpio_*。仲裁优先级为
 *   runaway > WARN > hardware-init-fault > event > ordinary pattern。
 *   节奏相位 rhythmTick 每 buzzerTick(500µs) 自增；短鸣脉宽复用 BEEP_TICKS_SHORT(100ms=200tick)。
 *   纯 cm_7_0 PIT 上下文（buzzerInit 在 ISR 启动前 processInit 调），状态单上下文，无需 volatile。
 *   解耦：不 include motorControl/loraNavControl——失控/事件态经 setter 注入，无反向依赖。
 */

/* 节奏周期（500µs/tick）。 */
#define BUZ_PERIOD_1HZ_TICKS   (2000u) /* 1Hz：每 1000ms 一次短鸣（起飞等待/爬高）*/
#define BUZ_PERIOD_3S_TICKS    (6000u) /* 3s：每 3000ms 一次短鸣（巡航）*/
#define BUZ_PERIOD_WARN_TICKS  (400u)  /* WARN：200ms 周期 50% 占空急促鸣（断联告警）*/
#define BUZ_PERIOD_ARMED_TICKS (4000u) /* armed-idle：每 2000ms 一次短鸣（模式3 已 arm 待 S3+S4 请求，桨在转警示）*/
#define BUZ_PERIOD_WAITING_TICKS (6000u) /* 等待连接：每 3000ms 一次短鸣（core2 WAIT_LINK 等 RS-485；与 3S 同节奏但上下文互斥）*/
#define BUZ_PERIOD_LORA_IDLE_TICKS (4000u) /* MODE4 本地 LoRa 兜底：每 2000ms 一声（0.5Hz，人耳可辨别） */
#define BUZ_LORA_IDLE_ON_TICKS   (300u)  /* LoRa 兜底响 150ms（比 SHORT 略长，舒缓提示而非急促告警）*/
#define BUZ_PERIOD_HW_FAIL_TICKS (10000u) /* 5s */
#define BUZ_HW_FAIL_GAP_TICKS    (400u)   /* 每声起点相隔200ms */

static uint8_t curCode;           /* 当前模式/命令码 */
static uint32_t rhythmTick;       /* 节奏相位（每拍自增）*/
static uint16_t eventRemainTicks; /* 一次性事件确认音剩余拍数（>0 覆盖 pattern）*/
static uint8_t runawayActive;     /* 失控锁定态（常鸣，最高优先）*/
static uint8_t hardwareInitFaultActive;

void buzzerInit(void)
{
    gpio_init(BEEP_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    curCode = CHASSIS_LINK_BUZZER_SILENT;
    rhythmTick = 0u;
    eventRemainTicks = 0u;
    runawayActive = 0u;
    hardwareInitFaultActive = 0u;
}

void buzzerSetPattern(uint8_t code)
{
    if (code != curCode)
    {
        curCode = code;
        rhythmTick = 0u; /* 码变化重置节奏相位，新模式从脉冲起点播放（短鸣即时触发）*/
    }
}

void buzzerBeepEvent(uint16_t durationTicks)
{
    /* 一次性事件确认音：置剩余拍数，buzzerTick 在 pattern 之上、runaway 之下播满时长。
     * 后到事件覆盖前一事件剩余（取新时长，与原 beepRemainTicks 直接赋值语义一致）。 */
    eventRemainTicks = durationTicks;
}

void buzzerSetRunaway(uint8_t active)
{
    runawayActive = active ? 1u : 0u;
}

void buzzerSetHardwareInitFault(uint8_t active)
{
    hardwareInitFaultActive = active ? 1u : 0u;
}

static uint8_t buzzerComputeHardwareFailOn(void)
{
    uint32_t phase = rhythmTick % BUZ_PERIOD_HW_FAIL_TICKS;
    if (phase >= 4u * BUZ_HW_FAIL_GAP_TICKS) return 0u;
    return ((phase % BUZ_HW_FAIL_GAP_TICKS) < BEEP_TICKS_SHORT) ? 1u : 0u;
}

/* 按当前码与节奏相位算"本拍是否鸣"（pattern 层）。 */
static uint8_t buzzerComputePatternOn(void)
{
    switch (curCode)
    {
        case CHASSIS_LINK_BUZZER_1HZ:
            return ((rhythmTick % BUZ_PERIOD_1HZ_TICKS) < BEEP_TICKS_SHORT) ? 1u : 0u;
        case CHASSIS_LINK_BUZZER_LONG:
            return 1u; /* 长鸣：码持续期间常鸣（sequencer 保持 LONG ~800ms 后转 3S）*/
        case CHASSIS_LINK_BUZZER_3S:
            return ((rhythmTick % BUZ_PERIOD_3S_TICKS) < BEEP_TICKS_SHORT) ? 1u : 0u;
        case CHASSIS_LINK_BUZZER_WARN:
            return ((rhythmTick % BUZ_PERIOD_WARN_TICKS) < (BUZ_PERIOD_WARN_TICKS / 2u)) ? 1u : 0u;
        case CHASSIS_LINK_BUZZER_ARMED_IDLE:
            return ((rhythmTick % BUZ_PERIOD_ARMED_TICKS) < BEEP_TICKS_SHORT) ? 1u : 0u;
        case CHASSIS_LINK_BUZZER_WAITING:
            return ((rhythmTick % BUZ_PERIOD_WAITING_TICKS) < BEEP_TICKS_SHORT) ? 1u : 0u;
        case CHASSIS_LINK_BUZZER_LORA_IDLE:
            return ((rhythmTick % BUZ_PERIOD_LORA_IDLE_TICKS) < BUZ_LORA_IDLE_ON_TICKS) ? 1u : 0u;
        case CHASSIS_LINK_BUZZER_HW_INIT_FAIL:
        {
            uint32_t phase = rhythmTick % BUZ_PERIOD_HW_FAIL_TICKS;
            if (phase >= 4u * BUZ_HW_FAIL_GAP_TICKS) return 0u;
            return ((phase % BUZ_HW_FAIL_GAP_TICKS) < BEEP_TICKS_SHORT) ? 1u : 0u;
        }
        case CHASSIS_LINK_BUZZER_THREE_BEEPS:
            /* 三连短鸣(一次性)：码变化时 buzzerSetPattern 重置 rhythmTick=0，按绝对相位播 3 声后恒静默
             * （不取模）。每声 BEEP_TICKS_SHORT(100ms)，声起点间距 250ms（500 tick @500µs；即鸣 100ms + 静默 150ms）。
             * 码保持不变 rhythmTick续增但恒静默，不重播；Core0完整系统资格owner经链路下发
             * 约700ms码7窗口覆盖全程，Core2不从局部链路边沿猜测READY。 */
            if (rhythmTick < BEEP_TICKS_SHORT) return 1u;
            if (rhythmTick >= 500u && rhythmTick < (500u + BEEP_TICKS_SHORT)) return 1u;
            if (rhythmTick >= 1000u && rhythmTick < (1000u + BEEP_TICKS_SHORT)) return 1u;
            return 0u;
        case CHASSIS_LINK_BUZZER_SILENT:
        default:
            return 0u;
    }
}

void buzzerTick(void)
{
    uint8_t on;

    /* 节奏相位无条件推进，保时间准（即便本拍被 runaway/event 覆盖，恢复时相位不漂移）。 */
    rhythmTick++;

    /* 1. 失控锁定最高优先：常鸣（取代原 motorControlOutput 直写 gpio_high；仅复位经 buzzerInit 解锁）。 */
    if (runawayActive)
    {
        gpio_high(BEEP_PIN);
        return;
    }

    /* 2. 安全WARN高于本机故障和操作事件。 */
    if (curCode == CHASSIS_LINK_BUZZER_WARN)
    {
        on = buzzerComputePatternOn();
        if (on) gpio_high(BEEP_PIN); else gpio_low(BEEP_PIN);
        return;
    }

    /* 3. 本机初始化故障是独立请求，不能被普通pattern覆盖。 */
    if (hardwareInitFaultActive != 0u)
    {
        on = buzzerComputeHardwareFailOn();
        if (on) gpio_high(BEEP_PIN); else gpio_low(BEEP_PIN);
        return;
    }

    /* 4. 一次性事件确认音：高电平播满剩余时长，覆盖普通pattern。 */
    if (eventRemainTicks > 0u)
    {
        eventRemainTicks--;
        gpio_high(BEEP_PIN);
        return;
    }

    /* 5. 普通模式/命令码节奏。 */
    on = buzzerComputePatternOn();
    if (on)
    {
        gpio_high(BEEP_PIN);
    }
    else
    {
        gpio_low(BEEP_PIN);
    }
}
