#include "rgbAnimator.h"

#include "uartLinkProto.h" /* UART_LINK_RGB_x 意图码（与 core0 同源同值）*/

/*
 * RGB 起飞编排动画本体。详见 rgbAnimator.h 顶注。
 *   闪烁用 uint16 相位累加器：每 tick += step（自然回绕），on = (phase < 32768) → 50% 占空方波；
 *   step 越大频率越高。亮度档由 rgbStatusLed setRgb 内部钳 30%，本层用 0~100 相对值。
 */

/* 动画时长(ms)：对齐 core0 configFlight 的 TAKEOFF_WAIT_MS/RAMP_MS，仅控制本地动画形状(频率/亮度斜坡)。
 * 无需与 core0 字节级一致——意图码由 core0 真实相位驱动，相位切换时本层据新意图重置；时长只决定形状。 */
#define RGB_ANIM_TICK_MS    (10u)   /* rgbAnimTick 调用周期(PIT_CH2 10ms) */
#define RGB_ANIM_WAIT_MS    (5000u) /* ~对齐 TAKEOFF_WAIT_MS */
#define RGB_ANIM_RAMP_MS    (2000u) /* ~对齐 TAKEOFF_RAMP_MS */
#define RGB_ANIM_WAIT_SOLID_MS (700u) /* WAIT 末段强制常亮时长(频率封顶→常亮过渡，提示即将爬升) */
#define RGB_ANIM_BRIGHT_PCT (100u)  /* 满档相对亮度(setRgb 内部钳 30%) */

/* 闪烁相位步进：WAIT 期随 elapsed 线性增(慢闪→快闪)，WARN 固定高频。值越大频率越高。 */
#define RGB_ANIM_WAIT_STEP_SLOW (1000u)  /* 起始 ~1.5Hz */
#define RGB_ANIM_WAIT_STEP_FAST (6000u)  /* 末段 ~9Hz */
#define RGB_ANIM_WARN_STEP      (8000u)  /* 断联告警固定高频红闪 */

static uint8_t curIntent;
static uint32_t animElapsedMs;
static uint16_t animPhase;

void rgbAnimInit(void)
{
    curIntent = UART_LINK_RGB_NORMAL;
    animElapsedMs = 0u;
    animPhase = 0u;
}

void rgbAnimSet(uint8_t intent)
{
    if (intent != curIntent)
    {
        curIntent = intent;
        animElapsedMs = 0u;
        animPhase = 0u;
    }
}

void rgbAnimTick(void)
{
    uint16_t step = 0u;

    if (animElapsedMs < (0xFFFFFFFFu - RGB_ANIM_TICK_MS))
    {
        animElapsedMs += RGB_ANIM_TICK_MS;
    }

    switch (curIntent)
    {
        case UART_LINK_RGB_TKO_WAIT:
        {
            /* 步进随 elapsed 从 SLOW 线性升到 FAST（频率渐增），到时长封顶。 */
            uint32_t frac256 = (animElapsedMs >= RGB_ANIM_WAIT_MS)
                ? 256u : (animElapsedMs * 256u / RGB_ANIM_WAIT_MS);
            step = (uint16_t) (RGB_ANIM_WAIT_STEP_SLOW
                + (uint32_t) (RGB_ANIM_WAIT_STEP_FAST - RGB_ANIM_WAIT_STEP_SLOW) * frac256 / 256u);
            break;
        }
        case UART_LINK_RGB_DISCONNECT_WARN:
            step = RGB_ANIM_WARN_STEP;
            break;
        default:
            step = 0u; /* RAMP/NORMAL 不用闪烁相位 */
            break;
    }

    animPhase = (uint16_t) (animPhase + step);
}

uint8_t rgbAnimActive(void)
{
    return (curIntent != UART_LINK_RGB_NORMAL) ? 1u : 0u;
}

void rgbAnimRender(uint8_t* rPct, uint8_t* gPct, uint8_t* bPct)
{
    uint8_t r = 0u;
    uint8_t g = 0u;
    uint8_t b = 0u;

    switch (curIntent)
    {
        case UART_LINK_RGB_TKO_WAIT:
        {
            /* 白色快闪(频率随 elapsed 渐增)；末 RGB_ANIM_WAIT_SOLID_MS 段强制常亮(过渡到爬升)。 */
            uint8_t on;
            if (animElapsedMs >= (RGB_ANIM_WAIT_MS - RGB_ANIM_WAIT_SOLID_MS))
            {
                on = 1u;
            }
            else
            {
                on = (animPhase < 32768u) ? 1u : 0u;
            }
            r = on ? RGB_ANIM_BRIGHT_PCT : 0u;
            g = r;
            b = r;
            break;
        }
        case UART_LINK_RGB_TKO_RAMP:
        {
            /* 白色常亮 → 线性渐灭(RAMP_MS)。 */
            uint32_t frac256 = (animElapsedMs >= RGB_ANIM_RAMP_MS)
                ? 256u : (animElapsedMs * 256u / RGB_ANIM_RAMP_MS);
            uint8_t bright = (uint8_t) ((uint32_t) RGB_ANIM_BRIGHT_PCT * (256u - frac256) / 256u);
            r = bright;
            g = bright;
            b = bright;
            break;
        }
        case UART_LINK_RGB_DISCONNECT_WARN:
        {
            /* 红色高频快闪(断联告警)。 */
            uint8_t on = (animPhase < 32768u) ? 1u : 0u;
            r = on ? RGB_ANIM_BRIGHT_PCT : 0u;
            break;
        }
        default:
            break; /* NORMAL：全 0（rgbAnimActive=0，渲染不会被调用）*/
    }

    *rPct = r;
    *gPct = g;
    *bPct = b;
}
