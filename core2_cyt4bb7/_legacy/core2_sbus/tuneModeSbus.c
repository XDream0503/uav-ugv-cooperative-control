#include "tuneModeSbus.h"

#include "chassisApplication.h"
#include "motorControl.h"
#include "zf_device_ips114.h"
#include "zf_device_uart_receiver.h"
#include "zf_driver_gpio.h"
#include "zf_common_font.h"
#include <stdio.h>

#define CONTROL_PERIOD_US  (500u)
#define SPEED_LOOP_DIVIDER (4u)
#define IPS114_LINE_HEIGHT (16u)

/* 通道标定（中值/正向最大/负向最大） */
#define SBUS_CH0_CENTER   (984u)
#define SBUS_CH0_MAX      (1784u)
#define SBUS_CH0_MIN      (184u)
#define SBUS_CH1_CENTER   (992u)
#define SBUS_CH1_MAX      (1792u)
#define SBUS_CH1_MIN      (192u)
#define SBUS_CH2_HIGH_THR (1500u)

/* 输出限幅 */
#define SBUS_REMOTE_MAX_VX (20.0f)
#define SBUS_REMOTE_MAX_VY (20.0f)
#define SBUS_REMOTE_MAX_WZ (10.0f)

/* 启动滤除 + 调试串口 */
#define SBUS_INIT_VALID_FRAMES (30u)
#define SBUS_PRINT_PERIOD_MS   (200u)

/* 安全锁与蜂鸣器（NPN S8050 高电平驱动，引脚 P07_2） */
#define BEEP_PIN              P07_2
#define BEEP_TICKS_SHORT      (200u) /* 100ms (500us tick) */
#define BEEP_TICKS_LONG       (600u) /* 300ms */
#define SBUS_CH5_CHANGE_THR   (200u)
#define SBUS_BOOT_UNLOCK_NEED (3u)

static volatile uint16_t sbusChannelSnapshot[6] = {0u};
static volatile uint8_t sbusStateSnapshot = 0u;
static volatile uint8_t sbusAxisIsX = 1u; /* 1=X 轴速度, 0=Y 轴速度 */
static uint8_t sbusCh2PrevHigh = 0u;
static volatile uint8_t sbusInitReady = 0u;
static uint8_t sbusInitFrameCount = 0u;

static volatile uint8_t pidUnlocked = 0u;
static volatile uint8_t bootUnlockDone = 0u;
static volatile uint8_t bootUnlockCount = 0u;
static uint16_t ch5StableValue = 0u;
static uint8_t ch5StableInited = 0u;
static volatile uint16_t beepRemainTicks = 0u;

static uint8_t speedLoopDividerCount = 0u;
static volatile uint8_t sbusPrintFlag = 0u;
static uint32_t sbusPrintCountUs = 0u;

/**
 * SBUS 通道值线性插值到控制量
 * raw=center→0, raw=maxRaw→+maxOutput, raw=minRaw→-maxOutput，超出范围钳位
 */
static float sbusLinearInterp(uint16_t raw, uint16_t center, uint16_t maxRaw, uint16_t minRaw, float maxOutput)
{
    float result;
    if (maxRaw <= center || minRaw >= center)
        return 0.0f;
    if (raw >= center)
    {
        result = ((float) (raw - center) / (float) (maxRaw - center)) * maxOutput;
        if (result > maxOutput) result = maxOutput;
    }
    else
    {
        result = -((float) (center - raw) / (float) (center - minRaw)) * maxOutput;
        if (result < -maxOutput) result = -maxOutput;
    }
    return result;
}

void tuneModeSbusInit(void)
{
    uart_receiver_init();
    gpio_init(BEEP_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
}

void tuneModeSbusPit500us(void)
{
    /* 蜂鸣器输出维护：beepRemainTicks > 0 鸣响, ==0 静音 */
    if (beepRemainTicks > 0u)
    {
        gpio_high(BEEP_PIN);
        beepRemainTicks--;
    }
    else
    {
        gpio_low(BEEP_PIN);
    }

    if (!pidUnlocked)
    {
        /* 安全锁：持续清零 PID 状态并停止电机 */
        speedLoopDividerCount = 0u;
        motorControlStopAll();
    }
    else
    {
        speedLoopDividerCount++;
        if (speedLoopDividerCount >= SPEED_LOOP_DIVIDER)
        {
            chassisMotionCommandStruct targetCommand = {0.0f, 0.0f, 0.0f};
            float speedCmd;

            speedLoopDividerCount = 0u;
            chassisApplicationUpdateFeedback();

            if (sbusStateSnapshot == 1u && sbusInitReady)
            {
                speedCmd = sbusLinearInterp(sbusChannelSnapshot[1],
                    SBUS_CH1_CENTER, SBUS_CH1_MAX, SBUS_CH1_MIN,
                    sbusAxisIsX ? SBUS_REMOTE_MAX_VX : SBUS_REMOTE_MAX_VY);
                targetCommand.wz = sbusLinearInterp(sbusChannelSnapshot[0],
                    SBUS_CH0_CENTER, SBUS_CH0_MAX, SBUS_CH0_MIN, SBUS_REMOTE_MAX_WZ);
                if (sbusAxisIsX)
                {
                    targetCommand.vx = speedCmd;
                }
                else
                {
                    targetCommand.vy = speedCmd;
                }
            }

            chassisApplicationApplyCommand(targetCommand);
            motorControlSpeedTick();
        }

        motorControlCurrentTick();
        motorControlOutput();
    }

    sbusPrintCountUs += CONTROL_PERIOD_US;
    if (sbusPrintCountUs >= SBUS_PRINT_PERIOD_MS * 1000u)
    {
        sbusPrintCountUs = 0u;
        sbusPrintFlag = 1u;
    }
}

void tuneModeSbusWhile(void)
{
    if (uart_receiver.finsh_flag == 1u)
    {
        uint8_t newState = uart_receiver.state;
        uint16_t newCh2 = uart_receiver.channel[2];
        uint8_t ch2High;

        uart_receiver.finsh_flag = 0u;
        sbusStateSnapshot = newState;
        sbusChannelSnapshot[0] = uart_receiver.channel[0];
        sbusChannelSnapshot[1] = uart_receiver.channel[1];
        sbusChannelSnapshot[2] = newCh2;
        sbusChannelSnapshot[3] = uart_receiver.channel[3];
        sbusChannelSnapshot[4] = uart_receiver.channel[4];
        sbusChannelSnapshot[5] = uart_receiver.channel[5];

        /* 启动噪声滤除：连续 SBUS_INIT_VALID_FRAMES 帧 state==1 后才进入工作 */
        if (!sbusInitReady)
        {
            if (newState == 1u)
            {
                sbusInitFrameCount++;
                if (sbusInitFrameCount >= SBUS_INIT_VALID_FRAMES)
                {
                    sbusInitReady = 1u;
                    sbusCh2PrevHigh = (newCh2 > SBUS_CH2_HIGH_THR) ? 1u : 0u;
                }
            }
            else
            {
                sbusInitFrameCount = 0u;
            }
        }
        else
        {
            /* 通道2任意边沿检测：按一下拨杆即切换轴向 */
            ch2High = (newCh2 > SBUS_CH2_HIGH_THR) ? 1u : 0u;
            if (ch2High != sbusCh2PrevHigh)
            {
                sbusAxisIsX ^= 1u;
            }
            sbusCh2PrevHigh = ch2High;

            /* CH5 安全锁状态机：上电首次需 3 次变化解锁，之后每次变化在 解锁<->锁定 间切换 */
            {
                uint16_t newCh5 = uart_receiver.channel[5];
                uint16_t diff;

                if (!ch5StableInited)
                {
                    ch5StableValue = newCh5;
                    ch5StableInited = 1u;
                }
                else
                {
                    diff = (newCh5 > ch5StableValue) ? (newCh5 - ch5StableValue) : (ch5StableValue - newCh5);
                    if (diff >= SBUS_CH5_CHANGE_THR)
                    {
                        ch5StableValue = newCh5;
                        if (!bootUnlockDone)
                        {
                            bootUnlockCount++;
                            beepRemainTicks = BEEP_TICKS_SHORT;
                            if (bootUnlockCount >= SBUS_BOOT_UNLOCK_NEED)
                            {
                                bootUnlockDone = 1u;
                                pidUnlocked = 1u;
                                beepRemainTicks = BEEP_TICKS_LONG;
                            }
                        }
                        else
                        {
                            pidUnlocked ^= 1u;
                            if (!pidUnlocked)
                            {
                                motorControlStopAll();
                            }
                            beepRemainTicks = BEEP_TICKS_LONG;
                        }
                    }
                }
            }
        }
    }

    if (sbusPrintFlag)
    {
        sbusPrintFlag = 0u;
        printf("RC ax=%c st=%u lk=%u bc=%u ch0=%u ch1=%u ch2=%u ch5=%u\r\n",
            sbusAxisIsX ? 'X' : 'Y',
            (unsigned) sbusStateSnapshot,
            (unsigned) pidUnlocked,
            (unsigned) bootUnlockCount,
            (unsigned) sbusChannelSnapshot[0],
            (unsigned) sbusChannelSnapshot[1],
            (unsigned) sbusChannelSnapshot[2],
            (unsigned) sbusChannelSnapshot[5]);
    }
}

void tuneModeSbusDisplayInit(void)
{
    ips114_init();
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_show_string(0, 0u * IPS114_LINE_HEIGHT, "RC Remote       ");
    ips114_show_string(0, 1u * IPS114_LINE_HEIGHT, "Axis:           ");
    ips114_show_string(0, 2u * IPS114_LINE_HEIGHT, "Vx:             ");
    ips114_show_string(0, 3u * IPS114_LINE_HEIGHT, "Vy:             ");
    ips114_show_string(0, 4u * IPS114_LINE_HEIGHT, "Wz:             ");
    ips114_show_string(0, 5u * IPS114_LINE_HEIGHT, "St/Init:        ");
    ips114_show_string(0, 6u * IPS114_LINE_HEIGHT, "Lock/Cnt:       ");
}

void tuneModeSbusDisplayUpdate(void)
{
    float vxCmd = 0.0f;
    float vyCmd = 0.0f;
    float wzCmd = 0.0f;

    if (sbusStateSnapshot == 1u && sbusInitReady)
    {
        float speedCmd = sbusLinearInterp(sbusChannelSnapshot[1],
            SBUS_CH1_CENTER, SBUS_CH1_MAX, SBUS_CH1_MIN,
            sbusAxisIsX ? SBUS_REMOTE_MAX_VX : SBUS_REMOTE_MAX_VY);
        wzCmd = sbusLinearInterp(sbusChannelSnapshot[0],
            SBUS_CH0_CENTER, SBUS_CH0_MAX, SBUS_CH0_MIN, SBUS_REMOTE_MAX_WZ);
        if (sbusAxisIsX)
            vxCmd = speedCmd;
        else
            vyCmd = speedCmd;
    }

    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_show_string(48, 1u * IPS114_LINE_HEIGHT, sbusAxisIsX ? "X   " : "Y   ");
    ips114_show_float(48, 2u * IPS114_LINE_HEIGHT, (double) vxCmd, 4, 2);
    ips114_show_float(48, 3u * IPS114_LINE_HEIGHT, (double) vyCmd, 4, 2);
    ips114_show_float(48, 4u * IPS114_LINE_HEIGHT, (double) wzCmd, 4, 2);
    ips114_show_uint(54, 5u * IPS114_LINE_HEIGHT, (uint32_t) sbusStateSnapshot, 1);
    ips114_show_uint(78, 5u * IPS114_LINE_HEIGHT, (uint32_t) sbusInitReady, 1);
    ips114_show_uint(54, 6u * IPS114_LINE_HEIGHT, (uint32_t) pidUnlocked, 1);
    ips114_show_uint(78, 6u * IPS114_LINE_HEIGHT, (uint32_t) bootUnlockCount, 1);
}

void tuneModeSbusDebugSend(void)
{
    /* SBUS 模式不使用 WiFi 调试通道，留空占位 */
}
