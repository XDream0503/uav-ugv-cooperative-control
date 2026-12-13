#include "tuneMode.h"

#include "chassisApplication.h"
#include "configCore2Build.h"
#include "menuKey.h"
#include "motorControl.h"
#include "loraRemote.h"
#include "zf_device_ips114.h"
#include "zf_common_font.h"

/* 调参选中轮（0=FL 1=FR 2=BL 3=BR）：tuneWheelKeyScan 改写，显示/调试/目标设置消费。
 * volatile：whileProcess(前台,经 tuneWheelKeyScan)写、pitProcess0(ISR,经 updateTuneTarget)读，单字节原子。 */
static volatile uint8_t motorTuneSelect = MOTOR_TUNE_WHEEL_SELECT;

uint8_t tuneModeGetSelectedWheel(void)
{
    return (uint8_t)(motorTuneSelect & 0x03u);
}

#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) \
    && ((MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT) \
    || (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP))
static const char* motorName[4] = {"FL", "FR", "BL", "BR"};
static const motorControlWheelSnapshotStruct* getSelectedWheel(const motorControlSnapshotStruct *snapshot);
#endif

void tuneDisplayInit(void)
{
#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE)
    ips114_set_dir(CORE2_IPS114_DISPLAY_DIR);
#endif
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    /* PRODUCTION 显示由 chassisMenu 单一所有者接管。 */
    (void) 0;
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE)
    ips114_init();
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_clear();
    ips114_show_string(0, 0u * IPS114_LINE_HEIGHT, "Motor Tune      ");
    ips114_show_string(0, 1u * IPS114_LINE_HEIGHT, "Sel:            ");
    ips114_show_string(0, 2u * IPS114_LINE_HEIGHT, "TgtSpd:         ");
    ips114_show_string(0, 3u * IPS114_LINE_HEIGHT, "FbkSpd:         ");
    ips114_show_string(0, 4u * IPS114_LINE_HEIGHT, "SpdOut:         ");
    ips114_show_string(0, 5u * IPS114_LINE_HEIGHT, "FbkCur:         ");
    ips114_show_string(0, 6u * IPS114_LINE_HEIGHT, "CurOut:         ");
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT)
    ips114_init();
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
    ips114_clear();
    ips114_show_string(0, 0u * IPS114_LINE_HEIGHT, "Motor Tune CUR  ");
    ips114_show_string(0, 1u * IPS114_LINE_HEIGHT, "Sel:            ");
    ips114_show_string(0, 2u * IPS114_LINE_HEIGHT, "TgtCur:         ");
    ips114_show_string(0, 3u * IPS114_LINE_HEIGHT, "FbkCur:         ");
    ips114_show_string(0, 4u * IPS114_LINE_HEIGHT, "CurOut:         ");
    ips114_show_string(0, 5u * IPS114_LINE_HEIGHT, "FbkSpd:         ");
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP)
    ips114_init();
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(RGB565_RED, RGB565_BLACK);
    ips114_clear();
    ips114_show_string(0, 0u * IPS114_LINE_HEIGHT, "Motor Tune OPN  ");
    ips114_show_string(0, 1u * IPS114_LINE_HEIGHT, "Sel:            ");
    ips114_show_string(0, 2u * IPS114_LINE_HEIGHT, "Duty:           ");
    ips114_show_string(0, 3u * IPS114_LINE_HEIGHT, "MotOut:         ");
    ips114_show_string(0, 4u * IPS114_LINE_HEIGHT, "FbkSpd:         ");
    ips114_show_string(0, 5u * IPS114_LINE_HEIGHT, "FbkCur:         ");
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST)
    ips114_init();
    ips114_set_font(IPS114_6X8_FONT);
    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    ips114_clear();
    ips114_show_string(0, 0u * IPS114_LINE_HEIGHT, "LoRa Test       ");
    ips114_show_string(0, 1u * IPS114_LINE_HEIGHT, "LX/LY:          ");
    ips114_show_string(0, 2u * IPS114_LINE_HEIGHT, "RX/RY:          ");
    ips114_show_string(0, 3u * IPS114_LINE_HEIGHT, "Key0..3:        ");
    ips114_show_string(0, 4u * IPS114_LINE_HEIGHT, "Sw0..3:         ");
    ips114_show_string(0, 5u * IPS114_LINE_HEIGHT, "State:          ");
    ips114_show_string(0, 6u * IPS114_LINE_HEIGHT, "Frames:         ");
#endif
}

void tuneDisplayUpdate(void)
{
#if (CORE2_BUILD_MODE == CORE2_BUILD_PRODUCTION)
    (void) 0;
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE)
    motorControlSnapshotStruct snapshot;
    const motorControlWheelSnapshotStruct* wheel;
    uint8_t selectedMotor;

    motorControlGetSnapshot(&snapshot);
    selectedMotor = motorTuneSelect & 0x03u;
    wheel = getSelectedWheel(&snapshot);

    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_show_string(48, 1u * IPS114_LINE_HEIGHT, motorName[selectedMotor]);
    ips114_show_float(48, 2u * IPS114_LINE_HEIGHT, (double) wheel->targetSpeed, 4, 1);
    ips114_show_float(48, 3u * IPS114_LINE_HEIGHT, (double) wheel->feedbackSpeed, 4, 1);
    ips114_show_float(48, 4u * IPS114_LINE_HEIGHT, (double) wheel->speedControl, 4, 1);
    ips114_show_float(48, 5u * IPS114_LINE_HEIGHT, (double) wheel->feedbackCurrent, 4, 1);
    ips114_show_float(48, 6u * IPS114_LINE_HEIGHT, (double) wheel->currentControl, 4, 2);
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT)
    motorControlSnapshotStruct snapshot;
    const motorControlWheelSnapshotStruct* wheel;
    uint8_t selectedMotor;

    motorControlGetSnapshot(&snapshot);
    selectedMotor = motorTuneSelect & 0x03u;
    wheel = getSelectedWheel(&snapshot);

    ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
    ips114_show_string(48, 1u * IPS114_LINE_HEIGHT, motorName[selectedMotor]);
    ips114_show_float(48, 2u * IPS114_LINE_HEIGHT, (double) wheel->targetCurrent, 4, 1);
    ips114_show_float(48, 3u * IPS114_LINE_HEIGHT, (double) wheel->feedbackCurrent, 4, 1);
    ips114_show_float(48, 4u * IPS114_LINE_HEIGHT, (double) wheel->currentControl, 4, 2);
    ips114_show_float(48, 5u * IPS114_LINE_HEIGHT, (double) wheel->feedbackSpeed, 4, 1);
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP)
    motorControlSnapshotStruct snapshot;
    const motorControlWheelSnapshotStruct* wheel;
    uint8_t selectedMotor;

    motorControlGetSnapshot(&snapshot);
    selectedMotor = motorTuneSelect & 0x03u;
    wheel = getSelectedWheel(&snapshot);

    ips114_set_color(RGB565_RED, RGB565_BLACK);
    ips114_show_string(48, 1u * IPS114_LINE_HEIGHT, motorName[selectedMotor]);
    ips114_show_float(48, 2u * IPS114_LINE_HEIGHT, (double) MOTOR_TUNE_OPEN_LOOP_DUTY, 1, 3);
    ips114_show_float(48, 3u * IPS114_LINE_HEIGHT, (double) wheel->motorOutput, 1, 3);
    ips114_show_float(48, 4u * IPS114_LINE_HEIGHT, (double) wheel->feedbackSpeed, 4, 1);
    ips114_show_float(48, 5u * IPS114_LINE_HEIGHT, (double) wheel->feedbackCurrent, 4, 1);
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_LORA_TEST)
    static uint32_t displayedFrameCount = 0u;
    static uint32_t lastFrameSeq = 0u;
    loraRemoteSnapshotStruct snapshot;

    loraRemoteGetSnapshot(&snapshot);
    if (snapshot.frameSeq != lastFrameSeq)
    {
        displayedFrameCount++;
        lastFrameSeq = snapshot.frameSeq;
    }

    ips114_set_color(RGB565_GREEN, RGB565_BLACK);
    ips114_show_int(48, 1u * IPS114_LINE_HEIGHT, (int32_t) snapshot.joystick[0], 6);
    ips114_show_int(96, 1u * IPS114_LINE_HEIGHT, (int32_t) snapshot.joystick[1], 6);
    ips114_show_int(48, 2u * IPS114_LINE_HEIGHT, (int32_t) snapshot.joystick[2], 6);
    ips114_show_int(96, 2u * IPS114_LINE_HEIGHT, (int32_t) snapshot.joystick[3], 6);
    ips114_show_uint(48, 3u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.key[0], 1);
    ips114_show_uint(60, 3u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.key[1], 1);
    ips114_show_uint(72, 3u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.key[2], 1);
    ips114_show_uint(84, 3u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.key[3], 1);
    ips114_show_uint(48, 4u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.switchKey[0], 1);
    ips114_show_uint(60, 4u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.switchKey[1], 1);
    ips114_show_uint(72, 4u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.switchKey[2], 1);
    ips114_show_uint(84, 4u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.switchKey[3], 1);
    ips114_show_uint(48, 5u * IPS114_LINE_HEIGHT, (uint32_t) snapshot.linkAlive, 1);
    ips114_show_uint(48, 6u * IPS114_LINE_HEIGHT, displayedFrameCount, 6);
#endif
}

#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) \
    && ((MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT) \
    || (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP))

#if (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT)
/* 目标阶跃测试值：每 MOTOR_TUNE_STEP_INTERVAL_S 秒在 HIGH/LOW 间切换；间隔=0 恒 HIGH。
 * 每 2ms 调一次(updateTuneTarget @ pitProcess0 ISR)，周期拍数 = INTERVAL_S×500（编译期常量折叠，
 * ISR 内无运行时浮点）。static tickCount/high 仅本 ISR 上下文访问，无需 volatile。 */
static float tuneStepTargetValue(void)
{
    static uint32_t tickCount = 0u;
    static uint8_t high = 1u;
    uint32_t periodTicks = (uint32_t) (MOTOR_TUNE_STEP_INTERVAL_S * 500.0f + 0.5f);

    if (periodTicks > 0u) /* 间隔=0(periodTicks=0) → 不跳变恒 high；>0 周期切换 */
    {
        tickCount++;
        if (tickCount >= periodTicks)
        {
            tickCount = 0u;
            high = high ? 0u : 1u;
        }
    }
    return high ? MOTOR_TUNE_STEP_HIGH : MOTOR_TUNE_STEP_LOW;
}
#endif

void updateTuneTarget(void)
{
    wheelSpeedStruct target = {0.0f, 0.0f, 0.0f, 0.0f};
    float value;

#if (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT)
    value = tuneStepTargetValue(); /* 阶跃测试：HIGH/LOW 周期切换或恒 HIGH（INTERVAL_S=0） */
#else
    value = MOTOR_TUNE_OPEN_LOOP_DUTY;
#endif

    switch (motorTuneSelect & 0x03u)
    {
        case 0u:
            target.fl = value;
            break;
        case 1u:
            target.fr = value;
            break;
        case 2u:
            target.bl = value;
            break;
        default:
            target.br = value;
            break;
    }

#if (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE)
    chassisApplicationApplyWheelTarget(target);
#elif (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT)
    motorControlSetWheelTargetCurrent(target);
#else
    motorControlSetOpenLoopOutput(target);
#endif
}

static const motorControlWheelSnapshotStruct* getSelectedWheel(const motorControlSnapshotStruct *snapshot)
{
    switch (motorTuneSelect & 0x03u)
    {
        case 0u:
            return &snapshot->fl;
        case 1u:
            return &snapshot->fr;
        case 2u:
            return &snapshot->bl;
        default:
            return &snapshot->br;
    }
}
#endif

#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) \
    && ((MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT) \
    || (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP))
/* 消费一次按键事件（短按/长按均算一次，不连发）：读到非 RELEASE 即 Clear 返回 1。 */
static uint8_t tuneKeyConsumed(menuKeyIndexEnum k)
{
    if (menuKeyGetState(k) != MENU_KEY_RELEASE)
    {
        menuKeyClear(k);
        return 1u;
    }
    return 0u;
}

/* TUNE 调参选轮：KEY_2/3/4/5 直选 FL/FR/BL/BR，KEY_1 复位为头文件默认轮。
 * 命中后立即 updateTuneTarget()——新轮目标生效、其余轮归零（防多轮同转）。前台 whileProcess 调。 */
void tuneWheelKeyScan(void)
{
    uint8_t changed = 0u;

    if (tuneKeyConsumed(MENU_KEY_1)) { motorTuneSelect = MOTOR_TUNE_WHEEL_SELECT; changed = 1u; }
    if (tuneKeyConsumed(MENU_KEY_2)) { motorTuneSelect = 0u; changed = 1u; } /* FL */
    if (tuneKeyConsumed(MENU_KEY_3)) { motorTuneSelect = 1u; changed = 1u; } /* FR */
    if (tuneKeyConsumed(MENU_KEY_4)) { motorTuneSelect = 2u; changed = 1u; } /* BL */
    if (tuneKeyConsumed(MENU_KEY_5)) { motorTuneSelect = 3u; changed = 1u; } /* BR */

    if (changed)
    {
        updateTuneTarget(); /* 新轮目标生效 + 旧轮归零（与 ISR 内调用幂等，单字节 select 切换原子）*/
    }
}
#endif
