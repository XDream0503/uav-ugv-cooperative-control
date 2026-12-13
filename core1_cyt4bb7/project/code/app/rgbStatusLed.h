#ifndef _RGB_STATUS_LED_H_
#define _RGB_STATUS_LED_H_

#include <stdint.h>

/*
 * rgbStatusLed - core1 cm_7_1 RGB 状态灯（两核共用状态标志硬件）
 *
 * 硬件: P05_0(B)/P05_1(R)/P05_2(G) → TCPWM CH09/CH10/CH11，共阳极低电平点亮。
 *   占空比越小越亮(duty 0=全亮, 10000=灭)。最大亮度限 30%(RGB_MAX_BRIGHT_PCT)。
 *
 * 状态来源(综合 core0+core1 整机):
 *   - 本地(cm_7_1 直接读): initReadyFlag / menuState / beaconCount
 *   - core0(由前台路由器发布一份打包事实): linkUp / core0SafetyState /
 *     core0StatusFlags(cm70Ready/velValid/targetValid/tofHealthy)
 *
 * 双维编码(用户要求): 飞行/待命档用 颜色(^灯板目标有效=绿/无=红) + 明暗(速度估计有效=亮/失效=暗)
 *   同时表达两个飞控健康维度。其余档用颜色+动效(常亮/闪烁/呼吸)区分。
 *
 * 全部经 core1 cm_7_1 的 PIT_CH2 10ms tick(pitProcess0)调用, 稳定节拍软生成动效。
 */

/* 初始化三路 PWM(默认灭)。须在 pwm 相关时钟就绪后调用。 */
void rgbStatusLedInit(void);
void rgbStatusLedSetHardwareInitFault(uint8_t active);
void rgbStatusLedPublishCore0Facts(uint8_t ready, uint8_t linkUp,
    uint8_t statusValid, uint8_t safetyState, uint8_t statusFlags,
    uint8_t rgbIntent);

/* 刷新一次(PIT_CH2 10ms ISR 每 tick 调)。内部只读本地状态和前台原子发布的打包事实，
 * 不在ISR访问跨核共享区；软生成动效并设置三路占空比。
 *   core1Ready: cm_7_1 初始化完成标志(initReadyFlag)
 *   menuStateVal: 当前菜单态(menuStateEnum, 仅用于区分 WAIT_LINK 等; 传 uint8_t 避免头依赖)
 *   beaconCount: 当前确认信标数 */
void rgbStatusLedUpdate(uint8_t core1Ready, uint8_t menuStateVal, uint16_t beaconCount);

#endif /* _RGB_STATUS_LED_H_ */
