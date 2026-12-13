#ifndef _RGB_ANIMATOR_H_
#define _RGB_ANIMATOR_H_

#include <stdint.h>

/*
 * core1 cm_7_1 RGB 起飞编排动画层（决策/渲染分离）。
 *   core0 takeoffSequencer 产"意图码"(UART_LINK_RGB_*) → CORE0_STATUS sysCtrl 下发 → 共享内存
 *   keyEventToMenuStruct.core0RgbIntent → 本层据意图本地自演动画(频率/亮度斜坡)，输出 RGB 期望
 *   亮度，由 rgbStatusLed 用其 setRgb 原语应用。意图=NORMAL 时本层 inactive，放行原状态灯优先级链。
 *   纯 cm_7_1 前台（rgbStatusLedUpdate 内 PIT_CH2 10ms 调），无 ISR / 无跨核共享。
 *   单向依赖：rgbStatusLed → rgbAnimator（本层不反向调 rgbStatusLed，仅算色返回）。
 */

void rgbAnimInit(void);
void rgbAnimSet(uint8_t intent); /* 设意图码(UART_LINK_RGB_*)；意图变化即重置动画相位/计时 */
void rgbAnimTick(void);          /* 每 10ms：推进动画相位与计时 */
uint8_t rgbAnimActive(void);     /* 1=非 NORMAL(本层接管渲染)；0=放行原状态灯链 */
void rgbAnimRender(uint8_t* rPct, uint8_t* gPct, uint8_t* bPct); /* 算当前 RGB 期望亮度 0~100 */

#endif /* _RGB_ANIMATOR_H_ */
