#ifndef _ALTITUDE_TOF_H_
#define _ALTITUDE_TOF_H_

#include <stdint.h>

/*
 * 定高 ToF facade：芯片分派 + 全部传感器数据加工。
 *   - init 时按 ALT_TOF_SENSOR_SELECT 绑定 L1X/L8CX 函数表，运行期不切换
 *   - 姿态补偿（斜距→垂直高度）、范围检查、时间域创新门控、无效冻结、
 *     差分速度低通、链路看门狗、健康态全部在本层完成
 *   - 定高闭环只通过 tofGetHeight() 取"当前高度 + 速度低通"，不接触任一芯片细节
 */

uint8_t altitudeTofInit(void);

/* 1ms ISR 周期调用：累加轮询节流计时 + 链路失活看门狗。 */
void altitudeTofTickMs(void);

/* 前台轮询：按节流周期放行一次取帧，做姿态补偿/范围/门控/速度低通，更新冻结值。 */
void altitudeTofUpdate(void);

/* 访问器：填入当前高度(mm)与速度低通(mm/s)。返回 1=本拍新鲜健康；
 * 0=冻结中（仍填上一有效高度与速度，距离与速度都不清零）。 */
uint8_t tofGetHeight(float *heightMm, float *velFiltered);

/* 发车门槛：链路活 且 测距可信 且 门控未悬挂 且 已有有效基线。 */
uint8_t altitudeTofIsHealthy(void);

/* 参数热重载：刷新速度低通 alpha 并清门控/无效累计（非 CLOSED_LOOP 态调用）。 */
void altitudeTofApplyParams(void);

#endif /* _ALTITUDE_TOF_H_ */
