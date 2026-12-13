#ifndef _TUNE_MODE_H_
#define _TUNE_MODE_H_

#include "configCore2Build.h" /* 守卫用 CORE2_BUILD_MODE / MOTOR_TUNE_MODE 宏 */

/*
 * core2 调参/显示分发层（从 core0Loop.c 抽出，纯结构迁移，行为不变）。
 *
 * 承接"显示 / 调试 / 选轮 / 调参目标"的模式分发实现：
 *   - PRODUCTION 大类：本模块显示/调试入口为 no-op，IPS114 由 chassisMenu 单一所有者接管。
 *   - TUNE 大类各子模式（CASCADE/CURRENT/OPEN_LOOP/LORA_TEST）：IPS114 本地显示
 *     + KEY_2..5 选轮（CASCADE/CURRENT/OPEN_LOOP）。
 * 由 core0Loop.c 的 processInit/pitProcess0/whileProcess 在对应时机调用。
 *
 * 注：函数沿用原名（最小改动、行为保持优先）；内部 getSelectedWheel/tuneKeyConsumed 为本 TU static。
 */

void tuneDisplayInit(void);    /* TUNE processInit 调用一次：按调参模式初始化 IPS114 */
void tuneDisplayUpdate(void);  /* TUNE whileProcess 100ms：刷新选中轮数据 */
uint8_t tuneModeGetSelectedWheel(void); /* 0=FL 1=FR 2=BL 3=BR；隐藏前台写/ISR读的私有状态 */

#if (MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT) \
    || (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP)
void updateTuneTarget(void);   /* 按私有选择状态设选中轮目标，其余轮归零 */
#endif
#if (CORE2_BUILD_MODE == CORE2_BUILD_TUNE) \
    && ((MOTOR_TUNE_MODE == MOTOR_TUNE_CASCADE) || (MOTOR_TUNE_MODE == MOTOR_TUNE_CURRENT) \
    || (MOTOR_TUNE_MODE == MOTOR_TUNE_OPEN_LOOP))
void tuneWheelKeyScan(void);   /* whileProcess：KEY_2..5 选 FL/FR/BL/BR，KEY_1 复位默认轮 */
#endif

#endif /* _TUNE_MODE_H_ */
