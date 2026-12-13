#ifndef _MOTOR_CONTROL_H_
#define _MOTOR_CONTROL_H_

#include <stdint.h>

#include "chassisMecanum.h"
#include "encoder.h"

typedef struct
{
    float speedKp[4];
    float speedKi[4];
    float speedKd[4];
    float speedIntegralMax;
    float currentKp[4];
    float currentKi[4];
    float currentKd[4];
    float currentIntegralMax;
} motorControlParamViewStruct;

typedef struct
{
    float targetSpeed;
    float feedbackSpeed;
    float targetCurrent;
    float feedbackCurrent;
    float motorOutput;
    float speedControl;
    float currentControl;
} motorControlWheelSnapshotStruct;

typedef struct
{
    motorControlWheelSnapshotStruct fl;
    motorControlWheelSnapshotStruct fr;
    motorControlWheelSnapshotStruct bl;
    motorControlWheelSnapshotStruct br;
    uint32_t seq;
    uint8_t runawayLatched;
    uint8_t valid;
} motorControlSnapshotStruct;

void motorControlInit(void);
void motorControlApplyParams(const motorControlParamViewStruct *params);
void motorControlStopAll(void);
/* 调参专用：复位除 selected(0..3) 外所有轮（PID 清零 + 目标/输出归零 = 空闲自由），只保留选中轮闭环。
 * 解决调参时非选中轮在零目标下被主动控到 0 → PI 积分/增量累加器追编码器/电流噪声 + 电机静摩擦
 * 形成零设定点极限环震颤。须在每输出拍(500µs)调用，覆盖 currentTick 对非选中轮的输出。 */
void motorControlStopWheelExcept(uint8_t selected);

void motorControlSetWheelSpeed(wheelSpeedStruct targetSpeed);
void motorControlSetWheelTargetCurrent(wheelSpeedStruct targetCurrent);
void motorControlSetOpenLoopOutput(wheelSpeedStruct openLoopOutput);
void motorControlGetSnapshot(motorControlSnapshotStruct *out);

wheelSpeedStruct motorControlUpdateSpeedFeedback(encoderDataStruct encoderData);
void motorControlUpdateCurrentFeedback(void);
void motorControlSpeedTick(void);
void motorControlCurrentTick(void);
void motorControlOutput(void);

/* 失控保护：任一轮 motorOutput 持续饱和 MOTOR_RUNAWAY_TICKS(7s) → 持久锁定全车输出 0。
 * 解锁：复位/重上电后的静态初值，或 motorControlClearRunaway(运行时人工，菜单 K5 长按)。
 * 返回 1=已锁定（供显示/遥测状态观测，及 core0Loop 喂 buzzerSetRunaway 由 buzzer 库仲裁常鸣；本模块不再直写 BEEP）。 */
uint8_t motorControlIsRunawayLatched(void);

/* 运行时人工解锁失控锁定（菜单 HOME K5 长按）：motorControlStopAll(控制态+输出归零) + 清 latched/饱和计数，
 * 免断电从静止干净恢复重新发车（不写回失控瞬间陈旧饱和输出）。PRIMASK 临界区原子；不改参数，触发门槛不变。 */
void motorControlClearRunaway(void);

#endif
