#ifndef _ALTITUDE_HOLD_H_
#define _ALTITUDE_HOLD_H_

#include <stdint.h>

/*
 * core0 ToF 定高双环闭环本体（数据加工已下沉到 altitudeTof facade）：
 *   外环：高度位置 PID（内环三分频），输入 = facade 垂直高度，输出 = 目标速度
 *   内环：每个有效测量执行，输入 = facade 速度低通，输出 = 油门偏移 pp
 *   本层只保留：安全态门控 + 位置环 PID + 速度环 PID + 输出限幅 + 写 altitudeOffsetPct。
 *   姿态补偿 / 范围检查 / 时间域门控 / 无效冻结 / 速度低通 / 链路看门狗 / 健康态
 *   全部在 altitudeTof facade 完成，本层经 tofGetHeight() 一次性取高度+速度低通。
 */

typedef struct
{
    uint32_t seq;
    uint16_t distanceMm; /* facade 当前垂直高度（遥测/调试镜像） */
    uint8_t healthy;
    uint8_t controlEnabled;
    uint8_t failsafeStage;
    uint8_t requestDisarm;
    uint16_t faultAgeMs;
    float outputPct;     /* 定高 PID 输出（pp，镜像 altitudeOffsetPct，调试用） */
} altitudeHoldSnapshotStruct;

typedef enum
{
    ALTITUDE_FAILSAFE_NORMAL = 0u,
    ALTITUDE_FAILSAFE_HOLD = 1u,
    ALTITUDE_FAILSAFE_RAMP = 2u
} altitudeFailsafeStageEnum;

uint8_t altitudeHoldInit(void); /* 1=ToF facade 初始化成功，0=失败；控制层仍保持安全失效态 */
void altitudeHoldUpdate(uint32_t nowMs);

/* 外部目标高度覆盖（mm）：自动起飞时序每拍喂目标，替代直接读 flightParams.altTargetMm。
 * 仅写缓存 currentTarget；下一次位置外环拍（altitudeHoldUpdate 的 OUTER_DIV 分支）据此更新
 * altPosPid.expectedValue。非 CLOSED_LOOP 态写入无副作用（update 早返回）。前台调用，非 ISR。 */
void altitudeHoldSetTargetMm(float targetMm);

/* 自动起飞 WAIT 期门控：0=只更新 ToF 遥测，定高 PID 不推进且输出清零。 */
void altitudeHoldSetControlEnabled(uint8_t enabled);

/* ToF 失活看门狗 + 轮询节流计时：1ms ISR 周期调用，转发到 altitudeTof facade。 */
void altitudeHoldTickMs(void);

/* 参数热重载：重置定高 PID/目标高度并级联刷新 facade 滤波参数（非 CLOSED_LOOP 态调用）。 */
void altitudeHoldApplyParams(void);

/* ToF 是否健康（发车门槛）：转发 altitudeTofIsHealthy()
 * = 链路活 且 测距可信 且 门控未悬挂 且 已有有效基线。安全状态机据此拒绝发车。 */
uint8_t altitudeHoldIsHealthy(void);
void altitudeHoldGetSnapshot(altitudeHoldSnapshotStruct *out);

#endif /* _ALTITUDE_HOLD_H_ */
