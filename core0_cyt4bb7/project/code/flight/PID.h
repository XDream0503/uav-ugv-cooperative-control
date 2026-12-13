#ifndef _PID_H_
#define _PID_H_

#include <stdint.h>

#include "lowPassFilter.h"

/*
 * 通用 PID 控制器
 *   - integralMax == 0 → 增量式（用于电流/速度类无稳态的环；D 项 LPF 强制不启用）
 *   - integralMax > 0  → 位置式（积分限幅自动按 ki 折算）
 *
 * D 项低通：
 *   - derivativeLpfAlpha >= 1.0f             → 不启用（位置式直接乘 kd）
 *   - derivativeLpfAlpha ∈ (0,1) 且 位置式   → 启用，对 (error - lastError) 过一阶 LPF 后再乘 kd
 *   - 增量式无视 alpha
 *
 * 用法：
 *   PID pitchAnglePid;
 *   pidInit(&pitchAnglePid, 5.0f, 0.0f, 4.0f, 0.0f, 0.02f, 1.0f);    // 位置式无 D 项 LPF
 *   pidInit(&pitchRatePid, 5.0f, 0.0f, 17.1f, 0.0f, 17.0f, 0.3f);    // 位置式 + D 项 LPF
 *   pitchAnglePid.expectedValue = targetAngle;
 *   pidProcess(&pitchAnglePid, currentAngle);
 *   float out = pitchAnglePid.controlValue;
 */

typedef struct PID PID;
typedef void (*pidProcessHandlerFn)(PID *obj, float currentValue);

struct PID
{
    float expectedValue;
    float kp;
    float ki;
    float kd;

    float lastError;
    float beforeLastError;
    float integral;
    float integralMax;

    float controlValue;

    LowPassFilterData dLpf;
    uint8_t dLpfEnabled;

    pidProcessHandlerFn process;
};

/* 初始化：integralMax==0 选增量式，否则位置式。
 * integralMax 的含义：积分项在控制量单位下的最大贡献（内部换算为 |integral| ≤ integralMax/|ki|）
 * derivativeLpfAlpha：D 项一阶 LPF 系数；语义见文件头注释 */
void pidInit(PID *obj, float integralMax, float target, float kp, float ki, float kd, float derivativeLpfAlpha);
void pidProcess(PID *obj, float currentValue);
/* 清零 PID 运行状态（expectedValue/lastError/beforeLastError/integral/controlValue + 重置 D 项 LPF），
 * 保留 kp/ki/kd/integralMax/process 等配置；用于使能切换、急停、回放等需复位累加器的场景。 */
void pidReset(PID *obj);

#endif /* _PID_H_ */
