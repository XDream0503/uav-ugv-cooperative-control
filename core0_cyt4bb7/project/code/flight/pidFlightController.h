#ifndef _PID_FLIGHT_CONTROLLER_H_
#define _PID_FLIGHT_CONTROLLER_H_

#include <stdint.h>

/*
 * core0 定高飞控 PID（仅 FULL_ALT_HOLD，无调试模式）
 *   - 外环：角度 PID，3ms；位置式（pitch/roll）
 *   - 内环：角速度 PID，1ms；位置式（pitch/roll/yaw），反馈用 imuGyroFiltered*（1ms LPF）
 *   - 角速度前馈：PID 输出 + FF 系数 × 目标角速度，结果钳位
 *   - yaw 作为角速度差速闭环，yawRateRef 由偏航角度环（Phase 3）写入
 *   - 混控：基准油门 + 控制量（百分点）叠加到 FL/FR/BL/BR
 *   - 输出：motorSetThrottlePercent（油门行程 1100~1940µs 映射为 0~100%）
 *
 * ===== 物理轴映射（与 IMU.h 一致）=====
 *   物理 pitch（前倾正）← imuData.roll   & *imuGyroFilteredX
 *   物理 roll （左倾正）← imuData.pitch  & *imuGyroFilteredY
 *   物理 yaw  （CCW 正）← imuData.yaw    & *imuGyroFilteredZ
 *
 * ===== 混控符号（X 四旋翼，对齐 LQR 历史 T_ALLOC 物理约束）=====
 *   base 是 [0,100] 百分比；pitchCtrl / rollCtrl / yawCtrl 单位为"百分点"(pp)
 *   电机旋向: FL=CW, FR=CCW, BL=CCW, BR=CW
 *   本工程沿用 LQR 历史 T_ALLOC 的反号约定；若改用实际力矩方向为正，混控正负需全部翻转。
 *   正 pitchCtrl → 前倾力矩（T_ALLOC 反号）；正 rollCtrl → 左倾力矩；正 yawCtrl → CCW
 *   FL = base - pitchCtrl - rollCtrl + yawCtrl    (CW)
 *   FR = base - pitchCtrl + rollCtrl - yawCtrl    (CCW)
 *   BL = base + pitchCtrl - rollCtrl - yawCtrl    (CCW)
 *   BR = base + pitchCtrl + rollCtrl + yawCtrl    (CW)
 *
 * ===== 调参入口 =====
 *   所有 PID 参数 / 限幅 / 滤波系数默认值集中于 configFlightControlDefaults.h，
 *   本文件仅暴露状态机与生命周期。
 */

typedef struct
{
    uint32_t seq;
    float pitchRef; /* 目标角 rad（基准 + 位置环修正） */
    float rollRef;
    float pitchRateRef; /* 外环输出的目标角速度 rad/s */
    float rollRateRef;
    float yawRateRef; /* yaw 角速度目标 rad/s（偏航角度环输出 + 前馈） */

    float pitchCtrlPct; /* 内环 pitch 控制量（pp） */
    float rollCtrlPct;
    float yawCtrlPct; /* 内环 yaw 控制量（pp） */

    float baseThrottlePct;
    float motorPct[4];       /* FL/FR/BL/BR 混控后百分比 */
    float altitudeOffsetPct; /* 定高 PID 输出（pp，叠加到基准油门） */

    /* 视觉/遥控输入（由 core0Loop 在前台写入，ISR 内消费） */
    float visionErrX;    /* 像素误差 X（已含极性） */
    float visionErrY;    /* 像素误差 Y */
    float visionYawErr;  /* ^ 朝向误差 rad（已含极性） */
    uint8_t visionValid; /* 1=视觉目标有效（含丢失保持期：仍按上次误差/冻结输出闭环） */
    uint8_t visionHeld;  /* 1=目标丢失保持期：位置外环冻结速度目标，速度内环仍常驻运行 */
    /* KF 物理速度反馈（机体水平航向系 m/s，由 core0Loop 前台写入 velocityEstimatorGet/IsValid）。
     * 速度内环反馈用此替代像素速度：kfVelFwd=前向(对齐 pitch 环)、kfVelRight=右向(对齐 roll 环)。 */
    float kfVelFwd;      /* KF 前向速度 m/s（axis[0]） */
    float kfVelRight;    /* KF 右向速度 m/s（axis[1]） */
    uint8_t kfVelValid;  /* 1=KF 估计可信（velocityEstimatorIsValid）；0=失效→速度环冻结上次输出降级 */
    float ffVelFwd;      /* MOTION 速度目标前馈：前向速度 m/s，叠加到 pitch 速度环目标 */
    float ffVelRight;    /* MOTION 速度目标前馈：右向速度 m/s，叠加到 roll 速度环目标 */
    float ffPitch;       /* 运动前馈 pitch 角度增量 rad（core0Loop 由 vx 指令微分换算） */
    float ffRoll;        /* 运动前馈 roll 角度增量 rad（core0Loop 由 vy 指令微分换算） */
    float ffYawRate;     /* 运动前馈 yaw 角速度 rad/s（core0Loop 由 wz 直通换算） */

    uint8_t enabled;
    uint8_t padding[3];
} pidFlightSnapshotStruct;

typedef struct
{
    float visionErrX;
    float visionErrY;
    float visionYawErr;
    uint8_t visionValid;
    uint8_t visionHeld;
    float kfVelFwd;
    float kfVelRight;
    uint8_t kfVelValid;
    float ffVelFwd;
    float ffVelRight;
    float ffPitch;
    float ffRoll;
    float ffYawRate;
} pidFlightGuidanceCommandStruct;

/* ---------- 生命周期 ---------- */
void pidFlightControllerInit(void);
void pidFlightControllerStop(void);
void pidFlightControllerSetEnabled(uint8_t enabled);

/* 自动起飞 WAIT 期输出旁路：1=四路固定 Thr Min，跳过姿态/速度/位置/偏航闭环。 */
void pidFlightControllerSetIdleThrottleMode(uint8_t active);

/* 热重载：用 flightParams 最新值重置所有 PID 与基准油门/参考。
 * 仅允许在非 CLOSED_LOOP 态调用（cm_7_0 按 safetyState 门控，飞行中不触发）。 */
void pidFlightControllerApplyParams(void);

/* 同拍引导量批量发布：一次短PRIMASK提交，PIT不得观察到视觉/速度/角度前馈的混合拍。 */
void pidFlightControllerSetGuidanceCommand(
    const pidFlightGuidanceCommandStruct *command);

/* 热重连安全屏障由1ms控制owner消费，调用方不得用前台时间窗冒充控制拍。 */
void pidFlightControllerRequestMotionBarrier(uint8_t ticks);
uint8_t pidFlightControllerMotionBarrierPending(void);

void pidFlightControllerSetAltitudeOffset(float value);
void pidFlightControllerGetSnapshot(pidFlightSnapshotStruct *out);

/* 角速度环 tick：1ms 周期；内部按统一三分频依次调度姿态角环、
 * 物理速度环和视觉位置环。双 PIT(P1) 下读取 PIT_CH0 最近一次刷新的 imuGyroFiltered*。 */
void pidFlightControllerTick(void);

#endif /* _PID_FLIGHT_CONTROLLER_H_ */
