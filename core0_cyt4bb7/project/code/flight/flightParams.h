#ifndef _FLIGHT_PARAMS_H_
#define _FLIGHT_PARAMS_H_

#include <stdint.h>

#include "PID.h" /* pidInitFromParams 用 PID 类型 + pidInit */

/*
 * core0 飞控可调参数 RAM 镜像（替代飞控默认值编译期直读）
 *
 *   背景：菜单系统（cm_7_1）需在运行时编辑全部飞控参数并经共享内存下发给
 *   cm_7_0 热重载。原先这些参数是编译期宏，无法运行时改，故抽出为本结构。
 *
 *   默认值单一真相源：多数飞控参数来自 configFlightControlDefaults.h；
 *   ToF 时间域门控最大速度 altTofMaxSpeedMmS 来自
 *   configAltitudeTof.h::ALT_TOF_MAX_SPEED_MM_S。flightParamsLoadDefaults() 从宏
 *   初始化本结构，菜单/flash 在此基础上覆盖。改默认值只改对应 config*.h。
 *
 *   编译期锁定项（不进本结构，仍是宏，改运行时会破坏 ISR 调度/ToF 时序）：
 *     PID_FLIGHT_CASCADE_DIV / PID_FLIGHT_ANGLE_LOOP_DIV /
 *     PID_FLIGHT_POS_VEL_LOOP_DIV / PID_FLIGHT_POS_LOOP_DIV /
 *     PID_FLIGHT_YAW_ANGLE_LOOP_DIV /
 *     ALT_TOF_SENSOR_SELECT / ALT_TOF_L8CX_COMM_SELECT /
 *     configAltitudeTof.h 中除 ALT_TOF_MAX_SPEED_MM_S 外的 ALT_TOF_* /
 *     configFlightTiming.h 的 ALTITUDE_HOLD_OUTER_DIV
 *
 *   并发约定：flightParams 被 ISR（pitProcess0 姿态保护 / pitProcess1 控制环）
 *   与前台（core0Loop 热重载、altitudeHold）共享，声明 volatile。热重载（整块
 *   memcpy + apply）仅在非 CLOSED_LOOP 态由前台执行；float 字段 4 字节对齐，
 *   单字写原子，ISR 读到的恒为合法浮点（不会撕裂为 NaN）。
 */

/* PID 参数子结构（kp/ki/kd/积分限幅/D 项 LPF 系数），对应 pidInit 入参 */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integralMax; /* != 0 → 位置式；== 0 → 增量式 */
    float dlpfAlpha;   /* >=1 不启用 D 项 LPF */
} flightPidParamStruct;

/* 用 PID 子结构初始化一个 PID 实例（kp/ki/kd/积分限幅/D项LPF 直接映射 pidInit 入参，
 * target 另传）。活动参数由仓库私有持有，owner 缓存后按 const 指针读。
 * 公共内联（原在 pidFlightController.c）：pidFlightController 与 altitudeHold 共用，避免手工展开 pidInit。 */
static inline void pidInitFromParams(PID* obj, const flightPidParamStruct* p, float target)
{
    pidInit(obj, p->integralMax, target, p->kp, p->ki, p->kd, p->dlpfAlpha);
}

typedef struct
{
    /* ---- 调试开关（原编译期 #if，改运行时）---- */
    uint8_t visionPosErrEnable; /* 1=位置闭环用视觉误差；0=误差恒 0 仅前馈 */
    uint8_t systemMode;         /* 空地系统模式 1=车不动 2=RS485自主 3=LoRa转发（语义见 uartLinkProto.h UART_LINK_SYS_MODE_*）*/
    uint8_t padding[2]; /* 不承载业务语义；保持后续 float 对齐。 */

    /* ---- 油门 ---- */
    float baseThrottlePct;
    float throttleMinPct;
    float throttleMaxPct;

    /* ---- 角度参考 ---- */
    float pitchRefRad;
    float rollRefRad;

    /* ---- 角度外环 PID ---- */
    flightPidParamStruct pitchAngle;
    flightPidParamStruct rollAngle;
    float rateCmdLimitPitch;
    float rateCmdLimitRoll;

    /* ---- 角速度内环 PID ---- */
    flightPidParamStruct pitchRate;
    flightPidParamStruct rollRate;
    flightPidParamStruct yawRate;
    float yawRateRefRadS;
    float pitchRateFF;
    float rollRateFF;
    float ctrlLimitPctPitch;
    float ctrlLimitPctRoll;
    float ctrlLimitPctYaw;

    /* ---- IMU 角速度 LPF ---- */
    float gyroLpfAlpha;

    /* ---- 定高双环 ---- */
    float altTargetMm;
    float altDistMinMm;
    float altDistMaxMm;
    float altTimeoutMs;
    float altVelLpfAlpha;
    flightPidParamStruct altPos;
    flightPidParamStruct altVel;
    float altVelFF;
    float altOffsetLimitPct;
    float altVelCmdLimit;

    /* ---- 姿态安全保护 ---- */
    float postureSafePitchMinRad;
    float postureSafePitchMaxRad;
    float postureSafeRollMinRad;
    float postureSafeRollMaxRad;
    float postureSafeGyroMaxRadS;

    /* ---- 定点串级：位置环(外) + 速度环(内，常驻闭环) ---- */
    flightPidParamStruct posX;     /* 位置环 X：err → 物理速度目标 m/s */
    flightPidParamStruct posY;     /* 位置环 Y */
    flightPidParamStruct posVelX;  /* 速度环 X：KF 速度误差 m/s → 角度修正 */
    flightPidParamStruct posVelY;  /* 速度环 Y */
    float posVelCmdLimit;          /* 位置环输出(物理速度目标 m/s)限幅 */
    float posAngleLimitRad;        /* 速度环输出(角度修正)限幅 */
    float posAttCompXGainPxPerRad; /* X轴位置误差姿态去旋转增益，可负，px/rad */
    float posAttCompYGainPxPerRad; /* Y轴位置误差姿态去旋转增益，可负，px/rad */

    /* ---- 偏航角度环（^ 朝向对准）---- */
    flightPidParamStruct yawAngle;
    float yawRateCmdLimit;

    /* ---- 运动前馈接口（车辆运动指令 → 飞机从动；接口常开，无 MOTION/超时则喂零）
     * motionVelFf 直接使用 vx/vy；yawOrbit 用 wz 与飞机相对底盘转心偏置生成切向速度；
     * motionFfVx/Vy 使用 vx/vy 指令微分；motionFfWz 仍直通 wz。 ---- */
    float motionVelFfVxToFwd;
    float motionVelFfVyToRight;
    float motionFfVxToPitch;
    float motionFfVyToRoll;
    float motionFfWzToYaw;
    float motionFfVxDiffLimitMps2;
    float motionFfVyDiffLimitMps2;
    float motionFfVxDiffLpfAlpha;
    float motionFfVyDiffLpfAlpha;
    float motionYawOrbitOffsetFwdM;   /* 底盘转心 -> 飞机期望投影，前为正、后为负，m */
    float motionYawOrbitOffsetRightM; /* 底盘转心 -> 飞机期望投影，右为正、左为负，m */

    /* ---- ToF 时间域门控（运行时可调 + flash 持久化）---- */
    float altTofMaxSpeedMmS; /* ToF 创新门单帧最大垂直速度 mm/s：maxStep=本值×实测帧间隔(下限 ALT_TOF_MIN_STEP_MM)，超此判离群冻结 */
} flightParamsStruct;

/* 用对应 config 头的默认宏初始化目标结构（多数来自 configFlightControlDefaults.h；
 * altTofMaxSpeedMmS 来自 configAltitudeTof.h）。 */
void flightParamsLoadDefaults(flightParamsStruct* p);

/* 硬安全校验/不变量修正：就地钳位非法值（负增益、上下限反转、LPF alpha 越界等）。
 * cm_7_1 菜单推送前 + cm_7_0 接收后都应调用，防止菜单调出危险参数。 */
void flightParamsSanitize(flightParamsStruct* p);

/* 参数仓库 facade。活动参数仅由本模块持有；仅允许初始化和前台配置维护owner调用，
 * 不得从ISR调用Get/Commit。调用方取得值副本，不得持有内部指针。 */
void flightParamsSetInitial(const flightParamsStruct* initial);
uint8_t flightParamsCommit(const flightParamsStruct* candidate);
void flightParamsGetActive(flightParamsStruct* out);

#endif /* _FLIGHT_PARAMS_H_ */
