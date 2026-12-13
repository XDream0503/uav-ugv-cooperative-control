#include "flightParams.h"

#include <stddef.h>
#include <string.h>

#include "commonDef.h"
#include "configAltitudeTof.h" /* ALT_TOF_MAX_SPEED_MM_S 作 altTofMaxSpeedMmS 默认来源 */
#include "configFlightControlDefaults.h"

/*
 * core0 飞控参数 RAM 镜像实现。
 *   活动参数由本模块私有持有；各 owner 只在 Init/ApplyParams 时缓存自己的窄配置。
 *   cm_7_1 也编译本文件（共用 flightParamsLoadDefaults 给菜单初始化默认值）。
 */

static flightParamsStruct activeParams;
static uint32_t activeRevision;

typedef char flight_params_padding_prefix_layout_assert[
    ((offsetof(flightParamsStruct, padding) == 2u) &&
     (offsetof(flightParamsStruct, baseThrottlePct) == 4u)) ? 1 : -1];

void flightParamsLoadDefaults(flightParamsStruct* p)
{
    if (0 == p) return;

    p->visionPosErrEnable = FLIGHT_VISION_POS_ERR_ENABLE;
    p->systemMode = FLIGHT_SYSTEM_MODE_DEFAULT;
    p->padding[0] = 0u;
    p->padding[1] = 0u;

    /* 油门 */
    p->baseThrottlePct = PID_FLIGHT_BASE_THROTTLE_PCT;
    p->throttleMinPct = PID_FLIGHT_THROTTLE_PCT_MIN;
    p->throttleMaxPct = PID_FLIGHT_THROTTLE_PCT_MAX;

    /* 角度参考 */
    p->pitchRefRad = PID_FLIGHT_PITCH_REF_RAD;
    p->rollRefRad = PID_FLIGHT_ROLL_REF_RAD;

    /* 角度外环 PID */
    p->pitchAngle.kp = PID_FLIGHT_PITCH_ANGLE_KP;
    p->pitchAngle.ki = PID_FLIGHT_PITCH_ANGLE_KI;
    p->pitchAngle.kd = PID_FLIGHT_PITCH_ANGLE_KD;
    p->pitchAngle.integralMax = PID_FLIGHT_PITCH_ANGLE_INTEGRAL_MAX;
    p->pitchAngle.dlpfAlpha = PID_FLIGHT_PITCH_ANGLE_DLPF_ALPHA;

    p->rollAngle.kp = PID_FLIGHT_ROLL_ANGLE_KP;
    p->rollAngle.ki = PID_FLIGHT_ROLL_ANGLE_KI;
    p->rollAngle.kd = PID_FLIGHT_ROLL_ANGLE_KD;
    p->rollAngle.integralMax = PID_FLIGHT_ROLL_ANGLE_INTEGRAL_MAX;
    p->rollAngle.dlpfAlpha = PID_FLIGHT_ROLL_ANGLE_DLPF_ALPHA;

    p->rateCmdLimitPitch = PID_FLIGHT_RATE_CMD_LIMIT_PITCH;
    p->rateCmdLimitRoll = PID_FLIGHT_RATE_CMD_LIMIT_ROLL;

    /* 角速度内环 PID */
    p->pitchRate.kp = PID_FLIGHT_PITCH_RATE_KP;
    p->pitchRate.ki = PID_FLIGHT_PITCH_RATE_KI;
    p->pitchRate.kd = PID_FLIGHT_PITCH_RATE_KD;
    p->pitchRate.integralMax = PID_FLIGHT_PITCH_RATE_INTEGRAL_MAX;
    p->pitchRate.dlpfAlpha = PID_FLIGHT_PITCH_RATE_DLPF_ALPHA;

    p->rollRate.kp = PID_FLIGHT_ROLL_RATE_KP;
    p->rollRate.ki = PID_FLIGHT_ROLL_RATE_KI;
    p->rollRate.kd = PID_FLIGHT_ROLL_RATE_KD;
    p->rollRate.integralMax = PID_FLIGHT_ROLL_RATE_INTEGRAL_MAX;
    p->rollRate.dlpfAlpha = PID_FLIGHT_ROLL_RATE_DLPF_ALPHA;

    p->yawRate.kp = PID_FLIGHT_YAW_RATE_KP;
    p->yawRate.ki = PID_FLIGHT_YAW_RATE_KI;
    p->yawRate.kd = PID_FLIGHT_YAW_RATE_KD;
    p->yawRate.integralMax = PID_FLIGHT_YAW_RATE_INTEGRAL_MAX;
    p->yawRate.dlpfAlpha = PID_FLIGHT_YAW_RATE_DLPF_ALPHA;

    p->yawRateRefRadS = PID_FLIGHT_YAW_RATE_REF_RAD_S;
    p->pitchRateFF = PID_FLIGHT_PITCH_RATE_FF;
    p->rollRateFF = PID_FLIGHT_ROLL_RATE_FF;
    p->ctrlLimitPctPitch = PID_FLIGHT_CTRL_LIMIT_PCT_PITCH;
    p->ctrlLimitPctRoll = PID_FLIGHT_CTRL_LIMIT_PCT_ROLL;
    p->ctrlLimitPctYaw = PID_FLIGHT_CTRL_LIMIT_PCT_YAW;

    /* IMU 角速度 LPF */
    p->gyroLpfAlpha = GYRO_LPF_ALPHA;

    /* 定高双环 */
    p->altTargetMm = (float) ALTITUDE_HOLD_TARGET_MM;
    p->altDistMinMm = (float) ALTITUDE_HOLD_DIST_MIN_MM;
    p->altDistMaxMm = (float) ALTITUDE_HOLD_DIST_MAX_MM;
    p->altTimeoutMs = (float) ALTITUDE_HOLD_TIMEOUT_MS;
    p->altVelLpfAlpha = ALTITUDE_HOLD_VEL_LPF_ALPHA;

    p->altPos.kp = ALTITUDE_HOLD_POS_KP;
    p->altPos.ki = ALTITUDE_HOLD_POS_KI;
    p->altPos.kd = ALTITUDE_HOLD_POS_KD;
    p->altPos.integralMax = ALTITUDE_HOLD_POS_INTEGRAL_MAX;
    p->altPos.dlpfAlpha = ALTITUDE_HOLD_POS_DLPF_ALPHA;

    p->altVel.kp = ALTITUDE_HOLD_VEL_KP;
    p->altVel.ki = ALTITUDE_HOLD_VEL_KI;
    p->altVel.kd = ALTITUDE_HOLD_VEL_KD;
    p->altVel.integralMax = ALTITUDE_HOLD_VEL_INTEGRAL_MAX;
    p->altVel.dlpfAlpha = ALTITUDE_HOLD_VEL_DLPF_ALPHA;

    p->altVelFF = ALTITUDE_HOLD_VEL_FF;
    p->altOffsetLimitPct = ALTITUDE_HOLD_OFFSET_LIMIT_PCT;
    p->altVelCmdLimit = ALTITUDE_HOLD_VEL_CMD_LIMIT;

    /* 姿态安全保护 */
    p->postureSafePitchMinRad = POSTURE_SAFE_PITCH_MIN_RAD;
    p->postureSafePitchMaxRad = POSTURE_SAFE_PITCH_MAX_RAD;
    p->postureSafeRollMinRad = POSTURE_SAFE_ROLL_MIN_RAD;
    p->postureSafeRollMaxRad = POSTURE_SAFE_ROLL_MAX_RAD;
    p->postureSafeGyroMaxRadS = POSTURE_SAFE_GYRO_MAX_RAD_S;

    /* 位置环 */
    p->posX.kp = PID_FLIGHT_POS_X_KP;
    p->posX.ki = PID_FLIGHT_POS_X_KI;
    p->posX.kd = PID_FLIGHT_POS_X_KD;
    p->posX.integralMax = PID_FLIGHT_POS_X_INTEGRAL_MAX;
    p->posX.dlpfAlpha = PID_FLIGHT_POS_X_DLPF_ALPHA;

    p->posY.kp = PID_FLIGHT_POS_Y_KP;
    p->posY.ki = PID_FLIGHT_POS_Y_KI;
    p->posY.kd = PID_FLIGHT_POS_Y_KD;
    p->posY.integralMax = PID_FLIGHT_POS_Y_INTEGRAL_MAX;
    p->posY.dlpfAlpha = PID_FLIGHT_POS_Y_DLPF_ALPHA;

    p->posAngleLimitRad = PID_FLIGHT_POS_ANGLE_LIMIT_RAD;

    /* 位置速度环（内侧）+ 姿态补偿 */
    p->posVelX.kp = PID_FLIGHT_POS_VX_KP;
    p->posVelX.ki = PID_FLIGHT_POS_VX_KI;
    p->posVelX.kd = PID_FLIGHT_POS_VX_KD;
    p->posVelX.integralMax = PID_FLIGHT_POS_VX_INTEGRAL_MAX;
    p->posVelX.dlpfAlpha = PID_FLIGHT_POS_VX_DLPF_ALPHA;

    p->posVelY.kp = PID_FLIGHT_POS_VY_KP;
    p->posVelY.ki = PID_FLIGHT_POS_VY_KI;
    p->posVelY.kd = PID_FLIGHT_POS_VY_KD;
    p->posVelY.integralMax = PID_FLIGHT_POS_VY_INTEGRAL_MAX;
    p->posVelY.dlpfAlpha = PID_FLIGHT_POS_VY_DLPF_ALPHA;

    p->posVelCmdLimit = PID_FLIGHT_POS_VEL_CMD_LIMIT;
    p->posAttCompXGainPxPerRad = PID_FLIGHT_POS_ATT_COMP_X_GAIN_PX_PER_RAD;
    p->posAttCompYGainPxPerRad = PID_FLIGHT_POS_ATT_COMP_Y_GAIN_PX_PER_RAD;

    /* 偏航角度环 */
    p->yawAngle.kp = PID_FLIGHT_YAW_ANGLE_KP;
    p->yawAngle.ki = PID_FLIGHT_YAW_ANGLE_KI;
    p->yawAngle.kd = PID_FLIGHT_YAW_ANGLE_KD;
    p->yawAngle.integralMax = PID_FLIGHT_YAW_ANGLE_INTEGRAL_MAX;
    p->yawAngle.dlpfAlpha = PID_FLIGHT_YAW_ANGLE_DLPF_ALPHA;

    p->yawRateCmdLimit = PID_FLIGHT_YAW_RATE_CMD_LIMIT;

    /* 运动前馈接口：三模式常开，默认增益来自 configFlightControlDefaults.h；无 MOTION/超时则喂零 */
    p->motionVelFfVxToFwd = FLIGHT_MOTION_VEL_FF_VX_TO_FWD;
    p->motionVelFfVyToRight = FLIGHT_MOTION_VEL_FF_VY_TO_RIGHT;
    p->motionFfVxToPitch = FLIGHT_MOTION_FF_VX_TO_PITCH;
    p->motionFfVyToRoll = FLIGHT_MOTION_FF_VY_TO_ROLL;
    p->motionFfWzToYaw = FLIGHT_MOTION_FF_WZ_TO_YAW;
    p->motionFfVxDiffLimitMps2 = FLIGHT_MOTION_FF_VX_DIFF_LIMIT_MPS2;
    p->motionFfVyDiffLimitMps2 = FLIGHT_MOTION_FF_VY_DIFF_LIMIT_MPS2;
    p->motionFfVxDiffLpfAlpha = FLIGHT_MOTION_FF_VX_DIFF_LPF_ALPHA;
    p->motionFfVyDiffLpfAlpha = FLIGHT_MOTION_FF_VY_DIFF_LPF_ALPHA;
    p->motionYawOrbitOffsetFwdM = FLIGHT_MOTION_YAW_ORBIT_OFFSET_FWD_M;
    p->motionYawOrbitOffsetRightM = FLIGHT_MOTION_YAW_ORBIT_OFFSET_RIGHT_M;

    /* ToF 时间域门控最大垂直速度默认（configAltitudeTof.h 宏作单一真相源） */
    p->altTofMaxSpeedMmS = (float) ALT_TOF_MAX_SPEED_MM_S;
}

/* PID 子参数硬约束：增益/积分限幅非负，D 项 LPF alpha 落在 (0,1] 或 >=1(不启用) */
/* ===== 硬安全上限（防菜单把安全边界放空）===== */
#define SAN_GAIN_MAX                (500.0f)     /* PID 增益绝对上限 */
#define SAN_INTEGRAL_MAX            (5000.0f)    /* 积分限幅绝对上限 */
#define SAN_CTRL_PCT_MAX            (100.0f)     /* 控制量百分点上限 */
#define SAN_RATE_CMD_MAX            (2000.0f)    /* 角速度指令限幅上限 rad/s 量纲(留宽) */
#define SAN_POSTURE_ABS_MAX         (1.6f)       /* 姿态保护窗口绝对上限 ≈91°(rad)，容纳出厂 ±1.5 默认且不得放空到翻倒 */
#define SAN_POSTURE_GYRO_MAX        (50.0f)      /* 姿态保护角速度上限 rad/s */
#define SAN_ALT_DIST_MAX            (4000.0f)    /* 定高距离上限 mm(VL53L1X 量程内) */
#define SAN_ALT_OFFSET_MAX          (100.0f)     /* 定高油门偏移上限 % */
#define SAN_FF_ABS_MAX              (10.0f)      /* 前馈系数绝对上限 */
#define SAN_POS_ANGLE_MAX           (1.20f)      /* 位置环输出角度限幅上限 rad(对齐默认 POS_ANGLE_LIMIT_RAD，原 1.0 会把默认钳回) */
#define SAN_POS_VEL_CMD_MAX         (8.0f)       /* 位置环物理速度指令限幅上限 m/s(像素域已弃用,默认 4.0,留余量) */
#define SAN_POS_VEL_CMD_MIN         (0.1f)       /* 下限 m/s：防菜单/默认误置 0 静默清零速度目标(位置保持失效无告警),类比 SAN_POS_INTEGRAL_MIN */
#define SAN_POS_ATT_COMP_MAX        (500.0f)     /* 姿态补偿增益绝对上限 px/rad(可负) */
#define SAN_POS_INTEGRAL_MIN        (0.001f)     /* 定点四环 integralMax 非零下限：=0 会令 PID.c 选增量式，违反"位置式"硬约束 */
#define SAN_ALT_TIMEOUT_MAX         (2000.0f)    /* 定高无效测距保留旧输出窗口上限 ms(防菜单调过长) */
#define SAN_ALT_VELCMD_MAX          (1000000.0f) /* 定高速度指令限幅上限 mm/s 量纲(高于出厂 500000，仅防绝对溢出) */
#define SAN_MOTION_DIFF_LIMIT_MAX   (10.0f)      /* 运动指令微分限幅上限 m/s^2 */
#define SAN_ALT_TOF_MAXSPEED_MIN    (500.0f)     /* ToF 门控最大垂直速度下限 mm/s：过小会误杀真实爬降 */
#define SAN_ALT_TOF_MAXSPEED_MAX    (10000.0f)   /* ToF 门控最大垂直速度上限 mm/s：过大门控失效 */
#define SAN_MOTION_ORBIT_OFFSET_MAX (1.5f)       /* 底盘转心到飞机期望投影的可调偏置上限 m */

static uint8_t flightParamsAllFinite(const flightParamsStruct* p)
{
    const float* values = &p->baseThrottlePct;
    uint32_t count = (uint32_t) ((sizeof(*p) - offsetof(flightParamsStruct, baseThrottlePct)) / sizeof(float));
    uint32_t i;

    for (i = 0u; i < count; i++)
    {
        if (floatIsFinite(values[i]) == 0u) return 0u;
    }
    return 1u;
}

static void sanitizePid(flightPidParamStruct* g)
{
    g->kp = clampf(g->kp, 0.0f, SAN_GAIN_MAX);
    g->ki = clampf(g->ki, 0.0f, SAN_GAIN_MAX);
    g->kd = clampf(g->kd, 0.0f, SAN_GAIN_MAX);
    g->integralMax = clampf(g->integralMax, 0.0f, SAN_INTEGRAL_MAX);
    /* dlpfAlpha 必须 >0；>=1 表示不启用 LPF，合法 */
    if (g->dlpfAlpha <= 0.0f) g->dlpfAlpha = 1.0f;
}

/*
 * 硬安全校验/不变量修正：菜单下发的参数可能被调成负值或上下限反转，
 * 直接喂给控制环会导致电机钳位失效/积分发散。cm_7_1 推送前与 cm_7_0 接收后
 * 都调用本函数，保证 flightParams 始终满足物理不变量（就地修正，不依赖调用方）。
 */
void flightParamsSanitize(flightParamsStruct* p)
{
    if (0 == p) return;

    if (flightParamsAllFinite(p) == 0u)
    {
        flightParamsLoadDefaults(p);
        p->systemMode = 1u;
        p->padding[0] = 0u;
        p->padding[1] = 0u;
    }

    p->visionPosErrEnable = (p->visionPosErrEnable != 0u) ? 1u : 0u;

    /* 空地系统模式钳位 1..3（防菜单/flash 注入非法值，越界回安全默认 1=车不动）*/
    if ((p->systemMode < 1u) || (p->systemMode > 3u))
    {
        p->systemMode = FLIGHT_SYSTEM_MODE_DEFAULT;
    }
    p->padding[0] = 0u;
    p->padding[1] = 0u;

    /* 油门：范围 [0,100]，min<=base<=max，且 min<max */
    p->throttleMinPct = clampf(p->throttleMinPct, 0.0f, 100.0f);
    p->throttleMaxPct = clampf(p->throttleMaxPct, 0.0f, 100.0f);
    if (p->throttleMaxPct < p->throttleMinPct)
    {
        float t = p->throttleMinPct;
        p->throttleMinPct = p->throttleMaxPct;
        p->throttleMaxPct = t;
    }
    p->baseThrottlePct = clampf(p->baseThrottlePct, p->throttleMinPct, p->throttleMaxPct);

    /* 角度环：限幅非负且有上限 */
    sanitizePid(&p->pitchAngle);
    sanitizePid(&p->rollAngle);
    p->rateCmdLimitPitch = clampf(p->rateCmdLimitPitch, 0.0f, SAN_RATE_CMD_MAX);
    p->rateCmdLimitRoll = clampf(p->rateCmdLimitRoll, 0.0f, SAN_RATE_CMD_MAX);

    /* 角速度环 */
    sanitizePid(&p->pitchRate);
    sanitizePid(&p->rollRate);
    sanitizePid(&p->yawRate);
    p->ctrlLimitPctPitch = clampf(p->ctrlLimitPctPitch, 0.0f, SAN_CTRL_PCT_MAX);
    p->ctrlLimitPctRoll = clampf(p->ctrlLimitPctRoll, 0.0f, SAN_CTRL_PCT_MAX);
    p->ctrlLimitPctYaw = clampf(p->ctrlLimitPctYaw, 0.0f, SAN_CTRL_PCT_MAX);
    p->pitchRateFF = clampf(p->pitchRateFF, -SAN_FF_ABS_MAX, SAN_FF_ABS_MAX);
    p->rollRateFF = clampf(p->rollRateFF, -SAN_FF_ABS_MAX, SAN_FF_ABS_MAX);

    /* IMU 角速度 LPF alpha ∈ (0,1] */
    p->gyroLpfAlpha = clampf(p->gyroLpfAlpha, 0.001f, 1.0f);

    /* 定高：距离范围 [0,上限] 且 min<max；目标落入范围；限幅有界；LPF alpha 合法。
     * min 钳到 [0, MAX-1] 保证 max=min+1 时仍不突破 SAN_ALT_DIST_MAX 硬上限。 */
    p->altDistMinMm = clampf(p->altDistMinMm, 0.0f, SAN_ALT_DIST_MAX - 1.0f);
    p->altDistMaxMm = clampf(p->altDistMaxMm, 0.0f, SAN_ALT_DIST_MAX);
    if (p->altDistMaxMm < p->altDistMinMm + 1.0f) p->altDistMaxMm = p->altDistMinMm + 1.0f;
    p->altTargetMm = clampf(p->altTargetMm, p->altDistMinMm, p->altDistMaxMm);
    p->altTimeoutMs = clampf(p->altTimeoutMs, 0.0f, SAN_ALT_TIMEOUT_MAX);
    p->altVelLpfAlpha = clampf(p->altVelLpfAlpha, 0.001f, 1.0f);
    sanitizePid(&p->altPos);
    sanitizePid(&p->altVel);
    p->altVelFF = clampf(p->altVelFF, -SAN_FF_ABS_MAX, SAN_FF_ABS_MAX); /* 定高速度前馈系数有界，与姿态/运动前馈一致 */
    p->altOffsetLimitPct = clampf(p->altOffsetLimitPct, 0.0f, SAN_ALT_OFFSET_MAX);
    p->altVelCmdLimit = clampf(p->altVelCmdLimit, 0.0f, SAN_ALT_VELCMD_MAX);
    p->altTofMaxSpeedMmS = clampf(p->altTofMaxSpeedMmS, SAN_ALT_TOF_MAXSPEED_MIN, SAN_ALT_TOF_MAXSPEED_MAX);

    /* 姿态保护：先钳绝对范围（防放空到翻倒角），min 取负侧、max 取正侧；再纠反转。
     * Min 钳到 [-ABS_MAX, 0]，Max 钳到 [0, ABS_MAX]，保证窗口不超过 ±91°。 */
    p->postureSafePitchMinRad = clampf(p->postureSafePitchMinRad, -SAN_POSTURE_ABS_MAX, 0.0f);
    p->postureSafePitchMaxRad = clampf(p->postureSafePitchMaxRad, 0.0f, SAN_POSTURE_ABS_MAX);
    p->postureSafeRollMinRad = clampf(p->postureSafeRollMinRad, -SAN_POSTURE_ABS_MAX, 0.0f);
    p->postureSafeRollMaxRad = clampf(p->postureSafeRollMaxRad, 0.0f, SAN_POSTURE_ABS_MAX);
    if (p->postureSafeGyroMaxRadS < 0.0f) p->postureSafeGyroMaxRadS = -p->postureSafeGyroMaxRadS;
    p->postureSafeGyroMaxRadS = clampf(p->postureSafeGyroMaxRadS, 0.0f, SAN_POSTURE_GYRO_MAX);

    /* 定点串级（位置外环 + 速度内环 + 姿态补偿）/ 偏航角度环 */
    sanitizePid(&p->posX);
    sanitizePid(&p->posY);
    sanitizePid(&p->posVelX);
    sanitizePid(&p->posVelY);
    /* 四环强制位置式：integralMax==0 会令 pidInit 选增量式，违反定点"位置式"硬约束 */
    if (p->posX.integralMax < SAN_POS_INTEGRAL_MIN) p->posX.integralMax = SAN_POS_INTEGRAL_MIN;
    if (p->posY.integralMax < SAN_POS_INTEGRAL_MIN) p->posY.integralMax = SAN_POS_INTEGRAL_MIN;
    if (p->posVelX.integralMax < SAN_POS_INTEGRAL_MIN) p->posVelX.integralMax = SAN_POS_INTEGRAL_MIN;
    if (p->posVelY.integralMax < SAN_POS_INTEGRAL_MIN) p->posVelY.integralMax = SAN_POS_INTEGRAL_MIN;
    p->posVelCmdLimit = clampf(p->posVelCmdLimit, SAN_POS_VEL_CMD_MIN, SAN_POS_VEL_CMD_MAX);
    p->posAngleLimitRad = clampf(p->posAngleLimitRad, 0.0f, SAN_POS_ANGLE_MAX);
    p->posAttCompXGainPxPerRad = clampf(p->posAttCompXGainPxPerRad, -SAN_POS_ATT_COMP_MAX, SAN_POS_ATT_COMP_MAX);
    p->posAttCompYGainPxPerRad = clampf(p->posAttCompYGainPxPerRad, -SAN_POS_ATT_COMP_MAX, SAN_POS_ATT_COMP_MAX);
    sanitizePid(&p->yawAngle);
    if (p->yawRateCmdLimit < 0.0f) p->yawRateCmdLimit = 0.0f;
    p->yawRateCmdLimit = clampf(p->yawRateCmdLimit, 0.0f, SAN_RATE_CMD_MAX);

    /* 运动前馈系数有界 */
    p->motionVelFfVxToFwd = clampf(p->motionVelFfVxToFwd, -SAN_FF_ABS_MAX, SAN_FF_ABS_MAX);
    p->motionVelFfVyToRight = clampf(p->motionVelFfVyToRight, 0.0f, SAN_FF_ABS_MAX); /* v17: 正幅值，符号由 config 宏固定 */
    p->motionFfVxToPitch = clampf(p->motionFfVxToPitch, -SAN_FF_ABS_MAX, SAN_FF_ABS_MAX);
    p->motionFfVyToRoll = clampf(p->motionFfVyToRoll, -SAN_FF_ABS_MAX, SAN_FF_ABS_MAX);
    p->motionFfWzToYaw = clampf(p->motionFfWzToYaw, -SAN_FF_ABS_MAX, SAN_FF_ABS_MAX);
    p->motionFfVxDiffLimitMps2 = clampf(p->motionFfVxDiffLimitMps2, 0.0f, SAN_MOTION_DIFF_LIMIT_MAX);
    p->motionFfVyDiffLimitMps2 = clampf(p->motionFfVyDiffLimitMps2, 0.0f, SAN_MOTION_DIFF_LIMIT_MAX);
    p->motionFfVxDiffLpfAlpha = clampf(p->motionFfVxDiffLpfAlpha, FLIGHT_LPF_ALPHA_MIN, FLIGHT_LPF_ALPHA_MAX);
    p->motionFfVyDiffLpfAlpha = clampf(p->motionFfVyDiffLpfAlpha, FLIGHT_LPF_ALPHA_MIN, FLIGHT_LPF_ALPHA_MAX);
    p->motionYawOrbitOffsetFwdM = clampf(p->motionYawOrbitOffsetFwdM,
        -SAN_MOTION_ORBIT_OFFSET_MAX, SAN_MOTION_ORBIT_OFFSET_MAX);
    p->motionYawOrbitOffsetRightM = clampf(p->motionYawOrbitOffsetRightM,
        -SAN_MOTION_ORBIT_OFFSET_MAX, SAN_MOTION_ORBIT_OFFSET_MAX);

    /* 末尾再次硬钳：min=max+1 等边界修正可能微越界，最后强制回到硬上限内 */
    p->altDistMaxMm = clampf(p->altDistMaxMm, 0.0f, SAN_ALT_DIST_MAX);
    p->altTargetMm = clampf(p->altTargetMm, p->altDistMinMm, p->altDistMaxMm);
}

void flightParamsSetInitial(const flightParamsStruct* initial)
{
    flightParamsStruct next;
    if (initial == NULL) return;
    memcpy(&next, initial, sizeof(next));
    flightParamsSanitize(&next);
    memcpy(&activeParams, &next, sizeof(activeParams));
    activeRevision = 1u;
}

uint8_t flightParamsCommit(const flightParamsStruct* candidate)
{
    flightParamsStruct next;
    if (candidate == NULL) return 0u;
    memcpy(&next, candidate, sizeof(next));
    flightParamsSanitize(&next);
    memcpy(&activeParams, &next, sizeof(activeParams));
    activeRevision++;
    if (activeRevision == 0u) activeRevision = 1u;
    return 1u;
}

void flightParamsGetActive(flightParamsStruct* out)
{
    if (out == NULL) return;
    memcpy(out, &activeParams, sizeof(*out));
}
