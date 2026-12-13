#ifndef _CONFIG_BEACON_PLANNING_H_
#define _CONFIG_BEACON_PLANNING_H_

/*
 * core1 cm_7_1 路径规划调参中心（beaconNavigator）。
 * 三层配置头拆分见 config/configBeaconDetect.h 顶注。
 *
 * 两类宏：
 *   A. 编译期节拍约束（不入 visionParams/flash，改动需重编）。
 *   B. 当前Navigator运行参数的默认值、范围和步长，经visionParams、菜单及Flash持久化。
 *
 * 2026-07 重构：删除输出一阶低通(planningOutLpfAlpha)与 LOST_COAST 衰减(COAST_MS/DECAY)；
 *   输出整形末级改跟踪微分器 TD(util/trackingDifferentiator)。极性 sign、派发总开关
 *   PLANNING_DISPATCH/SEARCH、派发超时 PLAN_TIMEOUT、SEARCH Wz/Timeout 由编译宏改为
 *   运行时 visionParams 字段（本文件仅留其默认值/范围）。
 */

/* ============================================================
 * A. 编译期静态项
 * ============================================================ */
/* 规划节拍 10ms（cm_7_1 PIT_CH2 分频）。 */
#define PLANNING_DT_S (0.01f)

/* ============================================================
 * B. 运行时默认值 / 范围 / 步长（visionParams 镜像 + 菜单 + flash）
 * ============================================================ */

/* 平移P与C3/C4 TRACK yaw P均输入车体系像素误差；KpWz单位为rad/s/px。 */
#define PLANNING_KP_VX_DEFAULT       (0.0370000266f)
#define PLANNING_KP_VY_DEFAULT       (0.0430000164f)
#define CORE3_PLANNING_KP_VX_DEFAULT (0.0200000014f)
#define CORE3_PLANNING_KP_VY_DEFAULT (0.0240000039f)
#define CORE3_PLANNING_KP_WZ_DEFAULT (0.025f)
#define PLANNING_KP_LINEAR_MIN (0.0f)
#define PLANNING_KP_LINEAR_MAX (5.000f)
#define PLANNING_KP_WZ_MIN     (0.0f)
#define PLANNING_KP_WZ_MAX     (5.000f)
#define PLANNING_KP_VX_STEP_SHORT (0.001f)
#define PLANNING_KP_VY_STEP_SHORT (0.001f)
#define PLANNING_KP_WZ_STEP_SHORT (0.001f)
#define PLANNING_KP_VX_STEP_LONG  (0.010f)
#define PLANNING_KP_VY_STEP_LONG  (0.010f)
#define PLANNING_KP_WZ_STEP_LONG  (0.010f)

/* 离散极性 sign（仅 -1/+1，上板逐轴标定；由 visionParams int8 承载，菜单 step 2 翻转）。 */
#define PLANNING_VX_SIGN_DEFAULT (1)
#define PLANNING_VY_SIGN_DEFAULT (-1)
#define PLANNING_WZ_SIGN_DEFAULT (-1)
#define PLANNING_SIGN_STEP       (2.0f)

/* 径向施密特死区默认值与菜单步长（像素半径）。 */
#define PLANNING_DEADZONE_ENTER_DEFAULT (1.0f)
#define PLANNING_DEADZONE_EXIT_DEFAULT  (0.0f)
#define PLANNING_DEADZONE_ENTER_MIN     (1.0f)
#define PLANNING_DEADZONE_ENTER_MAX     (60.0f)
#define PLANNING_DEADZONE_EXIT_MIN      (0.0f)
#define PLANNING_DEADZONE_GAP_MIN       (0.5f)
#define PLANNING_DEADZONE_STEP_SHORT    (0.5f)
#define PLANNING_DEADZONE_STEP_LONG     (2.0f)

/* Core0Pose 标定：flags 门控位置更新；方向置信度只门控 heading 更新。 */
/* 与Core0 BinaryCC OriConf默认门槛一致，避免Core1/Core3再次抬高朝向更新门。 */
#define PLANNING_CORE0_POSE_MIN_CONF_DEFAULT (0.05f)
#define PLANNING_CORE0_POSE_MIN_CONF_MIN     (0.0f)
#define PLANNING_CORE0_POSE_MIN_CONF_MAX     (1.0f)
#define PLANNING_CORE0_POSE_CONF_STEP_SHORT  (0.05f)
#define PLANNING_CORE0_POSE_CONF_STEP_LONG   (0.20f)
#define PLANNING_CORE0_POSE_OFFSET_X_DEFAULT (5.0f)
#define PLANNING_CORE0_POSE_OFFSET_Y_DEFAULT (-4.0f)
#define PLANNING_CORE0_POSE_OFFSET_X_MIN     (-188.0f)
#define PLANNING_CORE0_POSE_OFFSET_X_MAX     (188.0f)
#define PLANNING_CORE0_POSE_OFFSET_Y_MIN     (-120.0f)
#define PLANNING_CORE0_POSE_OFFSET_Y_MAX     (120.0f)
#define PLANNING_CORE0_POSE_OFFSET_STEP_SHORT (0.5f)
#define PLANNING_CORE0_POSE_OFFSET_STEP_LONG  (5.0f)
#define PLANNING_CORE0_POSE_HEADING_OFFSET_DEFAULT (0.0f)
#define PLANNING_CORE0_POSE_HEADING_OFFSET_MIN     (-3.1416f)
#define PLANNING_CORE0_POSE_HEADING_OFFSET_MAX     (3.1416f)
#define PLANNING_CORE0_POSE_HEADING_STEP_SHORT     (0.05f)
#define PLANNING_CORE0_POSE_HEADING_STEP_LONG      (0.20f)
#define PLANNING_CORE0_POSE_HEADING_SIGN_DEFAULT   (1)
#define PLANNING_CORE0_POSE_HOLD_MS_DEFAULT        (3000u)
#define PLANNING_CORE0_POSE_HOLD_MS_MIN            (0.0f)
#define PLANNING_CORE0_POSE_HOLD_MS_MAX            (10000.0f)
#define PLANNING_CORE0_POSE_HOLD_MS_STEP_SHORT     (100.0f)
#define PLANNING_CORE0_POSE_HOLD_MS_STEP_LONG      (500.0f)

/* 输出幅值限幅默认值与菜单步长；Core2仍在本端物理上限处独立fail-closed。 */
#define PLANNING_VX_MAX_DEFAULT (1.79999995f)
#define PLANNING_VY_MAX_DEFAULT (1.89999986f)
#define PLANNING_WZ_MAX_DEFAULT (7.80f)
#define PLANNING_VX_MIN_DEFAULT (7.4505806e-09f) /* 完赛整定绝对值，菜单调绝对值 */
#define PLANNING_VY_MIN_DEFAULT (7.4505806e-09f) /* 完赛整定绝对值，菜单调绝对值 */
#define PLANNING_WZ_MIN_DEFAULT (0.00f) /* 完赛整定绝对值，菜单调绝对值 */
#define PLANNING_V_LINEAR_LIMIT_MIN (0.0f)
#define PLANNING_V_LINEAR_LIMIT_MAX (15.00f)
#define PLANNING_WZ_LIMIT_MIN       (0.0f)
#define PLANNING_WZ_LIMIT_MAX       (70.00f)
#define PLANNING_V_LIMIT_STEP_SHORT (0.05f)
#define PLANNING_V_LIMIT_STEP_LONG  (0.20f)
#define PLANNING_WZ_LIMIT_STEP_SHORT (0.10f)
#define PLANNING_WZ_LIMIT_STEP_LONG  (0.50f)
#define PLANNING_V_MIN_STEP_SHORT   (0.01f)
#define PLANNING_V_MIN_STEP_LONG    (0.05f)
#define PLANNING_WZ_MIN_STEP_SHORT  (0.01f)
#define PLANNING_WZ_MIN_STEP_LONG   (0.05f)

/* 三轴输出斜率限制（每秒最大变化量）；0会永久冻结输出，因此运行时下界严格大于0。 */
#define PLANNING_VX_SLEW_DEFAULT    (30.0f)
#define PLANNING_VY_SLEW_DEFAULT    (30.0f)
#define PLANNING_WZ_SLEW_DEFAULT    (10.0f)
#define PLANNING_SLEW_MIN           (0.1f)
#define PLANNING_SLEW_MAX           (100.0f)
#define PLANNING_SLEW_STEP_SHORT    (0.5f)
#define PLANNING_SLEW_STEP_LONG     (5.0f)

/* 输出跟踪微分器 TD（末级平滑，替代原一阶低通）。h=节拍(PLANNING_DT_S)。
 * R 越大跟踪越快、N 为滤波因子；默认值按当前上板定点规划联调整定。
 * NaN/Inf 回默认再 clamp（见 visionParamsClamp）。三输出轴 R 独立、N 共享。 */
#define PLANNING_TD_RVX_DEFAULT (383.0f)
#define PLANNING_TD_RVY_DEFAULT (348.0f)
#define PLANNING_TD_RWZ_DEFAULT (170.0f)
#define PLANNING_TD_N_DEFAULT   (5.0f)
#define PLANNING_TD_VX_ENABLE_DEFAULT (0u)
#define PLANNING_TD_VY_ENABLE_DEFAULT (0u)
#define PLANNING_TD_WZ_ENABLE_DEFAULT (0u)
#define PLANNING_TD_R_MIN       (0.10f)
#define PLANNING_TD_R_MAX       (2000.0f)
#define PLANNING_TD_N_MIN       (1.0f)
#define PLANNING_TD_N_MAX       (500.0f)
#define PLANNING_TD_R_STEP_SHORT (0.5f)
#define PLANNING_TD_R_STEP_LONG  (5.0f)
#define PLANNING_TD_N_STEP_SHORT (0.5f)
#define PLANNING_TD_N_STEP_LONG  (2.0f)

/* 派发总开关 / SEARCH 旋转使能（运行时 uint8，归一化 0/1；默认与原编译宏一致=1）。
 * dispatchEnable：模式2 下发运动总门控（跨核经 planToLinkStruct 传给 cm_7_0 派发决策）。
 * searchEnable：SEARCH 态搜索输出使能（最高风险自主运动，可先关仅验 TRACK）。 */
#define PLANNING_DISPATCH_ENABLE_DEFAULT (1u)
#define PLANNING_SEARCH_ENABLE_DEFAULT   (1u)
#define PLANNING_ENABLE_STEP             (1.0f)

/* SEARCH yaw 目标角速度与搜索超时（ms）。timeout=0 表示不超时；最高风险自主运动参数。
 * yaw 方向由排除上个目标后的 fresh confirmed 信标半画幅多数决定，无统计时按 WzSign。 */
#define PLANNING_SEARCH_WZ_DEFAULT          (1.0f)
#define PLANNING_SEARCH_WZ_MIN              (0.0f)
#define PLANNING_SEARCH_WZ_MAX              (7.00f)
#define PLANNING_SEARCH_WZ_STEP_SHORT       (0.10f)
#define PLANNING_SEARCH_WZ_STEP_LONG        (0.50f)
#define PLANNING_SEARCH_TIMEOUT_MS_DEFAULT  (4000u)
#define PLANNING_SEARCH_TIMEOUT_MS_MIN      (0.0f)
#define PLANNING_SEARCH_TIMEOUT_MS_MAX      (30000.0f)
#define PLANNING_SEARCH_TIMEOUT_STEP_SHORT  (500.0f)
#define PLANNING_SEARCH_TIMEOUT_STEP_LONG   (2000.0f)

/* cm_7_0 派发新鲜度超时（ms）：规划 seq 超此时长未变即判失效，下发零速。运行时，跨核传 cm_7_0。 */
#define PLANNING_PLAN_TIMEOUT_MS_DEFAULT (100u)
#define PLANNING_PLAN_TIMEOUT_MS_MIN     (10.0f)
#define PLANNING_PLAN_TIMEOUT_MS_MAX     (1000.0f)
#define PLANNING_PLAN_TIMEOUT_STEP_SHORT (10.0f)
#define PLANNING_PLAN_TIMEOUT_STEP_LONG  (50.0f)

/* 模式2起飞完成后的one-shot运动门：先延时，再按开关原地等待或以物理+vx寻找首灯。 */
#define PLANNING_POST_TAKEOFF_DELAY_MS_DEFAULT (3000u)
#define PLANNING_POST_TAKEOFF_DELAY_MS_MIN     (0.0f)
#define PLANNING_POST_TAKEOFF_DELAY_MS_MAX     (10000.0f)
#define PLANNING_POST_TAKEOFF_DELAY_STEP_SHORT (100.0f)
#define PLANNING_POST_TAKEOFF_DELAY_STEP_LONG  (500.0f)
#define PLANNING_FIRST_BEACON_FORWARD_SPEED_DEFAULT (1.00f)
#define PLANNING_FIRST_BEACON_FORWARD_SPEED_MIN     (0.0f)
#define PLANNING_FIRST_BEACON_FORWARD_SPEED_STEP_SHORT (0.05f)
#define PLANNING_FIRST_BEACON_FORWARD_SPEED_STEP_LONG  (0.20f)
#define PLANNING_FIRST_BEACON_FORWARD_ENABLE_DEFAULT (0u)

#endif /* _CONFIG_BEACON_PLANNING_H_ */
