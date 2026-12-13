#ifndef _CONFIG_BEACON_TRACK_H_
#define _CONFIG_BEACON_TRACK_H_

/*
 * core1 cm_7_1 信标"跟踪层"调参中心：时间一致性跟踪（抗光关键层）。
 * 连续 confirmHits 帧关联才确认输出、连续 dropMisses 帧丢失才删除、coastMisses 帧内丢失仍滑行。
 * 关联更新用一阶低通平滑（位置/面积各一 alpha，越小越平滑）；新轨迹直贴测量值。
 * 轨迹内部用坐标速度(px/frame)与面积速度(area pixels/frame)预测下一帧关联残差；
 * 这些速度只作为轨迹事实，不负责 active target 选择。
 * 详见 vision/beaconTrack.c。默认值运行时菜单可调 + flash 持久化。
 *
 * 三层配置头拆分见 config/configBeaconDetect.h 顶注。
 */

#define VISION_TRACK_MAX_ASSOC_DIST_DEFAULT  (14.0f) /* 帧间质心最大关联距离(px) */
#define VISION_TRACK_SIZE_RATIO_MAX_DEFAULT  (3.0f)  /* 面积连续性: 检测面积/预测面积 比值上限 */
#define VISION_TRACK_CONFIRM_HITS_DEFAULT    (3u)    /* 连续命中确认帧数 */
#define VISION_TRACK_DROP_MISSES_DEFAULT     (4u)    /* 已确认轨迹连续丢失删除帧数 */
#define VISION_TRACK_COAST_MISSES_DEFAULT    (2u)    /* 已确认轨迹丢失时仍输出(滑行)帧数 */

/* 发布边界施密特门：0/0 表示该边关闭；非关闭边 Enter>=1 且 Exit<Enter。
 * Exit 需连续越界 hold 帧才撤销发布资格，滤掉边缘单帧检测抖动。
 * Core1因下视位姿默认关闭四边发布门与EdgeBand；Core3/Core4保留各自独立边界。 */
#define VISION_TRACK_BORDER_EXIT_HOLD_FRAMES_DEFAULT (2u)
#define VISION_TRACK_EDGE_PREDICTION_HOLD_MS_DEFAULT  (500u)
#define VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MIN      (0.0f)
#define VISION_TRACK_EDGE_PREDICTION_HOLD_MS_MAX      (10000.0f)
#define VISION_TRACK_EDGE_PREDICTION_HOLD_STEP_SHORT  (20.0f)
#define VISION_TRACK_EDGE_PREDICTION_HOLD_STEP_LONG   (100.0f)
#define VISION_TRACK_CAMERA_FRAME_PERIOD_MS           (20u)
#define VISION_TRACK_EDGE_BAND_C1_LEFT_DEFAULT        (0u)
#define VISION_TRACK_EDGE_BAND_C1_RIGHT_DEFAULT       (0u)
#define VISION_TRACK_EDGE_BAND_C1_TOP_DEFAULT         (0u)
#define VISION_TRACK_EDGE_BAND_C1_BOTTOM_DEFAULT      (0u)
#define VISION_TRACK_EDGE_BAND_C3_LEFT_DEFAULT        (0u)
#define VISION_TRACK_EDGE_BAND_C3_RIGHT_DEFAULT       (0u)
#define VISION_TRACK_EDGE_BAND_C3_TOP_DEFAULT         (0u)
#define VISION_TRACK_EDGE_BAND_C3_BOTTOM_DEFAULT      (0u)
#define VISION_TRACK_EDGE_BAND_C4_LEFT_DEFAULT        (0u)
#define VISION_TRACK_EDGE_BAND_C4_RIGHT_DEFAULT       (0u)
#define VISION_TRACK_EDGE_BAND_C4_TOP_DEFAULT         (0u)
#define VISION_TRACK_EDGE_BAND_C4_BOTTOM_DEFAULT      (0u)
#define VISION_TRACK_EDGE_BAND_PX_MIN                 (0.0f)
#define VISION_TRACK_EDGE_BAND_X_MAX                  (93.0f)
#define VISION_TRACK_EDGE_BAND_Y_MAX                  (59.0f)
#define VISION_TRACK_EDGE_BAND_STEP_SHORT             (1.0f)
#define VISION_TRACK_EDGE_BAND_STEP_LONG              (4.0f)
#define VISION_TRACK_EDGE_VERTICAL_ASSOC_SCALE        (2.0f)
#define VISION_TRACK_EDGE_ASSOC_PREDICT_FRAMES_MAX    (3.0f)
#define VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT      (0u)
#define VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT       (0u)
#define VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT     (0u)
#define VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT      (0u)
#define VISION_TRACK_BORDER_ENTER_TOP_DEFAULT       (0u)
#define VISION_TRACK_BORDER_EXIT_TOP_DEFAULT        (0u)
#define VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT    (0u)
#define VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT     (0u)
#define VISION_TRACK_CORE3_BORDER_ENTER_LEFT_DEFAULT   (0u)
#define VISION_TRACK_CORE3_BORDER_EXIT_LEFT_DEFAULT    (0u)
#define VISION_TRACK_CORE3_BORDER_ENTER_RIGHT_DEFAULT  (0u)
#define VISION_TRACK_CORE3_BORDER_EXIT_RIGHT_DEFAULT   (0u)
#define VISION_TRACK_CORE3_BORDER_ENTER_TOP_DEFAULT    (0u)
#define VISION_TRACK_CORE3_BORDER_EXIT_TOP_DEFAULT     (0u)
#define VISION_TRACK_CORE3_BORDER_ENTER_BOTTOM_DEFAULT (0u)
#define VISION_TRACK_CORE3_BORDER_EXIT_BOTTOM_DEFAULT  (0u)
#define VISION_TRACK_CORE4_BORDER_ENTER_LEFT_DEFAULT   (0u)
#define VISION_TRACK_CORE4_BORDER_EXIT_LEFT_DEFAULT    (0u)
#define VISION_TRACK_CORE4_BORDER_ENTER_RIGHT_DEFAULT  (0u)
#define VISION_TRACK_CORE4_BORDER_EXIT_RIGHT_DEFAULT   (0u)
#define VISION_TRACK_CORE4_BORDER_ENTER_TOP_DEFAULT    (0u)
#define VISION_TRACK_CORE4_BORDER_EXIT_TOP_DEFAULT     (0u)
#define VISION_TRACK_CORE4_BORDER_ENTER_BOTTOM_DEFAULT (0u)
#define VISION_TRACK_CORE4_BORDER_EXIT_BOTTOM_DEFAULT  (0u)
#define VISION_TRACK_BORDER_X_MAX               (93u)
#define VISION_TRACK_BORDER_Y_MAX               (59u)
#define VISION_TRACK_BORDER_STEP_SHORT        (1.0f)
#define VISION_TRACK_BORDER_STEP_LONG         (4.0f)

/* 关联平滑一阶低通 alpha（tr = alpha*measured + (1-alpha)*tr，越小越平滑、越抗抖）。
 * 位置/面积独立，默认 1.00（直贴测量值；原硬编码 0.5 IIR 现可调）。上板复标：移动信标 alpha 太小易掉关联。 */
#define VISION_TRACK_POSITION_ALPHA_DEFAULT  (1.00f)
#define VISION_TRACK_SIZE_ALPHA_DEFAULT      (1.00f)
#define VISION_TRACK_ALPHA_MIN               (0.01f)
#define VISION_TRACK_ALPHA_MAX               (1.00f)
#define VISION_TRACK_ALPHA_STEP_SHORT        (0.05f)
#define VISION_TRACK_ALPHA_STEP_LONG         (0.20f)

/* 轨迹速度预测（单位 px/frame，仅用于下一帧关联与事实输出；不进入控制 ABI）。 */
#define VISION_TRACK_VELOCITY_ALPHA_DEFAULT      (0.35f)
#define VISION_TRACK_VELOCITY_MAX_FACTOR_DEFAULT (1.50f)
#define VISION_TRACK_PREDICT_FRAMES_DEFAULT      (1.0f)

/* 面积趋势辅助关联。areaVel 单位为 area pixels/frame。
 * 高影响权重/阈值进入 visionParams 菜单 + flash，归一化与 cap 仍为编译期安全约束。
 * trackSizeRatioMax 仍是持久化参数，语义保持“面积连续性比值上限”，本轮只把比较基准改为预测面积。 */
#define VISION_TRACK_AREA_VEL_ALPHA_DEFAULT      (0.35f)
#define VISION_TRACK_AREA_NORM_MIN               (16.0f)
#define VISION_TRACK_ASSOC_SCORE_MAX_DEFAULT     (1.75f)
#define VISION_TRACK_ASSOC_AREA_WEIGHT_DEFAULT   (0.45f)
#define VISION_TRACK_ASSOC_AREA_VEL_WEIGHT_DEFAULT (0.35f)
#define VISION_TRACK_ASSOC_AREA_ERR_CAP          (3.0f)
#define VISION_TRACK_ASSOC_AREA_VEL_ERR_CAP      (3.0f)
#define VISION_TRACK_ASSOC_AREA_VEL_NORM         (0.35f)
#define VISION_TRACK_ASSOC_AREA_VEL_MIN_ABS      (8.0f)
#define VISION_TRACK_AREA_VEL_MAX_RATE           (1.0f)

/* 菜单编辑约束（confirm/drop/coast 帧数、关联距离、面积比）。 */
#define VISION_TRACK_ASSOC_DIST_MIN          (1.0f)
#define VISION_TRACK_ASSOC_DIST_MAX          (100.0f)
#define VISION_TRACK_SIZE_RATIO_MIN          (1.1f)
#define VISION_TRACK_SIZE_RATIO_MAX          (10.0f)
#define VISION_TRACK_FRAMES_MIN              (1.0f)
#define VISION_TRACK_FRAMES_MAX              (60.0f)
#define VISION_TRACK_ASSOC_DIST_STEP_SHORT   (0.5f)
#define VISION_TRACK_ASSOC_DIST_STEP_LONG    (2.0f)
#define VISION_TRACK_SIZE_RATIO_STEP_SHORT   (0.1f)
#define VISION_TRACK_SIZE_RATIO_STEP_LONG    (0.5f)
#define VISION_TRACK_FRAMES_STEP_SHORT       (1.0f)
#define VISION_TRACK_FRAMES_STEP_LONG        (2.0f)

/* 面积趋势菜单编辑约束。权重 0=关闭对应 score 项。 */
#define VISION_TRACK_ASSOC_SCORE_MAX_MIN     (0.10f)
#define VISION_TRACK_ASSOC_SCORE_MAX_MAX     (10.00f)
#define VISION_TRACK_ASSOC_SCORE_MAX_STEP_SHORT (0.05f)
#define VISION_TRACK_ASSOC_SCORE_MAX_STEP_LONG  (0.25f)
#define VISION_TRACK_ASSOC_WEIGHT_MIN        (0.00f)
#define VISION_TRACK_ASSOC_WEIGHT_MAX        (3.00f)
#define VISION_TRACK_ASSOC_WEIGHT_STEP_SHORT (0.05f)
#define VISION_TRACK_ASSOC_WEIGHT_STEP_LONG  (0.25f)

#endif /* _CONFIG_BEACON_TRACK_H_ */
