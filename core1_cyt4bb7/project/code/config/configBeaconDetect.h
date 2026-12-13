#ifndef _CONFIG_BEACON_DETECT_H_
#define _CONFIG_BEACON_DETECT_H_

/*
 * core1 cm_7_1 信标"检测层"调参中心：BinaryCC 与 Legacy Canny/om_beacon 热切换 + 相机曝光。
 * 默认值由 visionParamsLoadDefaults / menuLoadDefaults 加载，运行时菜单可改 + flash 持久化
 * （见 vision/visionParams.c + app/menuModel.c）。
 *
 * 三层配置头拆分（2026-07 重构，原 configVision.h 拆为 detect/track）：
 *   configBeaconDetect.h  — 本文件：DetectMode/BinaryCC/Legacy Canny/曝光/信标检测
 *   configBeaconTrack.h   — 时间一致性跟踪（关联/确认/丢弃/coast/位置·面积 alpha）
 *   configBeaconPlanning.h— 路径规划（中心/目标选择/增益/sign/限幅/Min/slew/施密特/TD/派发）
 * 底层 openMorph 缓冲尺寸（OM_*）在 vision/openMorph_config.h，不在此。
 *
 * 图像坐标系：core1 相机 MT9V03X 188×120 灰度。默认值调整后需重新实拍复核；
 * 菜单运行时可调并由 flash 持久化，换硬件或接线后同样必须复核。
 */

/* ============================================================
 * 1. DetectMode + 阈值 + 相机曝光（默认值 + 菜单编辑约束）
 *   规则为 low <= gray <= high；high=255 等价于关闭过曝拒绝。
 *   当前默认使用 Legacy Canny；BinaryCC 保留为菜单热切换回滚/对比。
 *   旧字段名 cannyLow/cannyHigh 仅为兼容 flash 前缀；当前语义为 BinaryCC low/high。
 * ============================================================ */
#define VISION_CANNY_SIGMA          (0.75f)  /* Legacy Canny 保留项；BinaryCC 不使用 */
#define VISION_DETECT_MODE_BINARYCC      (0u)
#define VISION_DETECT_MODE_LEGACY_CANNY  (1u)
#define VISION_DETECT_MODE_DEFAULT       VISION_DETECT_MODE_LEGACY_CANNY
#define VISION_BINARY_LOW_DEFAULT   (40u)
#define VISION_BINARY_HIGH_DEFAULT  (255u)
#define VISION_CANNY_LOW_DEFAULT    VISION_BINARY_LOW_DEFAULT
#define VISION_CANNY_HIGH_DEFAULT   VISION_BINARY_HIGH_DEFAULT
#define VISION_LEGACY_CANNY_LOW_DEFAULT  (150u)
#define VISION_LEGACY_CANNY_HIGH_DEFAULT (200u)
#define VISION_LEGACY_CANNY_THRESHOLD_MIN (5.0f)
#define VISION_LEGACY_CANNY_THRESHOLD_MAX (500.0f)
#define VISION_LEGACY_CANNY_THRESHOLD_GAP (5.0f)
#define VISION_CANNY_THRESHOLD_MIN  (5.0f)
#define VISION_CANNY_THRESHOLD_MAX  (255.0f)
#define VISION_CANNY_THRESHOLD_GAP  (0.0f)   /* BinaryCC 允许 low == high */
#define VISION_CANNY_STEP_SHORT     (1.0f)
#define VISION_CANNY_STEP_LONG      (10.0f)

/* 曝光（MT9V03X set_exposure_time 行单位）。MIN/MAX 为菜单编辑约束，上板实拍可微调；
 * 步长采用 SHORT=1/LONG=10，兼顾精调与快速跨区间整定。 */
#define VISION_EXPOSURE_DEFAULT     (300u)
#define VISION_EXPOSURE_MIN         (1u)
#define VISION_EXPOSURE_MAX         (2000u)
#define VISION_EXPOSURE_STEP_SHORT  (1.0f)
#define VISION_EXPOSURE_STEP_LONG   (10.0f)

/* ============================================================
 * 2. 信标检测默认值（两种 DetectMode 共用，菜单可调 + flash 持久化）
 *   默认按 Legacy Canny 路线保留宽面积门；面积下限覆盖远距离 1..3 像素信标。
 *   HuAreaMin 仅用于 BinaryCC，极小远点跳过形状拒绝，避免远距离信标被模板误杀。
 * ============================================================ */
#define VISION_BEACON_SIZE_MIN_DEFAULT       (1u)
#define VISION_BEACON_SIZE_MAX_DEFAULT       (5000u)
#define VISION_BEACON_ECC_MAX_DEFAULT        (8.0f)   /* 0=关闭；BinaryCC 连通域容许远距/斜视信标 */
#define VISION_BEACON_BRIGHTNESS_MIN_DEFAULT (40u)    /* mean brightness；low=40 时等价于不额外收窄 */
#define VISION_BEACON_MAX_ENDPOINTS_DEFAULT  (20u)    /* Legacy om_beacon 端点门；BinaryCC 不使用 */
#define VISION_BEACON_FILL_MIN_DEFAULT       (0.05f)  /* 0=关闭；默认只拦大 bbox 低填充干扰 */
#define VISION_BEACON_HU_MAX_DEFAULT         (60.0f)  /* 0=关闭；默认宽门，仅拦明显形状干扰 */
#define VISION_BEACON_HU_AREA_MIN_DEFAULT    (1u)
#define VISION_BEACON_HU_MAX_MIN             (0.0f)
#define VISION_BEACON_HU_MAX_MAX             (200.0f)
#define VISION_BEACON_HU_MAX_STEP_SHORT      (1.0f)
#define VISION_BEACON_HU_MAX_STEP_LONG       (10.0f)
#define VISION_BEACON_HU_AREA_MIN_MIN        (1.0f)
#define VISION_BEACON_HU_AREA_MIN_MAX        (100.0f)
#define VISION_BEACON_HU_AREA_MIN_STEP_SHORT (1.0f)
#define VISION_BEACON_HU_AREA_MIN_STEP_LONG  (5.0f)

/* PC 仿真临时 Hu 模板，七阶全量参与距离计算；后续可用更多负样本再收紧 HuMax。 */
#define VISION_BEACON_HU_TEMPLATE_0 (0.180488205803f)
#define VISION_BEACON_HU_TEMPLATE_1 (0.0079012345679f)
#define VISION_BEACON_HU_TEMPLATE_2 (0.000123277089059f)
#define VISION_BEACON_HU_TEMPLATE_3 (0.00000801787369286f)
#define VISION_BEACON_HU_TEMPLATE_4 (0.0f)
#define VISION_BEACON_HU_TEMPLATE_5 (0.0f)
#define VISION_BEACON_HU_TEMPLATE_6 (0.0f)

#endif /* _CONFIG_BEACON_DETECT_H_ */
