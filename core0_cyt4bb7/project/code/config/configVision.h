#ifndef _CONFIG_VISION_H_
#define _CONFIG_VISION_H_

/*
 * core0 cm_7_1 视觉调参中心（默认值由 menu.c 加载，运行时可改 + flash 持久化）
 *
 * 图像坐标系：MT9V03X 188×120 灰度，x∈[0,187]，y∈[0,119]。
 * 误差定义（写入共享内存供 cm_7_0 飞控位置环/偏航环消费）：
 *   visionErrX  = VISION_ERR_X_SIGN * (centerX - VISION_TARGET_CENTER_X)
 *   visionErrY  = VISION_ERR_Y_SIGN * (centerY - VISION_TARGET_CENTER_Y)
 *   visionYawErr= VISION_YAW_ERR_SIGN * wrapToPi(orientation - VISION_TARGET_ANGLE_RAD)
 *
 * 注意：底层轮廓跟踪/朝向滤波参数（OM_*）在 openMorph_config.h，本文件只放
 *       应用级可调项（目标中点、角度中点、极性、DetectMode 与检测阈值默认值）。
 *       屏显策略由菜单模块固定为飞行中持续刷新，无需编译期屏幕开关宏。
 */

/* ============================================================
 * 1. 图像目标中点（飞机要把 ^ 顶到此像素点正上方）
 *   默认值为当前上板整定中点。
 * ============================================================ */
#define VISION_TARGET_CENTER_X (80)   /* 0..187 */
#define VISION_TARGET_CENTER_Y (70)   /* 0..119 */

/* ============================================================
 * 2. 角度中点（^ 期望朝向参考角，rad）
 *   屏幕 y 向下，当前实车装配参考方向 = -PI/2
 *   yawErr = orientation - 本值
 * ============================================================ */
#define VISION_TARGET_ANGLE_RAD (-1.5707963f)   /* -PI/2 */

/* ============================================================
 * 3. 误差极性（首飞前上调试架标定，确保闭环负反馈）
 *   极性判据（屏幕上端=机体前、右端=机体右）：
 *     errX = SIGN·(cx-中点)，目标偏右(cx>中点) 须令飞机右飞才能顶回 → 位置环须输出右向速度目标(>0)；
 *       位置环 PID expected=0 → 目标速度 = -Kp·errX，故须 errX<0 ⇒ X_SIGN=-1。
 *     errY = SIGN·(cy-中点)，目标偏下(屏下=机体后) 须令飞机后飞 → 前向速度目标<0 = -Kp·errY 须<0
 *       ⇒ errY>0 时成立 ⇒ Y_SIGN=+1。
 * ============================================================ */
#define VISION_ERR_X_SIGN   (-1.0f) /* X(右向)：目标偏右须右飞，位置环负号要求 errX<0，故取 -1 */
#define VISION_ERR_Y_SIGN   (1.0f)  /* Y(前向)：目标偏后须后飞，+1 已满足闭环负反馈 */
#define VISION_YAW_ERR_SIGN (1.0f)

/* ============================================================
 * 4. 目标检测模式与阈值（菜单可调 + flash 持久化）
 * ============================================================ */
#define VISION_DETECT_MODE_BINARYCC     (0u)
#define VISION_DETECT_MODE_LEGACY_CANNY (1u)
#define VISION_DETECT_MODE_DEFAULT      VISION_DETECT_MODE_BINARYCC

#define VISION_CANNY_LOW_DEFAULT   (170u)
#define VISION_CANNY_HIGH_DEFAULT  (220u)
#define VISION_CANNY_THRESHOLD_MIN (5u)
#define VISION_CANNY_THRESHOLD_MAX (500u)
#define VISION_CANNY_THRESHOLD_GAP (5u)
#define VISION_CANNY_STEP_SHORT    (1)
#define VISION_CANNY_STEP_LONG     (10)

#define VISION_BINARYCC_LOW_DEFAULT        (210u)
#define VISION_BINARYCC_HIGH_DEFAULT       (255u)
#define VISION_BINARYCC_THRESHOLD_MIN      (0u)
#define VISION_BINARYCC_THRESHOLD_MAX      (255u)
#define VISION_BINARYCC_STEP_SHORT         (1)
#define VISION_BINARYCC_STEP_LONG          (10)
#define VISION_BINARYCC_AREA_MIN_DEFAULT   (15u)
#define VISION_BINARYCC_AREA_MAX_DEFAULT   (3000u)
#define VISION_BINARYCC_BRIGHT_MIN_DEFAULT (70u)
#define VISION_BINARYCC_ECC_MAX_DEFAULT    (5.0f)
#define VISION_BINARYCC_FILL_MIN_DEFAULT   (0.05f)
#define VISION_BINARYCC_HU_MAX_DEFAULT     (32.0f)
#define VISION_BINARYCC_ORI_BRIGHT_MIN_DEFAULT (100u)
#define VISION_BINARYCC_ORI_BORDER_MARGIN_DEFAULT (0u)
#define VISION_BINARYCC_ORI_CONF_MIN_DEFAULT (0.05f)
#define VISION_BINARYCC_ORI_HOLD_FRAMES_DEFAULT (5u)

/* ============================================================
 * 4.5 相机曝光（MT9V03X set_exposure_time 行单位，菜单可调 + flash 持久化）
 *   默认值随上板调参基线维护；同版本合法Flash仍优先，只有空白/损坏或恢复默认采用本值。
 * ============================================================ */
#define VISION_EXPOSURE_DEFAULT    (51u)
#define VISION_EXPOSURE_MIN        (1u)
#define VISION_EXPOSURE_MAX        (2000u)
#define VISION_EXPOSURE_STEP_SHORT (1.0f)
#define VISION_EXPOSURE_STEP_LONG  (10.0f)

/* ============================================================
 * 5. 外环误差施密特(滞回)死区：抑制目标近中心抖动（菜单可调 + flash 持久化）
 *   判据：质心到目标中点的合成半径 r=√(dx²+dy²)，与极性无关。
 *   双圆滞回（大圆直径 > 小圆直径，形成回差）：
 *     · 低状态(已到位/误差归零)：r 越过大圆(进入阈值) → 转高状态，误差正常输出；否则归零。
 *     · 高状态(跟踪中)：r 回到小圆(退出阈值)内 → 转低状态、误差归零；否则正常输出。
 *   初始低状态：刚锁定要求先明显偏离(越过大圆)才驱动平移，回到小圆内即判到位归零。
 *   边界以图像高 H 的百分比直径表示（半径 = 0.5 × pct/100 × H）。
 * ============================================================ */
#define VISION_DEADZONE_ENTER_PCT_DEFAULT (40.0f) /* 施密特大圆(进入,转高)直径占图像高% */
#define VISION_DEADZONE_EXIT_PCT_DEFAULT  (20.0f) /* 施密特小圆(退出,归零)直径占图像高%；须 < enter */

/* ============================================================
 * 6. 目标丢失冻结 + 外推定位（菜单可调 + flash 持久化）
 *   目标丢失后先冻结最后一次已发布 X/Y 输出误差，超过冻结时间再分类处理。
 *   若最后有效质心在 exitR 内，误差归零悬停；否则沿"目标中点 C → 最后有效质心 P"射线方向，
 *   取该射线与圆心 C、半径=直径/2 的圆的交点作为虚拟靶点，据此算误差驱动飞机朝最后视向平移去找回目标。
 *   方向有意义判据：|P-C| ≥ 施密特小圆退出半径 exitR；否则（中心附近丢失，方向是噪声）误差归零悬停。
 *   外推为虚拟靶点，仅用于算方向×半径的误差，不采样像素，故直径可超图像尺寸。
 *   丢失外推上限由 cm_7_0 的 TARGET_LOST_HOLD_MS(3s) 兜底：超时归零悬停。
 * ============================================================ */
#define VISION_LOST_FREEZE_MS_DEFAULT       (400.0f) /* 目标丢失后冻结最后输出误差的时间 ms */
#define VISION_LOST_EXTRAP_DIAMETER_PX_DEFAULT (148.0f) /* 外推圆直径 px（半径=直径/2，丢失期沿最后视向投影到此圆周）*/

#endif /* _CONFIG_VISION_H_ */
