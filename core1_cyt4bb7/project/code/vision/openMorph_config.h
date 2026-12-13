/*
 * openMorph_config.h - openMorph 库可移植配置头
 *
 * 移植到新工程时只需修改本文件即可适配不同图像分辨率与对象数量上限。
 * openMorph 内部其他源文件不应再出现关于尺寸的字面量。
 */
#ifndef OPENMORPH_CONFIG_H
#define OPENMORPH_CONFIG_H

// ============================================================================
//  图像最大尺寸 (静态缓冲区按此分配)
// ============================================================================
//  core1 实际相机 MT9V03X 为 188 x 120 = 22560 像素 (与 image.c 的 MT9V03X_IMAGE_SIZE 一致)。
//  必须与相机分辨率匹配: 若小于真实分辨率, om_canny/cannyInit 入口保护
//  ((xLen*yLen) > UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE) 会拒绝处理 → canny 图纯黑、信标失效。
//  注意: core0/core1 当前均为 188x120；openMorph_config.h 仍按各核相机独立维护。
//  像素索引以 uint16 存储 (om_beacon/om_canny), 故 W*H 须 <= 65535; 22560 在范围内。
//  本配置与具体相机驱动解耦，不引入 SDK 头依赖。
// ----------------------------------------------------------------------------
#define OM_IMAGE_MAX_WIDTH  (188u)
#define OM_IMAGE_MAX_HEIGHT (120u)
#define OM_BUFFER_SIZE      (OM_IMAGE_MAX_WIDTH * OM_IMAGE_MAX_HEIGHT)

// ============================================================================
//  对象检测数量上限 (轮廓 / 信标 / 连通域共用)
// ============================================================================
//  contourData[] / beaconData[] / sbea[] 等数组的成员数量。
//  超过此上限的候选对象会被忽略 (只保留前 N 个有效结果)。
// ----------------------------------------------------------------------------
#define OM_MAX_OBJECTS (101u)

// ============================================================================
//  Canny 流水线环形缓冲宽度
// ============================================================================
//  Canny 边缘检测内部 sobel 环形缓冲的列宽，必须 >= OM_IMAGE_MAX_WIDTH。
// ----------------------------------------------------------------------------
#define OM_CANNY_RING_WIDTH (256u)

// ============================================================================
//  轮廓跟踪状态机参数
// ============================================================================
#define OM_LOCK_THRESHOLD       (2u)      // 连续检测到帧数: SEARCHING → ACQUIRING
#define OM_LOCK_CONFIRM         (1u)      // 继续确认帧数: ACQUIRING → LOCKED
#define OM_LOST_THRESHOLD       (5u)      // 连续丢失帧数: LOCKED → LOST_HOLDING
#define OM_LOST_TIMEOUT         (30u)     // 超时帧数: LOST_HOLDING → SEARCHING
#define OM_RAY_BALANCE_CONFIDENCE_MIN (0.50f) // ^尖端几何定向最低置信度: 低于此值拒绝更新朝向, 目标位置仍有效
#define OM_ORIENTATION_MIN_SIZE (8u)      // 朝向可靠的最小像素数 (与 core0 openMorph 算法同源)
#define OM_ORIENTATION_ALPHA    (0.4f)    // 朝向低通滤波系数 (喂给 lowPassFilter, 越大越跟随/越小越平滑)
#define OM_POSITION_ALPHA       (1.0f)    // 质心位置不过滤
#define OM_VELOCITY_ALPHA       (0.1f)    // 原始质心差分速度低通滤波系数
#define OM_VELOCITY_DT_MIN_S    (0.001f)  // 有效图像样本间隔下限
#define OM_VELOCITY_DT_MAX_S    (0.200f)  // 超过此间隔只重建速度基线
#define OM_BORDER_MARGIN        (1u)      // 画幅边缘安全边距

// ============================================================================
//  朝向跳变保护默认值 (运行时可由菜单热重载, 逻辑同 ToF 定高跳变保护)
//   NORMAL  态: |Δθ| > JUMP_MAX 视为异常突跳, 拒绝该样本进 SUSPENDED
//   SUSPEND 态: |Δθ| < RECOVER_RAD 即时恢复; 介于二者间累计 CONFIRM_FRAMES 帧后
//               接受新朝向为基线; 持续 > JUMP_MAX 则计数清零继续沿用旧朝向
// ----------------------------------------------------------------------------
#define OM_ORIENTATION_JUMP_MAX       (0.785398f)  // PI/4, 朝向跳变阈值 (rad)
#define OM_ORIENTATION_RECOVER_RAD    (0.196349f)  // PI/16, 恢复窄带 (rad)
#define OM_ORIENTATION_CONFIRM_FRAMES (3u)         // 异常持续这么多帧后接受新朝向

#endif  // OPENMORPH_CONFIG_H
