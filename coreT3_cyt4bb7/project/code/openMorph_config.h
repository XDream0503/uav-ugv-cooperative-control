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
//  当前默认 94 x 60 = 5640 像素 (与本工程实际相机分辨率匹配)
//  如需适配 188x120 / 320x240 等更高分辨率，按比例上调即可。
//  本配置与具体相机驱动解耦，不引入 SDK 头依赖。
// ----------------------------------------------------------------------------
#define OM_IMAGE_MAX_WIDTH   (94u)
#define OM_IMAGE_MAX_HEIGHT  (60u)
#define OM_BUFFER_SIZE       (OM_IMAGE_MAX_WIDTH * OM_IMAGE_MAX_HEIGHT)

// ============================================================================
//  对象检测数量上限 (轮廓 / 信标 / 连通域共用)
// ============================================================================
//  contourData[] / beaconData[] / sbea[] 等数组的成员数量。
//  超过此上限的候选对象会被忽略 (只保留前 N 个有效结果)。
// ----------------------------------------------------------------------------
#define OM_MAX_OBJECTS       (101u)

// ============================================================================
//  Canny 流水线环形缓冲宽度
// ============================================================================
//  Canny 边缘检测内部 sobel 环形缓冲的列宽，必须 >= OM_IMAGE_MAX_WIDTH。
// ----------------------------------------------------------------------------
#define OM_CANNY_RING_WIDTH  (256u)

// ============================================================================
//  轮廓跟踪状态机参数
// ============================================================================
#define OM_LOCK_THRESHOLD         (3u)   // 连续检测到帧数: SEARCHING → ACQUIRING
#define OM_LOCK_CONFIRM           (2u)   // 继续确认帧数: ACQUIRING → LOCKED
#define OM_LOST_THRESHOLD         (5u)   // 连续丢失帧数: LOCKED → LOST_HOLDING
#define OM_LOST_TIMEOUT           (30u)  // 超时帧数: LOST_HOLDING → SEARCHING
#define OM_ORIENTATION_JUMP_MAX   (0.785398f)  // PI/4, 帧间朝向跳变上限 (预留, 当前未启用硬跳变保护)
#define OM_ORIENTATION_CONFIRM_FRAMES (3u)     // 新朝向确认帧数
#define OM_M3_CONFIDENCE_MIN      (0.02f)      // 三阶矩尖端定向最低置信度: 低于此值仅按上帧对齐尖端180度, 不冻结主轴
#define OM_ORIENTATION_MIN_SIZE   (8u)         // 朝向可靠的最小像素数 (94×60 下按面积比例从 188×120 的 30 下调)
#define OM_ORIENTATION_ALPHA      (0.4f)       // 朝向低通滤波系数 (喂给 lowPassFilter, 越大越跟随/越小越平滑)
#define OM_POSITION_ALPHA         (0.5f)       // 位置低通滤波系数 (喂给 lowPassFilter, 越大越跟随/越小越平滑)
#define OM_BORDER_MARGIN          (1u)         // 画幅边缘安全边距

#endif  // OPENMORPH_CONFIG_H