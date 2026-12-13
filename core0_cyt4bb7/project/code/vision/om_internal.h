/*
 * om_internal.h - openMorph 内部共享头文件 (不对外暴露)
 *
 * 提供各子模块共用的宏定义、标准库包含及共享BFS基础设施声明。
 * 外部用户代码只需包含 openMorph.h。
 */
#ifndef OM_INTERNAL_H
#define OM_INTERNAL_H

// ============================================================================
//  公共接口 + 基础设施
// ============================================================================

#include "openMorph.h"        // 公共类型定义与 API 声明
#include "openMorph_config.h" // 可移植尺寸/数量配置 (移植时只改此文件)
#include "commonDef.h"        // u8Image, BLACK, WHITE, cReverse, range 等

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ============================================================================
//  共享宏定义
// ============================================================================

#define UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE (OM_BUFFER_SIZE)

// ============================================================================
//  共享 BFS 基础设施 (om_contour.c 定义, om_beacon.c 使用)
// ============================================================================

extern uint32_t  inContourMap[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];
extern uint16_t  contourGeneration;
extern const int8_t contourDx[8];
extern const int8_t contourDy[8];
extern uint32_t  contourQueue[UNIFORMLY_PRE_ALLOCATED_BUFFER_SIZE];

#endif  // OM_INTERNAL_H
