#ifndef BEACON_TRACK_H
#define BEACON_TRACK_H

#include <stdint.h>

#include "openMorph.h"  /* BEACON_DETECTOR_STRUCT / BEACON_DATA_STRUCT / OM_MAX_OBJECTS */

#define BEACON_CONFIRMED_FLAG_FRESH       (0x01u)
#define BEACON_CONFIRMED_FLAG_COAST       (0x02u)
#define BEACON_CONFIRMED_FLAG_EDGE_GRACE  (0x04u)
#define BEACON_CONFIRMED_FLAG_BORDER_REJECTED (0x08u)

/*
 * beaconTrack - 信标时间一致性跟踪（抗光关键层）
 *
 * 单帧检测器（默认 Legacy Canny / 热切换 BinaryCC）可能出现瞬时反光误检(FP)与小目标漏检(FN)。本模块在其上叠加
 * 跨帧关联 + 位置/面积连续性门控 + 稳定性计数：连续 confirmHits 帧关联上才
 * 确认输出、连续 dropMisses 帧丢失才删除。瞬时反光跨帧不连续，过不了确认
 * 门控被滤掉。历史 Legacy Canny 仿真(run_beacon_tracking_test.py): 单帧 4 FP → 跟踪 0 FP。
 *
 * 信标恒亮不闪、可多帧延迟，故时间一致性是合理且有效的抗光手段。
 */

/* 跟踪参数默认值已移至 config/configBeaconTrack.h(VISION_TRACK_*_DEFAULT)。 */

/* 单条轨迹 */
typedef struct
{
    float cx;             /* 平滑后质心 X */
    float cy;             /* 平滑后质心 Y */
    float size;           /* 平滑后像素数 */
    float lastRawX;       /* 上次关联的原始检测 X */
    float lastRawY;       /* 上次关联的原始检测 Y */
    float lastRawSize;    /* 上次关联的原始检测面积 */
    float velX;           /* 原始检测速度(px/frame) */
    float velY;           /* 原始检测速度(px/frame) */
    float areaVel;        /* 原始检测面积速度(area pixels/frame) */
    uint32_t frameSeq;    /* 最近一次输出所属图像帧序号 */
    uint16_t trackId;     /* 轨迹 ID；0 保留为无效 */
    uint16_t hits;        /* 连续命中帧数 */
    uint16_t misses;      /* 连续丢失帧数 */
    uint8_t confirmed;    /* 1=已确认(连续命中达阈值) */
    uint8_t fresh;        /* 1=本帧关联到真实检测 */
    uint8_t velocityPrimed; /* 1=velX/velY 已由连续两次检测建立 */
    uint8_t areaVelocityPrimed; /* 1=areaVel 已由连续两次检测建立 */
    uint8_t borderEligible; /* 1=已通过发布边界施密特门 */
    uint8_t borderOutsideFrames; /* 连续越过 Exit 边界的输出判定帧数 */
    uint8_t edgePredictionSideMask; /* 上次 fresh 命中的 EdgeBand 边位掩码 */
    uint8_t published; /* 至少产生过一帧普通发布记录 */
    uint8_t active;       /* 1=槽位占用 */
} beaconTrackStruct;

/* 确认输出的信标质心(供决策/规划消费) */
typedef struct
{
    uint16_t centerX;
    uint16_t centerY;
    uint16_t size;
    uint16_t trackId;
    uint16_t predX;
    uint16_t predY;
    uint16_t predSize;
    uint16_t misses;
    uint8_t fresh;
    uint8_t flags;
    uint32_t frameSeq;
    float velX;           /* px/frame */
    float velY;           /* px/frame */
    float areaVel;        /* area pixels/frame */
} beaconConfirmedStruct;

typedef struct
{
    uint8_t left;
    uint8_t right;
    uint8_t top;
    uint8_t bottom;
} beaconTrackBorderMarginsStruct;

typedef struct
{
    beaconTrackBorderMarginsStruct enter;
    beaconTrackBorderMarginsStruct exit;
} beaconTrackBorderConfigStruct;

typedef struct
{
    uint8_t left;
    uint8_t right;
    uint8_t top;
    uint8_t bottom;
} beaconTrackEdgeBandsStruct;

typedef struct
{
    uint16_t holdMs;
    beaconTrackEdgeBandsStruct bands;
} beaconTrackEdgePredictionConfigStruct;

/* 跟踪器 */
typedef struct
{
    beaconTrackStruct tracks[OM_MAX_OBJECTS];
    beaconConfirmedStruct confirmed[OM_MAX_OBJECTS]; /* update 后的确认输出 */
    uint16_t confirmedCount;
    uint16_t nextTrackId;
    uint32_t frameSeq;
} beaconTrackerStruct;

/* 初始化(清空所有轨迹) */
void beaconTrackInit(beaconTrackerStruct* tracker);

/* 运行时设置跟踪参数(默认取 configBeaconTrack.h #define, 菜单可热重载)。
 * positionAlpha/sizeAlpha: 关联更新一阶低通系数(0<alpha<=1, 越小越平滑; 替代原硬编码 0.5)。
 * 仅 cm_7_1 前台 beaconTrackUpdate 读、同核前台写, 无 ISR 竞争。 */
void beaconTrackSetParams(float maxAssocDist, float sizeRatioMax,
                          uint16_t confirmHits, uint16_t dropMisses, uint16_t coastMisses,
                          float positionAlpha, float sizeAlpha,
                          float areaVelAlpha, float assocScoreMax,
                          float assocAreaWeight, float assocAreaVelWeight);

void beaconTrackSetBorderMargins(const beaconTrackBorderConfigStruct* margins);
void beaconTrackSetEdgePredictionConfig(
    const beaconTrackEdgePredictionConfigStruct* config);

/* 用本帧 om_beacon 检测结果更新跟踪器；更新后确认信标在 tracker->confirmed[0..confirmedCount-1] */
void beaconTrackUpdate(beaconTrackerStruct* tracker, const BEACON_DETECTOR_STRUCT* det);
void beaconTrackMarkPublished(beaconTrackerStruct* tracker, uint16_t trackId);

#endif  /* BEACON_TRACK_H */
