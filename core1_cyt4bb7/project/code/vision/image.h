#ifndef IMAGE_H
#define IMAGE_H

#include <stdint.h>

#include "beaconTrack.h"

/*
 * core1 cm_7_1 信标视觉管线(精简版，对标 core0 image.c 的取帧机制，去 ^ 灯板/Hu/标定)。
 * 流程: mt9v03x 取帧(seqlock 快照 + 180° 矫正) → 当前 DetectMode 检测层 → 时间一致性跟踪。
 * 输出确认信标质心列表，供后续路径规划消费(本阶段仅暂存 RAM，不下发)。
 */

/* 信标检测 / DetectMode 参数默认值已集中到 config/configBeaconDetect.h、跟踪到 config/configBeaconTrack.h(VISION_* 宏)，
 * imageInit / visionParamsLoadDefaults / menuModel 从那里取默认值。 */

uint8_t imageInit(void);   /* 初始化相机 + 检测器 + 跟踪器; 返回 1=成功 0=失败 */
uint8_t imageProcess(void); /* 单帧: 取帧→当前 DetectMode 检测→跟踪; 返回 1=新帧处理 0=无新帧 */
void imageSetExposure(uint16_t exposure); /* 相机曝光 owner 入口，调用前须已 imageInit */
void imageSetDetectMode(uint8_t detectMode); /* 0=BinaryCC，1=Legacy Canny，立即切换检测路由 */
uint8_t imageGetDetectMode(void);

typedef enum
{
    IMAGE_FRAME_ORIGINAL = 0,
    IMAGE_FRAME_CANNY,
    IMAGE_FRAME_DETECT_PREVIEW
} imageFrameKindEnum;

typedef struct
{
    const uint8_t *pixels;
    uint16_t width;
    uint16_t height;
    uint32_t frameSeq;
    uint8_t valid;
} imageFrameViewStruct;

typedef struct
{
    beaconConfirmedStruct tracks[OM_MAX_OBJECTS];
    uint32_t frameSeq;
    uint16_t count;
    uint8_t valid;
    uint8_t detectMode;
} imageObservationSnapshotStruct;

/* view 只读，生命期到下一次 imageProcess()；snapshot 按值复制同帧轨迹事实。 */
uint8_t imageGetFrameView(imageFrameKindEnum kind, imageFrameViewStruct *out);
void imageGetObservationSnapshot(imageObservationSnapshotStruct *out);

#endif  /* IMAGE_H */
