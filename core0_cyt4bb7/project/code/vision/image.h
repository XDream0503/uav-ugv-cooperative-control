#ifndef IMAGE_H
#define IMAGE_H

#include <stdint.h>

/* 标定状态 */
typedef enum
{
    CALIB_WAITING,   /* 上电默认 / 标定完成后，等待按键触发 */
    CALIB_DETECTING, /* 用预设模板检测中，等待稳定 */
    CALIB_DONE       /* 标定完成，用实测模板继续检测 */
} CalibState;

typedef enum
{
    IMAGE_FRAME_ORIGINAL = 0,
    IMAGE_FRAME_DETECT_PREVIEW = 1,
    IMAGE_FRAME_CANNY = 2
} imageFrameKindEnum;

typedef struct
{
    const uint8_t* pixels;
    uint16_t width;
    uint16_t height;
    uint32_t frameSeq;
} imageFrameViewStruct;

typedef struct
{
    uint32_t frameSeq;
    uint8_t valid;
    uint8_t trackingState;
    uint8_t contourCount;
    uint8_t selectedIndex;
    uint8_t targetLost;
    uint8_t orientBaselineValid;
    uint8_t orientProtectState;
    uint8_t orientationFresh;
    uint16_t selectedCenterX;
    uint16_t selectedCenterY;
    uint16_t selectedSize;
    uint16_t lostFrameCount;
    uint16_t lockFrameCount;
    uint16_t orientSpikeFrameCount;
    float selectedHuDistance;
    float filteredCenterX;
    float filteredCenterY;
    float velocityX;
    float velocityY;
    float orientation;
    float orientationConfidence;
} imageObservationSnapshotStruct;

typedef struct
{
    uint8_t thresholdLow;
    uint8_t thresholdHigh;
    uint16_t areaMin;
    uint16_t areaMax;
    uint8_t brightnessMin;
    float eccMax;
    float fillMin;
    float huMax;
    uint8_t orientationBrightMin;
    uint8_t orientationBorderMargin;
    float orientationConfidenceMin;
    uint8_t orientationHoldFrames;
    uint16_t referenceCenterX;
    uint16_t referenceCenterY;
} imageBinaryCcTuningStruct;

typedef struct
{
    float jumpMax;
    float recoverRad;
    uint8_t confirmFrames;
} imageOrientationProtectTuningStruct;

/* 只读图像访问器（原始灰度图 / 检测预览图，均无识别标注）
 * DetectMode=BinaryCC 时检测预览为 binary mask；Legacy 时为 Canny 边缘图。 */
uint8_t imageGetFrameView(imageFrameKindEnum kind, imageFrameViewStruct* out);
void imageGetObservationSnapshot(imageObservationSnapshotStruct* out);

/* ^ 轮廓检测默认值（菜单从这里加载，运行时可改 + flash 持久化）
 *   sizeMin=15: 滤掉小杂散非闭合轮廓（保守值，原 30 过严）
 *   sizeMax=5000: 上限
 *   brightnessMax=255: 关闭质心亮度过滤（硬件未验证）
 *   huLost=15.0: 选中轮廓 Hu 距离超此值即 targetLost（保守值）
 */
#define VISION_CONTOUR_SIZE_MIN_DEFAULT   (15u)
#define VISION_CONTOUR_SIZE_MAX_DEFAULT   (5000u)
#define VISION_CONTOUR_BRIGHTNESS_MAX_DEF (255u)
#define VISION_CONTOUR_HU_LOST_DEFAULT    (15.0f)

uint8_t imageInit(void);
uint8_t imageProcess(void);
void imageCalibTrigger(void); /* 按键触发一次标定 */
/* 取走一次标定成功事件，供菜单前台自动持久化；上电 Flash 恢复不会产生事件。 */
uint8_t imageTakeCalibrationSaveRequest(void);

void imageSetDetectMode(uint8_t mode);
uint8_t imageGetDetectMode(void);

/* 轮廓检测调参热重载封装：^ Hu 模板由 image.c 私有持有，菜单只传可调标量。
 * 内部依次调 contourDetectSetSizeRange / SetTemplate / SetBrightnessMax。 */
void imageApplyContourTuning(uint16_t sizeMin, uint16_t sizeMax, float huLost, uint8_t brightnessMax);
void imageApplyBinaryCcTuning(const imageBinaryCcTuningStruct* config);
void imageApplyCannyThresholds(uint16_t thresholdLow, uint16_t thresholdHigh);
void imageGetOrientationProtectDefaults(imageOrientationProtectTuningStruct* out);
void imageApplyOrientationProtect(const imageOrientationProtectTuningStruct* config);

/* 标定/flash 恢复：写入当前 DetectMode 的实测 Hu 模板 + 收紧尺寸范围并即时生效。 */
void imageSetActiveTemplateForMode(uint8_t mode, const float hu[7], uint16_t sizeMin, uint16_t sizeMax);

/* 读当前 DetectMode 的 Hu 模板 + 尺寸范围（供 flash 持久化）。返回 1=标定值，0=出厂默认。 */
uint8_t imageGetActiveTemplateForMode(uint8_t mode, float huOut[7], uint16_t* sizeMinOut, uint16_t* sizeMaxOut);

/* 清空恢复出厂默认：丢弃 RAM 内两套已标定 Hu 模板，回退默认模板 + 默认尺寸并即时生效。 */
void imageResetActiveTemplate(void);

#endif  // IMAGE_H
