#include "image.h"

#include <math.h>
#include <string.h>

#include "cy_device_headers.h"
#include "zf_device_mt9v03x.h"
#include "zf_driver_timer.h"

#include "openMorph.h"
#include "om_binarycc.h"
#include "configVision.h"

#define IMAGE_TIMER_WRAP_US (536870912u) /* 32位 8MHz TCPWM 经 /8 后的微秒回绕周期 */
#define IMAGE_CAMERA_INT_VALID_MASK (1u << 31)
/* 相机 ISR 每帧整帧覆写 SDK 公共缓冲 mt9v03x_image；高帧率下其 memcpy 会与视觉管线、
 * LCD 刷屏并发，拷到半新半旧的撕裂帧。视觉与显示统一只读本地一致性快照。 */
static uint8_t imageFrameBuffer[MT9V03X_IMAGE_SIZE];
static u8Image mt9v03xOriImg = {imageFrameBuffer, MT9V03X_W, MT9V03X_H, MT9V03X_IMAGE_SIZE};

static uint8_t gaussianBlurImgBuffer[MT9V03X_IMAGE_SIZE];
static u8Image gaussianBlurImg = {gaussianBlurImgBuffer, MT9V03X_W, MT9V03X_H, MT9V03X_IMAGE_SIZE};

static uint8_t cannyEdgeImgBuffer[MT9V03X_IMAGE_SIZE];
static u8Image cannyEdgeImg = {cannyEdgeImgBuffer, MT9V03X_W, MT9V03X_H, MT9V03X_IMAGE_SIZE};

/* 当前生效的 Hu 模板与标定收紧的尺寸范围（标定成功后用实测值覆盖）。
 * Legacy 初值为几何模板；BinaryCC Hu模板源自历史 exposure=101、low=230/high=255 素材
 * 当前v35阈值默认见configVision.h（low=160/high=255）
 * 实机 PGM 亮核心域仿真模板。
 * 菜单调 Canny/曝光等触发的 imageApplyContourTuning 不得回退此模板，
 * 否则标定结果会被默认模板冲掉（P2 修复）。 */
static const float legacyDefaultHu[7] = {
    9.2866892706e-01f, 8.3634088034e-02f, 5.2070075699e-01f, 3.6007068223e-02f,
    -4.9303272544e-03f, -1.0413085262e-02f, 0.0000000000e+00f};
static const float binaryCcDefaultHu[7] = {
    3.316533319847e-01f, 4.568476825756e-02f, 1.961961823615e-02f, 2.277107169141e-03f,
    -5.942349246482e-06f, -3.229190620859e-04f, 9.155863456097e-06f};
typedef struct
{
    CONTOUR_DETECTOR_STRUCT detector;
    uint32_t frameSeq;
    CalibState calibState;
    uint16_t calibSize;
    uint8_t calibrationSavePending;
    float contourHuLost;
    uint8_t detectMode;
    float legacyActiveHu[7];
    float binaryCcActiveHu[7];
    uint16_t legacyActiveSizeMin;
    uint16_t legacyActiveSizeMax;
    uint16_t binaryCcActiveSizeMin;
    uint16_t binaryCcActiveSizeMax;
    uint8_t legacyCalibrated;
    uint8_t binaryCcCalibrated;
    BINARYCC_CONFIG_STRUCT binaryCcActiveConfig;
    uint32_t lastFrameTimestampUs;
    uint8_t frameTimestampPrimed;
} imageContextStruct;

static imageContextStruct imageContext = {
    .calibState = CALIB_WAITING,
    .contourHuLost = VISION_CONTOUR_HU_LOST_DEFAULT,
    .detectMode = VISION_DETECT_MODE_DEFAULT,
    .legacyActiveHu = {
        9.2866892706e-01f, 8.3634088034e-02f, 5.2070075699e-01f, 3.6007068223e-02f,
        -4.9303272544e-03f, -1.0413085262e-02f, 0.0000000000e+00f},
    .binaryCcActiveHu = {
        3.316533319847e-01f, 4.568476825756e-02f, 1.961961823615e-02f, 2.277107169141e-03f,
        -5.942349246482e-06f, -3.229190620859e-04f, 9.155863456097e-06f},
    .legacyActiveSizeMin = VISION_CONTOUR_SIZE_MIN_DEFAULT,
    .legacyActiveSizeMax = VISION_CONTOUR_SIZE_MAX_DEFAULT,
    .binaryCcActiveSizeMin = VISION_BINARYCC_AREA_MIN_DEFAULT,
    .binaryCcActiveSizeMax = VISION_BINARYCC_AREA_MAX_DEFAULT,
    .binaryCcActiveConfig = {
        VISION_BINARYCC_LOW_DEFAULT, VISION_BINARYCC_HIGH_DEFAULT,
        VISION_BINARYCC_AREA_MIN_DEFAULT, VISION_BINARYCC_AREA_MAX_DEFAULT,
        VISION_BINARYCC_BRIGHT_MIN_DEFAULT, VISION_BINARYCC_ECC_MAX_DEFAULT,
        VISION_BINARYCC_FILL_MIN_DEFAULT, VISION_BINARYCC_HU_MAX_DEFAULT,
        VISION_BINARYCC_ORI_BRIGHT_MIN_DEFAULT, VISION_BINARYCC_ORI_BORDER_MARGIN_DEFAULT,
        VISION_BINARYCC_ORI_CONF_MIN_DEFAULT, VISION_BINARYCC_ORI_HOLD_FRAMES_DEFAULT,
        VISION_TARGET_CENTER_X, VISION_TARGET_CENTER_Y}
};

#define chevronDetector       imageContext.detector
#define imageFrameSeq         imageContext.frameSeq
#define chevronCalibState     imageContext.calibState
#define chevronCalibSize      imageContext.calibSize
#define calibrationSavePending imageContext.calibrationSavePending
#define contourHuLost         imageContext.contourHuLost
#define imageDetectMode       imageContext.detectMode
#define legacyActiveHu        imageContext.legacyActiveHu
#define binaryCcActiveHu      imageContext.binaryCcActiveHu
#define legacyActiveSizeMin   imageContext.legacyActiveSizeMin
#define legacyActiveSizeMax   imageContext.legacyActiveSizeMax
#define binaryCcActiveSizeMin imageContext.binaryCcActiveSizeMin
#define binaryCcActiveSizeMax imageContext.binaryCcActiveSizeMax
#define legacyCalibrated      imageContext.legacyCalibrated
#define binaryCcCalibrated    imageContext.binaryCcCalibrated
#define binaryCcActiveConfig  imageContext.binaryCcActiveConfig
#define lastFrameTimestampUs  imageContext.lastFrameTimestampUs
#define frameTimestampPrimed  imageContext.frameTimestampPrimed

static volatile uint32_t* imageCameraSystemIntControl(void)
{
#if defined(CY_CORE_CM7_0) && (CY_CORE_CM7_0 != 0)
    return &CPUSS->unCM7_0_SYSTEM_INT_CTL[tcpwm_0_interrupts_59_IRQn].u32Register;
#else
    return &CPUSS->unCM7_1_SYSTEM_INT_CTL[tcpwm_0_interrupts_59_IRQn].u32Register;
#endif
}

static uint8_t imageNormalizeDetectMode(uint8_t mode)
{
    return (mode == VISION_DETECT_MODE_LEGACY_CANNY) ? VISION_DETECT_MODE_LEGACY_CANNY : VISION_DETECT_MODE_BINARYCC;
}

static void imageClampTemplateRange(uint16_t* sizeMin, uint16_t* sizeMax)
{
    if (*sizeMin < 1u) *sizeMin = 1u;
    else if (*sizeMin > 59999u) *sizeMin = 59999u;
    if (*sizeMax > 60000u) *sizeMax = 60000u;
    if (*sizeMax <= *sizeMin) *sizeMax = (uint16_t) (*sizeMin + 1u);
}

static void imageApplyLegacyTemplate(void)
{
    contourDetectSetSizeRange(legacyActiveSizeMin, legacyActiveSizeMax);
    contourDetectSetTemplate(legacyActiveHu, contourHuLost);
}

static void imageApplyBinaryTemplate(void)
{
    BINARYCC_CONFIG_STRUCT cfg = binaryCcActiveConfig;
    if (binaryCcCalibrated)
    {
        cfg.areaMin = binaryCcActiveSizeMin;
        cfg.areaMax = binaryCcActiveSizeMax;
    }
    binaryCcSetConfig(&cfg);
    binaryCcSetTemplate(binaryCcActiveHu, cfg.huMax);
}

static uint8_t imageTakeFrameSnapshot(float* sampleDtS)
{
    volatile uint32_t* intControl;
    uint32_t savedIntControl;

    if (!mt9v03x_finish_flag) return 0u;

    /* CPUIntIdx3还承载UART，只屏蔽MT9V03X的TCPWM59系统中断源。 */
    intControl = imageCameraSystemIntControl();
    savedIntControl = *intControl;
    *intControl = savedIntControl & ~IMAGE_CAMERA_INT_VALID_MASK;
    (void) *intControl;
    __DSB();
    if (mt9v03x_finish_flag != 0u)
    {
        mt9v03x_finish_flag = 0u;
        /* 相机物理旋转 180°：整帧线性反转 = 水平+垂直翻转 = 180° 旋转。
         * 在快照处统一矫正朝向，下游检测/显示/闭环极性全部无需改动。 */
        const uint8_t* src = mt9v03x_image[0];
        for (uint32_t i = 0u; i < MT9V03X_IMAGE_SIZE; i++)
        {
            imageFrameBuffer[i] = src[MT9V03X_IMAGE_SIZE - 1u - i];
        }
    }
    else
    {
        if ((savedIntControl & IMAGE_CAMERA_INT_VALID_MASK) != 0u)
        {
            *intControl = savedIntControl;
            (void) *intControl;
            __DSB();
        }
        return 0u;
    }
    if ((savedIntControl & IMAGE_CAMERA_INT_VALID_MASK) != 0u)
    {
        *intControl = savedIntControl;
        (void) *intControl;
        __DSB();
    }

    uint32_t nowUs = timer_get(TC_TIME2_CH0);
    if (!frameTimestampPrimed)
    {
        *sampleDtS = 0.0f;
        frameTimestampPrimed = 1u;
    }
    else
    {
        uint32_t elapsedUs = (nowUs >= lastFrameTimestampUs)
                                 ? (nowUs - lastFrameTimestampUs)
                                 : ((IMAGE_TIMER_WRAP_US - lastFrameTimestampUs) + nowUs);
        *sampleDtS = (float) elapsedUs * 0.000001f;
    }
    lastFrameTimestampUs = nowUs;
    return 1u;
}

void imageApplyContourTuning(uint16_t sizeMin, uint16_t sizeMax, float huLost, uint8_t brightnessMax)
{
    contourHuLost = huLost;
    /* 未标定时尺寸范围跟随菜单；已标定时保持标定收紧值（菜单不再覆盖尺寸） */
    if (!legacyCalibrated)
    {
        legacyActiveSizeMin = sizeMin;
        legacyActiveSizeMax = sizeMax;
    }
    contourDetectSetSizeRange(legacyActiveSizeMin, legacyActiveSizeMax);
    /* 始终用当前生效模板（默认或标定后），不回退硬编码默认 */
    contourDetectSetTemplate(legacyActiveHu, huLost);
    contourDetectSetBrightnessMax(brightnessMax);
}

void imageApplyBinaryCcTuning(const imageBinaryCcTuningStruct* config)
{
    BINARYCC_CONFIG_STRUCT next;
    if (config == 0) return;
    next.thresholdLow = config->thresholdLow;
    next.thresholdHigh = config->thresholdHigh;
    next.areaMin = config->areaMin;
    next.areaMax = config->areaMax;
    next.brightnessMin = config->brightnessMin;
    next.eccMax = config->eccMax;
    next.fillMin = config->fillMin;
    next.huMax = config->huMax;
    next.orientationBrightMin = config->orientationBrightMin;
    next.orientationBorderMargin = config->orientationBorderMargin;
    next.orientationConfidenceMin = config->orientationConfidenceMin;
    next.orientationHoldFrames = config->orientationHoldFrames;
    next.referenceCenterX = config->referenceCenterX;
    next.referenceCenterY = config->referenceCenterY;
    binaryCcActiveConfig = next;
    if (!binaryCcCalibrated)
    {
        binaryCcActiveSizeMin = config->areaMin;
        binaryCcActiveSizeMax = config->areaMax;
    }
    imageApplyBinaryTemplate();
}

void imageApplyCannyThresholds(uint16_t thresholdLow, uint16_t thresholdHigh)
{
    cannySetThreshold(thresholdLow, thresholdHigh);
}

void imageGetOrientationProtectDefaults(imageOrientationProtectTuningStruct* out)
{
    if (out == 0) return;
    out->jumpMax = OM_ORIENTATION_JUMP_MAX;
    out->recoverRad = OM_ORIENTATION_RECOVER_RAD;
    out->confirmFrames = OM_ORIENTATION_CONFIRM_FRAMES;
}

void imageApplyOrientationProtect(const imageOrientationProtectTuningStruct* config)
{
    if (config == 0) return;
    contourDetectSetOrientProtect(config->jumpMax, config->recoverRad, config->confirmFrames);
}

void imageSetDetectMode(uint8_t mode)
{
    imageDetectMode = imageNormalizeDetectMode(mode);
    if (imageDetectMode == VISION_DETECT_MODE_LEGACY_CANNY)
        imageApplyLegacyTemplate();
    else
        imageApplyBinaryTemplate();
}

uint8_t imageGetDetectMode(void)
{
    return imageDetectMode;
}

/* 标定/flash 恢复：写入实测 Hu 模板 + 收紧尺寸范围，并即时下发生效 */
void imageSetActiveTemplateForMode(uint8_t mode, const float hu[7], uint16_t sizeMin, uint16_t sizeMax)
{
    if (0 == hu) return;
    /* 入口钳位：防未来 blob 字段变更/手工刷写传入非法范围(min>=max 或 0)，
     * 与菜单侧 applyVisionLocal 同口径(min∈[1,59999], max∈[min+1,60000])。 */
    imageClampTemplateRange(&sizeMin, &sizeMax);
    if (imageNormalizeDetectMode(mode) == VISION_DETECT_MODE_LEGACY_CANNY)
    {
        for (uint8_t i = 0u; i < 7u; i++) legacyActiveHu[i] = hu[i];
        legacyActiveSizeMin = sizeMin;
        legacyActiveSizeMax = sizeMax;
        legacyCalibrated = 1u;
        if (imageDetectMode == VISION_DETECT_MODE_LEGACY_CANNY) imageApplyLegacyTemplate();
    }
    else
    {
        for (uint8_t i = 0u; i < 7u; i++) binaryCcActiveHu[i] = hu[i];
        binaryCcActiveSizeMin = sizeMin;
        binaryCcActiveSizeMax = sizeMax;
        binaryCcCalibrated = 1u;
        if (imageDetectMode == VISION_DETECT_MODE_BINARYCC) imageApplyBinaryTemplate();
    }
}

/* 供 flash 持久化读取当前模板（返回 1=已标定值，0=出厂默认） */
uint8_t imageGetActiveTemplateForMode(uint8_t mode, float huOut[7], uint16_t* sizeMinOut, uint16_t* sizeMaxOut)
{
    uint8_t legacy = (imageNormalizeDetectMode(mode) == VISION_DETECT_MODE_LEGACY_CANNY) ? 1u : 0u;
    if (huOut != 0)
    {
        for (uint8_t i = 0u; i < 7u; i++) huOut[i] = legacy ? legacyActiveHu[i] : binaryCcActiveHu[i];
    }
    if (sizeMinOut != 0) *sizeMinOut = legacy ? legacyActiveSizeMin : binaryCcActiveSizeMin;
    if (sizeMaxOut != 0) *sizeMaxOut = legacy ? legacyActiveSizeMax : binaryCcActiveSizeMax;
    return legacy ? legacyCalibrated : binaryCcCalibrated;
}

/* 清空恢复出厂默认：丢弃两套 RAM 标定模板，回退默认模板 + 默认尺寸范围，并即时下发生效。 */
void imageResetActiveTemplate(void)
{
    for (uint8_t i = 0u; i < 7u; i++)
    {
        legacyActiveHu[i] = legacyDefaultHu[i];
        binaryCcActiveHu[i] = binaryCcDefaultHu[i];
    }
    legacyActiveSizeMin = VISION_CONTOUR_SIZE_MIN_DEFAULT;
    legacyActiveSizeMax = VISION_CONTOUR_SIZE_MAX_DEFAULT;
    binaryCcActiveSizeMin = VISION_BINARYCC_AREA_MIN_DEFAULT;
    binaryCcActiveSizeMax = VISION_BINARYCC_AREA_MAX_DEFAULT;
    legacyCalibrated = 0u;
    binaryCcCalibrated = 0u;
    calibrationSavePending = 0u;
    imageApplyLegacyTemplate();
    imageApplyBinaryTemplate();
}

/* ---- 稳定性检测参数 ---- */
#define STABLE_WINDOW     15u   /* 连续稳定帧数 */
#define STABLE_POS_THRESH 3u    /* 坐标极差阈值（像素） */
#define STABLE_ANG_THRESH 0.15f /* 朝向角极差阈值（弧度 ≈ 8.6°） */

/* 环形缓冲区 */
static uint16_t stabBufX[STABLE_WINDOW];
static uint16_t stabBufY[STABLE_WINDOW];
static float stabBufAng[STABLE_WINDOW];
static uint8_t stabBufIdx = 0u;
static uint8_t stabBufFull = 0u;

/* 圆周角差（处理 -PI/PI 回绕） */
static inline float angleDiff(float a, float b)
{
    float d = a - b;
    if (d > PI) d -= 2.0f * PI;
    else if (d < -PI) d += 2.0f * PI;
    return fabsf(d);
}

/* 检查环形缓冲区内数据是否稳定 */
static uint8_t checkStability(void)
{
    uint16_t xMin = stabBufX[0], xMax = stabBufX[0];
    uint16_t yMin = stabBufY[0], yMax = stabBufY[0];
    for (uint8_t i = 1u; i < STABLE_WINDOW; i++)
    {
        if (stabBufX[i] < xMin) xMin = stabBufX[i];
        if (stabBufX[i] > xMax) xMax = stabBufX[i];
        if (stabBufY[i] < yMin) yMin = stabBufY[i];
        if (stabBufY[i] > yMax) yMax = stabBufY[i];
    }
    if ((xMax - xMin) > STABLE_POS_THRESH) return 0u;
    if ((yMax - yMin) > STABLE_POS_THRESH) return 0u;
    /* 角度用圆周角差：以第一个样本为参考，检查最大偏差 */
    float refAng = stabBufAng[0];
    for (uint8_t i = 1u; i < STABLE_WINDOW; i++)
    {
        if (angleDiff(stabBufAng[i], refAng) > STABLE_ANG_THRESH) return 0u;
    }
    return 1u;
}

uint8_t imageInit(void)
{
    uint8_t initState = mt9v03x_init();

    /* mt9v03x_init() 返回 0 表示成功，非零表示失败 */
    if (initState) return 0u;

    timer_init(TC_TIME2_CH0, TIMER_US);
    timer_start(TC_TIME2_CH0);
    lastFrameTimestampUs = 0u;
    frameTimestampPrimed = 0u;

    cannyInit(&mt9v03xOriImg, 0.75f, 0u, 0u, mt9v03xOriImg.xLen - 1u, mt9v03xOriImg.yLen - 1u,
        VISION_CANNY_LOW_DEFAULT, VISION_CANNY_HIGH_DEFAULT);

    /* ^ 轮廓检测：先 init 固定项（质心特征/ROI/视觉中心），再用默认调参喂可调项。
     * sizeMin/sizeMax/huLost/brightnessMax 走 imageApplyContourTuning，
     * 与菜单热重载共用同一入口，保证默认值与运行时调参一致。 */
    contourDetectInit(
        VISION_CONTOUR_SIZE_MIN_DEFAULT, VISION_CONTOUR_SIZE_MAX_DEFAULT, 255u,
        mt9v03xOriImg.xLen / 2u, mt9v03xOriImg.yLen / 2u,
        0u, 0u, VISION_CONTOUR_BRIGHTNESS_MAX_DEF);
    imageApplyContourTuning(
        VISION_CONTOUR_SIZE_MIN_DEFAULT, VISION_CONTOUR_SIZE_MAX_DEFAULT,
        VISION_CONTOUR_HU_LOST_DEFAULT, VISION_CONTOUR_BRIGHTNESS_MAX_DEF);
    binaryCcInit(&binaryCcActiveConfig);
    imageApplyBinaryTemplate();
    imageSetDetectMode(VISION_DETECT_MODE_DEFAULT);

    return 1u;
}

uint8_t imageGetFrameView(imageFrameKindEnum kind, imageFrameViewStruct* out)
{
    const u8Image* selected;
    if (out == 0) return 0u;
    out->frameSeq = imageFrameSeq;
    switch (kind)
    {
        case IMAGE_FRAME_ORIGINAL:
            selected = &mt9v03xOriImg;
            break;
        case IMAGE_FRAME_DETECT_PREVIEW:
        case IMAGE_FRAME_CANNY:
            selected = &cannyEdgeImg;
            break;
        default:
            out->pixels = 0;
            out->width = 0u;
            out->height = 0u;
            return 0u;
    }
    out->pixels = selected->ptr;
    out->width = selected->xLen;
    out->height = selected->yLen;
    return (out->pixels != 0) ? 1u : 0u;
}

void imageGetObservationSnapshot(imageObservationSnapshotStruct* out)
{
    uint8_t selectedIndex;
    if (out == 0) return;

    selectedIndex = chevronDetector.selectedIndex;
    out->frameSeq = imageFrameSeq;
    out->trackingState = chevronDetector.trackingState;
    out->contourCount = chevronDetector.contourCount;
    out->selectedIndex = selectedIndex;
    out->targetLost = chevronDetector.targetLost;
    out->valid = (chevronDetector.trackingState == OM_TRACK_LOCKED &&
        chevronDetector.contourCount > 0u && selectedIndex < chevronDetector.contourCount &&
        !chevronDetector.targetLost) ? 1u : 0u;
    out->orientBaselineValid = chevronDetector.orientBaselineValid;
    out->orientProtectState = chevronDetector.orientProtectState;
    out->orientationFresh = (uint8_t) (
        (chevronDetector.orientBaselineValid != 0u) &&
        (chevronDetector.orientRejectFrameCount == 0u));
    if ((chevronDetector.contourCount > 0u) &&
        (selectedIndex < chevronDetector.contourCount))
    {
        out->selectedCenterX = chevronDetector.contourData[selectedIndex].centerX;
        out->selectedCenterY = chevronDetector.contourData[selectedIndex].centerY;
        out->selectedSize = chevronDetector.contourData[selectedIndex].contourSize;
        out->selectedHuDistance = chevronDetector.contourData[selectedIndex].huDistance;
    }
    else
    {
        out->selectedCenterX = 0u;
        out->selectedCenterY = 0u;
        out->selectedSize = 0u;
        out->selectedHuDistance = 0.0f;
    }
    out->lostFrameCount = chevronDetector.lostFrameCount;
    out->lockFrameCount = chevronDetector.lockFrameCount;
    out->orientSpikeFrameCount = chevronDetector.orientSpikeFrameCount;
    out->filteredCenterX = chevronDetector.centerXFilter.filteredValue;
    out->filteredCenterY = chevronDetector.centerYFilter.filteredValue;
    out->velocityX = chevronDetector.velocityXFilter.filteredValue;
    out->velocityY = chevronDetector.velocityYFilter.filteredValue;
    out->orientation = chevronDetector.orientation;
    out->orientationConfidence = chevronDetector.orientationConfidence;
}

uint8_t imageProcess(void)
{
    float sampleDtS;
    if (!imageTakeFrameSnapshot(&sampleDtS)) return 0u;
    imageFrameSeq++;

    if (imageDetectMode == VISION_DETECT_MODE_LEGACY_CANNY)
    {
        cannyEdgeDetection(&mt9v03xOriImg, &gaussianBlurImg, &cannyEdgeImg);
        contourDetect(&cannyEdgeImg, &mt9v03xOriImg, sampleDtS, &chevronDetector);
    }
    else
    {
        binaryCcDetect(&mt9v03xOriImg, &cannyEdgeImg, sampleDtS, &chevronDetector);
    }

    /* 标定状态机：等待稳定后提取实测 Hu 矩 */
    if (chevronCalibState == CALIB_DETECTING)
    {
        if (chevronDetector.contourCount > 0 && !chevronDetector.targetLost)
        {
            uint8_t si = chevronDetector.selectedIndex;
            stabBufX[stabBufIdx] = chevronDetector.contourData[si].centerX;
            stabBufY[stabBufIdx] = chevronDetector.contourData[si].centerY;
            stabBufAng[stabBufIdx] = chevronDetector.orientation;
            stabBufIdx++;
            if (stabBufIdx >= STABLE_WINDOW)
            {
                stabBufIdx = 0u;
                stabBufFull = 1u;
            }

            if (stabBufFull && checkStability())
            {
                float calibHu[7];
                uint8_t extracted = (imageDetectMode == VISION_DETECT_MODE_LEGACY_CANNY)
                                        ? contourExtractHuMoments(&chevronDetector, si, calibHu)
                                        : binaryCcExtractHuMoments(&chevronDetector, si, calibHu);
                if (extracted)
                {
                    /* 记录像素数并收紧尺寸范围 (允许 50%~200%) */
                    chevronCalibSize = chevronDetector.contourData[si].contourSize;
                    uint16_t sMin = (chevronCalibSize > 4u) ? (chevronCalibSize / 2u) : 2u;
                    uint16_t sMax = chevronCalibSize * 2u;
                    /* 写入生效模板：标定 Hu + 收紧尺寸，后续菜单热重载不再覆盖。
                     * HuLost 沿用当前菜单设定，供 flash 持久化读取。 */
                    imageSetActiveTemplateForMode(imageDetectMode, calibHu, sMin, sMax);

                    chevronCalibState = CALIB_DONE;
                    calibrationSavePending = 1u;
                }
            }
        }
        else
        {
            /* 目标丢失时重置稳定缓冲区 */
            stabBufIdx = 0u;
            stabBufFull = 0u;
        }
    }

    return 1u;
}

void imageCalibTrigger(void)
{
    stabBufIdx = 0u;
    stabBufFull = 0u;
    calibrationSavePending = 0u;
    chevronCalibState = CALIB_DETECTING;
}

uint8_t imageTakeCalibrationSaveRequest(void)
{
    uint8_t pending = calibrationSavePending;
    calibrationSavePending = 0u;
    return pending;
}
