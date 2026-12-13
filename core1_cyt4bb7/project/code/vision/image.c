#include "image.h"

#include <string.h>

#include "cy_device_headers.h"
#include "zf_device_mt9v03x.h"

#include "configBeaconDetect.h"
#include "openMorph.h"
#include "om_beaconcc.h"

#define IMAGE_CAMERA_INT_VALID_MASK (1u << 31)

/* 相机 ISR 每帧整帧覆写 SDK 公共缓冲 mt9v03x_image；视觉管线只读本地一致性快照，
 * 避免拷到半新半旧的撕裂帧。 */
typedef struct
{
    uint8_t frameBuffer[MT9V03X_IMAGE_SIZE];
    uint8_t detectMaskBuffer[MT9V03X_IMAGE_SIZE];
    uint8_t gaussianBlurBuffer[MT9V03X_IMAGE_SIZE];
    uint8_t cannyEdgeBuffer[MT9V03X_IMAGE_SIZE];
    u8Image original;
    u8Image detectMask;
    u8Image gaussianBlur;
    u8Image cannyEdge;
    BEACON_DETECTOR_STRUCT detector;
    beaconTrackerStruct tracker;
    uint32_t frameSeq;
    uint8_t detectMode;
    uint8_t frameValid;
} imageContextStruct;

static imageContextStruct imageContext = {
    .original = {imageContext.frameBuffer, MT9V03X_W, MT9V03X_H, MT9V03X_IMAGE_SIZE},
    .detectMask = {imageContext.detectMaskBuffer, MT9V03X_W, MT9V03X_H, MT9V03X_IMAGE_SIZE},
    .gaussianBlur = {imageContext.gaussianBlurBuffer, MT9V03X_W, MT9V03X_H, MT9V03X_IMAGE_SIZE},
    .cannyEdge = {imageContext.cannyEdgeBuffer, MT9V03X_W, MT9V03X_H, MT9V03X_IMAGE_SIZE},
    .detectMode = VISION_DETECT_MODE_DEFAULT
};

static volatile uint32_t* imageCameraSystemIntControl(void)
{
#if defined(CY_CORE_CM7_0) && (CY_CORE_CM7_0 != 0)
    return &CPUSS->unCM7_0_SYSTEM_INT_CTL[tcpwm_0_interrupts_59_IRQn].u32Register;
#else
    return &CPUSS->unCM7_1_SYSTEM_INT_CTL[tcpwm_0_interrupts_59_IRQn].u32Register;
#endif
}

static uint8_t imageTakeFrameSnapshot(void)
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
        const uint8_t* src = mt9v03x_image[0];
        for (uint32_t i = 0u; i < MT9V03X_IMAGE_SIZE; i++)
        {
            imageContext.frameBuffer[i] = src[MT9V03X_IMAGE_SIZE - 1u - i];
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
    return 1u;
}

void imageSetExposure(uint16_t exposure)
{
    if (exposure < VISION_EXPOSURE_MIN) exposure = VISION_EXPOSURE_MIN;
    else if (exposure > VISION_EXPOSURE_MAX) exposure = VISION_EXPOSURE_MAX;
    (void) mt9v03x_set_exposure_time(exposure);
}

void imageSetDetectMode(uint8_t detectMode)
{
    uint8_t nextMode = (detectMode == VISION_DETECT_MODE_LEGACY_CANNY)
        ? VISION_DETECT_MODE_LEGACY_CANNY : VISION_DETECT_MODE_BINARYCC;

    if (nextMode != imageContext.detectMode)
    {
        imageContext.detectMode = nextMode;
        /* 两检测链候选语义不同，禁止旧轨迹跨模式续接。仅前台参数 Apply 调用。 */
        beaconTrackInit(&imageContext.tracker);
    }
}

uint8_t imageGetDetectMode(void)
{
    return imageContext.detectMode;
}

uint8_t imageInit(void)
{
    static const float defaultBeaconHuTemplate[7] = {
        VISION_BEACON_HU_TEMPLATE_0,
        VISION_BEACON_HU_TEMPLATE_1,
        VISION_BEACON_HU_TEMPLATE_2,
        VISION_BEACON_HU_TEMPLATE_3,
        VISION_BEACON_HU_TEMPLATE_4,
        VISION_BEACON_HU_TEMPLATE_5,
        VISION_BEACON_HU_TEMPLATE_6
    };
    BEACONCC_CONFIG_STRUCT beaconCcConfig;
    uint8_t initState = mt9v03x_init();
    if (initState) return 0u; /* 0=成功，非零=失败 */

    imageContext.detectMode = VISION_DETECT_MODE_DEFAULT;
    imageContext.frameSeq = 0u;
    imageContext.frameValid = 0u;

    beaconCcConfig.thresholdLow = (uint8_t) VISION_CANNY_LOW_DEFAULT;
    beaconCcConfig.thresholdHigh = (uint8_t) VISION_CANNY_HIGH_DEFAULT;
    beaconCcConfig.areaMin = VISION_BEACON_SIZE_MIN_DEFAULT;
    beaconCcConfig.areaMax = VISION_BEACON_SIZE_MAX_DEFAULT;
    beaconCcConfig.brightnessMin = VISION_BEACON_BRIGHTNESS_MIN_DEFAULT;
    beaconCcConfig.eccMax = VISION_BEACON_ECC_MAX_DEFAULT;
    beaconCcConfig.fillMin = VISION_BEACON_FILL_MIN_DEFAULT;
    beaconCcConfig.huMax = VISION_BEACON_HU_MAX_DEFAULT;
    beaconCcConfig.huAreaMin = VISION_BEACON_HU_AREA_MIN_DEFAULT;
    beaconCcInit(&beaconCcConfig);
    beaconCcSetTemplate(defaultBeaconHuTemplate, VISION_BEACON_HU_MAX_DEFAULT);

    cannyInit(&imageContext.original, VISION_CANNY_SIGMA, 0u, 0u,
              imageContext.original.xLen - 1u, imageContext.original.yLen - 1u,
              VISION_LEGACY_CANNY_LOW_DEFAULT, VISION_LEGACY_CANNY_HIGH_DEFAULT);
    beaconDetectInit(VISION_BEACON_SIZE_MIN_DEFAULT, VISION_BEACON_SIZE_MAX_DEFAULT,
                     VISION_BEACON_ECC_MAX_DEFAULT, VISION_BEACON_BRIGHTNESS_MIN_DEFAULT,
                     VISION_BEACON_MAX_ENDPOINTS_DEFAULT);

    beaconTrackInit(&imageContext.tracker);

    return 1u;
}

uint8_t imageProcess(void)
{
    if (!imageTakeFrameSnapshot()) return 0u;

    if (imageContext.detectMode == VISION_DETECT_MODE_LEGACY_CANNY)
    {
        cannyEdgeDetection(&imageContext.original, &imageContext.gaussianBlur, &imageContext.cannyEdge);
        beaconDetect(&imageContext.cannyEdge, &imageContext.original, &imageContext.detector);
    }
    else
    {
        beaconCcDetect(&imageContext.original, &imageContext.detectMask, &imageContext.detector);
    }
    beaconTrackUpdate(&imageContext.tracker, &imageContext.detector);
    imageContext.frameSeq++;
    imageContext.frameValid = 1u;

    return 1u;
}

uint8_t imageGetFrameView(imageFrameKindEnum kind, imageFrameViewStruct *out)
{
    const u8Image *image;

    if (out == NULL) return 0u;
    if (kind == IMAGE_FRAME_ORIGINAL) image = &imageContext.original;
    else if (kind == IMAGE_FRAME_CANNY) image = &imageContext.cannyEdge;
    else if (kind == IMAGE_FRAME_DETECT_PREVIEW)
    {
        image = (imageContext.detectMode == VISION_DETECT_MODE_LEGACY_CANNY)
            ? &imageContext.cannyEdge : &imageContext.detectMask;
    }
    else
    {
        memset(out, 0, sizeof(*out));
        return 0u;
    }

    out->pixels = image->ptr;
    out->width = image->xLen;
    out->height = image->yLen;
    out->frameSeq = imageContext.frameSeq;
    out->valid = imageContext.frameValid;
    return out->valid;
}

void imageGetObservationSnapshot(imageObservationSnapshotStruct *out)
{
    uint16_t count;

    if (out == NULL) return;
    count = imageContext.tracker.confirmedCount;
    if (count > OM_MAX_OBJECTS) count = OM_MAX_OBJECTS;
    memset(out, 0, sizeof(*out));
    if (count != 0u)
    {
        uint16_t i;
        memcpy(out->tracks, imageContext.tracker.confirmed,
            (size_t) count * sizeof(out->tracks[0]));
        for (i = 0u; i < count; i++)
        {
            if ((out->tracks[i].flags &
                    BEACON_CONFIRMED_FLAG_BORDER_REJECTED) == 0u)
                beaconTrackMarkPublished(&imageContext.tracker,
                    out->tracks[i].trackId);
        }
    }
    out->frameSeq = imageContext.frameSeq;
    out->count = count;
    out->valid = imageContext.frameValid;
    out->detectMode = imageContext.detectMode;
}
