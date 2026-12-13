#include "menu.h"
#include "menuInternal.h"

#include <string.h>

#include "zf_device_mt9v03x.h"

#include "boardConfig.h" /* GLOBAL_PARAM_PERSIST_ENABLE 编译期开关 */
#include "commonDef.h"   /* clampf / wrapToPi / PI */
#include "configFlightControlDefaults.h"
#include "configVision.h"
#include "image.h"
#include "coreDataTransfer.h"
#include "flightParams.h"

/*
 * menuModel.c — 参数模型层：默认值加载、本地视觉热重载、向 cm_7_0 下发飞控参数/指令、
 *   分页菜单页表构建；Flash 布局/迁移/读写由 menuPersistence.c 负责。
 *   不触屏、不读按键；状态机/渲染/按键见 menu.c / menuRender.c / menuInput.c。
 */


/* 下发缓存（非 ISR，本 TU 私有） */
static paramToFlightStruct paramTx;

/* 视觉目标/极性/死区/外推默认值（configVision 宏单一真相源）：
 * menuLoadDefaults 与 menuFlashSave 的 PERSIST-off 占位共用，避免两处逐字段重复。 */
void menuFillVisionTuningDefaults(visionTuningStruct* v)
{
    v->targetCenterX = (float) VISION_TARGET_CENTER_X;
    v->targetCenterY = (float) VISION_TARGET_CENTER_Y;
    v->targetAngleRad = VISION_TARGET_ANGLE_RAD;
    v->errXSign = VISION_ERR_X_SIGN;
    v->errYSign = VISION_ERR_Y_SIGN;
    v->yawErrSign = VISION_YAW_ERR_SIGN;
    v->deadzoneEnterPct = VISION_DEADZONE_ENTER_PCT_DEFAULT;
    v->deadzoneExitPct = VISION_DEADZONE_EXIT_PCT_DEFAULT;
    v->lostFreezeMs = VISION_LOST_FREEZE_MS_DEFAULT;
    v->lostExtrapDiameterPx = VISION_LOST_EXTRAP_DIAMETER_PX_DEFAULT;
}

void menuFillBinaryCcDefaults(void)
{
    detectModeF = (float) VISION_DETECT_MODE_DEFAULT;
    binaryCcLowF = (float) VISION_BINARYCC_LOW_DEFAULT;
    binaryCcHighF = (float) VISION_BINARYCC_HIGH_DEFAULT;
    binaryCcAreaMinF = (float) VISION_BINARYCC_AREA_MIN_DEFAULT;
    binaryCcAreaMaxF = (float) VISION_BINARYCC_AREA_MAX_DEFAULT;
    binaryCcBrightnessMinF = (float) VISION_BINARYCC_BRIGHT_MIN_DEFAULT;
    binaryCcEccMaxF = VISION_BINARYCC_ECC_MAX_DEFAULT;
    binaryCcFillMinF = VISION_BINARYCC_FILL_MIN_DEFAULT;
    binaryCcHuMaxF = VISION_BINARYCC_HU_MAX_DEFAULT;
    binaryCcOrientBrightMinF = (float) VISION_BINARYCC_ORI_BRIGHT_MIN_DEFAULT;
    binaryCcOrientBorderMarginF = (float) VISION_BINARYCC_ORI_BORDER_MARGIN_DEFAULT;
    binaryCcOrientConfidenceMinF = VISION_BINARYCC_ORI_CONF_MIN_DEFAULT;
    binaryCcOrientHoldFramesF = (float) VISION_BINARYCC_ORI_HOLD_FRAMES_DEFAULT;
}


/* ============================================================
 * 默认值加载（视觉从 configVision 宏，飞控从 flightParamsLoadDefaults）
 * ============================================================ */
void menuLoadDefaults(void)
{
    imageOrientationProtectTuningStruct orientDefaults;
    menuFillVisionTuningDefaults(&menuVisionTuning);

    cannyLowF = (float) VISION_CANNY_LOW_DEFAULT;
    cannyHighF = (float) VISION_CANNY_HIGH_DEFAULT;
    exposureF = (float) VISION_EXPOSURE_DEFAULT;
    menuFillBinaryCcDefaults();

    imageGetOrientationProtectDefaults(&orientDefaults);
    orientJumpMaxF = orientDefaults.jumpMax;
    orientRecoverF = orientDefaults.recoverRad;
    orientConfirmFramesF = (float) orientDefaults.confirmFrames;
    /* 轮廓检测默认（image.h 宏） */
    contourSizeMinF = (float) VISION_CONTOUR_SIZE_MIN_DEFAULT;
    contourSizeMaxF = (float) VISION_CONTOUR_SIZE_MAX_DEFAULT;
    contourHuLostF = VISION_CONTOUR_HU_LOST_DEFAULT;
    contourBrightnessMaxF = (float) VISION_CONTOUR_BRIGHTNESS_MAX_DEF;

    flightParamsLoadDefaults(&menuFlightWork);
    visionPosErrEnableF = (float) menuFlightWork.visionPosErrEnable;
    systemModeF = (float) menuFlightWork.systemMode;
}

/* ============================================================
 * 本地热重载（视觉/相机参数即时生效）
 * ============================================================ */
void applyVisionLocal(void)
{
    /* Canny 钳位（与原 core1Loop 一致：MIN/MAX/GAP） */
    if (cannyLowF < (float) VISION_CANNY_THRESHOLD_MIN) cannyLowF = (float) VISION_CANNY_THRESHOLD_MIN;
    if (cannyHighF > (float) VISION_CANNY_THRESHOLD_MAX) cannyHighF = (float) VISION_CANNY_THRESHOLD_MAX;
    if (cannyLowF + (float) VISION_CANNY_THRESHOLD_GAP > cannyHighF)
    {
        if (cannyHighF > (float) (VISION_CANNY_THRESHOLD_MIN + VISION_CANNY_THRESHOLD_GAP))
        {
            cannyLowF = cannyHighF - (float) VISION_CANNY_THRESHOLD_GAP;
        }
        else
        {
            cannyLowF = (float) VISION_CANNY_THRESHOLD_MIN;
            cannyHighF = (float) (VISION_CANNY_THRESHOLD_MIN + VISION_CANNY_THRESHOLD_GAP);
        }
    }
    imageApplyCannyThresholds((uint16_t) cannyLowF, (uint16_t) cannyHighF);

    detectModeF = (detectModeF >= 0.5f) ? (float) VISION_DETECT_MODE_LEGACY_CANNY : (float) VISION_DETECT_MODE_BINARYCC;

    binaryCcLowF = clampf(binaryCcLowF, (float) VISION_BINARYCC_THRESHOLD_MIN, (float) VISION_BINARYCC_THRESHOLD_MAX);
    binaryCcHighF = clampf(binaryCcHighF, (float) VISION_BINARYCC_THRESHOLD_MIN, (float) VISION_BINARYCC_THRESHOLD_MAX);
    if (binaryCcLowF > binaryCcHighF) binaryCcLowF = binaryCcHighF;
    binaryCcAreaMinF = clampf(binaryCcAreaMinF, 1.0f, 59999.0f);
    binaryCcAreaMaxF = clampf(binaryCcAreaMaxF, binaryCcAreaMinF + 1.0f, 60000.0f);
    binaryCcBrightnessMinF = clampf(binaryCcBrightnessMinF, 0.0f, 255.0f);
    binaryCcEccMaxF = clampf(binaryCcEccMaxF, 0.0f, 100.0f);
    binaryCcFillMinF = clampf(binaryCcFillMinF, 0.0f, 1.0f);
    binaryCcHuMaxF = clampf(binaryCcHuMaxF, 0.0f, 200.0f);
    binaryCcOrientBrightMinF = clampf(binaryCcOrientBrightMinF, 0.0f, 255.0f);
    binaryCcOrientBorderMarginF = clampf(binaryCcOrientBorderMarginF, 0.0f, 20.0f);
    binaryCcOrientConfidenceMinF = clampf(binaryCcOrientConfidenceMinF, 0.0f, 1.0f);
    binaryCcOrientHoldFramesF = clampf(binaryCcOrientHoldFramesF, 1.0f, 60.0f);
    {
        imageBinaryCcTuningStruct binaryCfg;
        binaryCfg.thresholdLow = (uint8_t) (binaryCcLowF + 0.5f);
        binaryCfg.thresholdHigh = (uint8_t) (binaryCcHighF + 0.5f);
        binaryCfg.areaMin = (uint16_t) binaryCcAreaMinF;
        binaryCfg.areaMax = (uint16_t) binaryCcAreaMaxF;
        binaryCfg.brightnessMin = (uint8_t) (binaryCcBrightnessMinF + 0.5f);
        binaryCfg.eccMax = binaryCcEccMaxF;
        binaryCfg.fillMin = binaryCcFillMinF;
        binaryCfg.huMax = binaryCcHuMaxF;
        binaryCfg.orientationBrightMin = (uint8_t) (binaryCcOrientBrightMinF + 0.5f);
        binaryCfg.orientationBorderMargin = (uint8_t) (binaryCcOrientBorderMarginF + 0.5f);
        binaryCfg.orientationConfidenceMin = binaryCcOrientConfidenceMinF;
        binaryCfg.orientationHoldFrames = (uint8_t) (binaryCcOrientHoldFramesF + 0.5f);
        binaryCfg.referenceCenterX = (uint16_t) clampf(menuVisionTuning.targetCenterX, 0.0f, (float) (MT9V03X_W - 1u));
        binaryCfg.referenceCenterY = (uint16_t) clampf(menuVisionTuning.targetCenterY, 0.0f, (float) (MT9V03X_H - 1u));
        imageApplyBinaryCcTuning(&binaryCfg);
        imageSetDetectMode((uint8_t) detectModeF);
    }

    /* 曝光钳位并下发相机 */
    exposureF = clampf(exposureF, (float) VISION_EXPOSURE_MIN, (float) VISION_EXPOSURE_MAX);
    mt9v03x_set_exposure_time((uint16_t) exposureF);

    /* 极性规整为 ±1 */
    menuVisionTuning.errXSign = (menuVisionTuning.errXSign >= 0.0f) ? 1.0f : -1.0f;
    menuVisionTuning.errYSign = (menuVisionTuning.errYSign >= 0.0f) ? 1.0f : -1.0f;
    menuVisionTuning.yawErrSign = (menuVisionTuning.yawErrSign >= 0.0f) ? 1.0f : -1.0f;
    /* 死区百分比钳位：enter∈[1,100]，exit∈[0,enter-1]，保证大圆>小圆(回差非负) */
    menuVisionTuning.deadzoneEnterPct = clampf(menuVisionTuning.deadzoneEnterPct, 1.0f, 100.0f);
    menuVisionTuning.deadzoneExitPct = clampf(menuVisionTuning.deadzoneExitPct, 0.0f, menuVisionTuning.deadzoneEnterPct - 1.0f);
    menuVisionTuning.lostFreezeMs = clampf(menuVisionTuning.lostFreezeMs, 0.0f, 3000.0f);
    /* 外推圆直径钳位 [2,200]px：下限防退化为点（方向无意义），上限留余量（虚拟靶点可超图像）*/
    menuVisionTuning.lostExtrapDiameterPx = clampf(menuVisionTuning.lostExtrapDiameterPx, 2.0f, 200.0f);
    menuVisionTuning.targetCenterX = clampf(menuVisionTuning.targetCenterX, 0.0f, (float) (MT9V03X_W - 1u));
    menuVisionTuning.targetCenterY = clampf(menuVisionTuning.targetCenterY, 0.0f, (float) (MT9V03X_H - 1u));
    menuVisionTuning.targetAngleRad = wrapToPi(menuVisionTuning.targetAngleRad);

    /* 朝向跳变保护钳位 + 下发（jumpMax∈(0,PI]，recover∈(0,jumpMax)，confirm≥1） */
    orientJumpMaxF = clampf(orientJumpMaxF, 0.05f, PI);
    orientRecoverF = clampf(orientRecoverF, 0.01f, orientJumpMaxF);
    orientConfirmFramesF = clampf(orientConfirmFramesF, 1.0f, 60.0f);
    {
        imageOrientationProtectTuningStruct orientConfig;
        orientConfig.jumpMax = orientJumpMaxF;
        orientConfig.recoverRad = orientRecoverF;
        orientConfig.confirmFrames = (uint8_t) (orientConfirmFramesF + 0.5f);
        imageApplyOrientationProtect(&orientConfig);
    }

    /* 轮廓检测钳位 + 下发（经 image.c 封装，^ Hu 模板保持 image 私有）。
     * 先把 min 钳到 [1,59999]，再把 max 钳到 [min+1,60000]，保证 min<max 且二者
     * 都在 uint16 范围内，杜绝 sizeMin>sizeMax 或转 uint16_t 回绕（极端菜单/flash 值）。 */
    contourSizeMinF = clampf(contourSizeMinF, 1.0f, 59999.0f);
    contourSizeMaxF = clampf(contourSizeMaxF, contourSizeMinF + 1.0f, 60000.0f);
    if (contourHuLostF < 0.0f) contourHuLostF = 0.0f;
    contourBrightnessMaxF = clampf(contourBrightnessMaxF, 0.0f, 255.0f);
    imageApplyContourTuning((uint16_t) contourSizeMinF, (uint16_t) contourSizeMaxF,
        contourHuLostF, (uint8_t) (contourBrightnessMaxF + 0.5f));
}

/* ============================================================
 * 向 cm_7_0 推送飞控参数 / 指令
 * ============================================================ */
void menuPushParams(void)
{
    menuFlightWork.visionPosErrEnable = (visionPosErrEnableF >= 0.5f) ? 1u : 0u;

    /* 空地系统模式：影子 → 工作副本（钳 1..3）。顶层模式只下发给 core1/core2 决定车是否运动
     * 以及车控制源；不改写独立调试开关 VisPosErr。 */
    {
        uint8_t newSystemMode = (uint8_t) clampf(systemModeF, 1.0f, 3.0f);
        menuFlightWork.systemMode = newSystemMode;
    }
    /* 推送前硬校验：修正菜单可能调出的非法值（负增益/上下限反转等），
     * 修正结果回写工作副本，使屏幕显示与实际下发一致 */
    flightParamsSanitize(&menuFlightWork);
    visionPosErrEnableF = (float) menuFlightWork.visionPosErrEnable;
    systemModeF = (float) menuFlightWork.systemMode;

    memcpy(&paramTx.params, &menuFlightWork, sizeof(flightParamsStruct));
    paramTx.paramSeq = seqParam;
    paramTx.cmdLaunchSeq = seqLaunch;
    paramTx.cmdStandbySeq = seqStandby;
    paramTx.cmdClearSeq = seqClear;
    paramTx.cm71BootEpoch = bootEpoch;
    paramTx.cm71ParamReady = 0u; /* 事务token由coreDataTransfer owner填充 */
    paramTx.kvmRouteEpoch = menuKvmRouteEpoch;
    paramTx.kvmEventSeq = remoteKeySeq;
    paramTx.kvmTarget = menuKeyTargetCore;
    paramTx.kvmKeyId = remoteKeyId;
    paramTx.kvmKeyState = remoteKeyState;
    paramTx.kvmFlags = remoteKeyPending ? 1u : 0u;
    coreDataWriteParamToFlight(&paramTx);
}

/* ============================================================
 * 页表构建
 * ============================================================ */
static void addPage(const char* name)
{
    if (menuPageCount >= MENU_MAX_PAGES) return;
    menuPages[menuPageCount].name = name;
    menuPages[menuPageCount].optionCount = 0u;
}
static void addOpt(const char* nm, float* p, float s, float l, uint8_t vision)
{
    menuPageStruct* pg;
    uint8_t i;
    if (menuPageCount >= MENU_MAX_PAGES) return;
    pg = &menuPages[menuPageCount];
    i = pg->optionCount;
    if (i >= MENU_MAX_OPTIONS) return;
    pg->optName[i] = nm;
    pg->opt[i] = p;
    pg->stepS[i] = s;
    pg->stepL[i] = l;
    pg->isVision[i] = vision;
    pg->optionCount = (uint8_t) (i + 1u);
}
static void endPage(void)
{
    if (menuPageCount >= MENU_MAX_PAGES) return;
    menuPageCount++;
}

void menuBuildPages(void)
{
    menuPageCount = 0u;

    addPage("Vision/Cam");
    addOpt("DetectMode", &detectModeF, 1.0f, 1.0f, 1u);
    addOpt("TgtCenterX", &menuVisionTuning.targetCenterX, 1.0f, 10.0f, 1u);
    addOpt("TgtCenterY", &menuVisionTuning.targetCenterY, 1.0f, 10.0f, 1u);
    addOpt("TgtAngle", &menuVisionTuning.targetAngleRad, 0.01f, 0.1f, 1u);
    addOpt("ErrX Sign", &menuVisionTuning.errXSign, 2.0f, 2.0f, 1u);
    addOpt("ErrY Sign", &menuVisionTuning.errYSign, 2.0f, 2.0f, 1u);
    addOpt("YawE Sign", &menuVisionTuning.yawErrSign, 2.0f, 2.0f, 1u);
    addOpt("Canny Low", &cannyLowF,
        (float) VISION_CANNY_STEP_SHORT,
        (float) VISION_CANNY_STEP_LONG,
        1u);
    addOpt("Canny High", &cannyHighF,
        (float) VISION_CANNY_STEP_SHORT,
        (float) VISION_CANNY_STEP_LONG,
        1u);
    addOpt("Exposure", &exposureF, VISION_EXPOSURE_STEP_SHORT, VISION_EXPOSURE_STEP_LONG, 1u);
    endPage();

    addPage("BinaryCC");
    addOpt("Bin Low", &binaryCcLowF,
        (float) VISION_BINARYCC_STEP_SHORT,
        (float) VISION_BINARYCC_STEP_LONG,
        1u);
    addOpt("Bin High", &binaryCcHighF,
        (float) VISION_BINARYCC_STEP_SHORT,
        (float) VISION_BINARYCC_STEP_LONG,
        1u);
    addOpt("AreaMin", &binaryCcAreaMinF, 10.0f, 100.0f, 1u);
    addOpt("AreaMax", &binaryCcAreaMaxF, 100.0f, 1000.0f, 1u);
    addOpt("BrightMin", &binaryCcBrightnessMinF, 5.0f, 20.0f, 1u);
    addOpt("EccMax", &binaryCcEccMaxF, 0.1f, 0.5f, 1u);
    addOpt("FillMin", &binaryCcFillMinF, 0.01f, 0.05f, 1u);
    addOpt("HuMax", &binaryCcHuMaxF, 0.5f, 2.0f, 1u);
    addOpt("OriBright", &binaryCcOrientBrightMinF, 5.0f, 20.0f, 1u);
    addOpt("OriEdge", &binaryCcOrientBorderMarginF, 1.0f, 5.0f, 1u);
    addOpt("OriConf", &binaryCcOrientConfidenceMinF, 0.01f, 0.05f, 1u);
    addOpt("OriHold", &binaryCcOrientHoldFramesF, 1.0f, 5.0f, 1u);
    endPage();

    addPage("Vision Track");
    addOpt("OriJumpMax", &orientJumpMaxF, 0.05f, 0.2f, 1u);
    addOpt("OriRecover", &orientRecoverF, 0.02f, 0.1f, 1u);
    addOpt("OriCfmFrm", &orientConfirmFramesF, 1.0f, 5.0f, 1u);
    addOpt("SizeMin", &contourSizeMinF, 1.0f, 10.0f, 1u);
    addOpt("SizeMax", &contourSizeMaxF, 100.0f, 1000.0f, 1u);
    addOpt("HuLost", &contourHuLostF, 0.5f, 2.0f, 1u);
    addOpt("BrightMax", &contourBrightnessMaxF, 5.0f, 20.0f, 1u);
    addOpt("DZ Enter%", &menuVisionTuning.deadzoneEnterPct, 0.5f, 5.0f, 1u);
    addOpt("DZ Exit%", &menuVisionTuning.deadzoneExitPct, 0.5f, 5.0f, 1u);
    addOpt("LostFrzMs", &menuVisionTuning.lostFreezeMs, 10.0f, 100.0f, 1u);
    addOpt("LostExtrD", &menuVisionTuning.lostExtrapDiameterPx, 1.0f, 10.0f, 1u);
    endPage();

    addPage("Throttle");
    addOpt("Base Thr", &menuFlightWork.baseThrottlePct, 0.5f, 5.0f, 0u);
    addOpt("Thr Min", &menuFlightWork.throttleMinPct, 0.5f, 5.0f, 0u);
    addOpt("Thr Max", &menuFlightWork.throttleMaxPct, 1.0f, 10.0f, 0u);
    addOpt("Pitch Ref", &menuFlightWork.pitchRefRad, 0.01f, 0.1f, 0u);
    addOpt("Roll Ref", &menuFlightWork.rollRefRad, 0.01f, 0.1f, 0u);
    endPage();

    addPage("Angle PID");
    addOpt("P Ang Kp", &menuFlightWork.pitchAngle.kp, 0.1f, 1.0f, 0u);
    addOpt("P Ang Ki", &menuFlightWork.pitchAngle.ki, 0.01f, 0.1f, 0u);
    addOpt("P Ang Kd", &menuFlightWork.pitchAngle.kd, 0.1f, 1.0f, 0u);
    addOpt("P Ang Imax", &menuFlightWork.pitchAngle.integralMax, 0.1f, 1.0f, 0u);
    addOpt("R Ang Kp", &menuFlightWork.rollAngle.kp, 0.1f, 1.0f, 0u);
    addOpt("R Ang Ki", &menuFlightWork.rollAngle.ki, 0.01f, 0.1f, 0u);
    addOpt("R Ang Kd", &menuFlightWork.rollAngle.kd, 0.1f, 1.0f, 0u);
    addOpt("R Ang Imax", &menuFlightWork.rollAngle.integralMax, 0.1f, 1.0f, 0u);
    addOpt("RateLim P", &menuFlightWork.rateCmdLimitPitch, 10.0f, 100.0f, 0u);
    addOpt("RateLim R", &menuFlightWork.rateCmdLimitRoll, 10.0f, 100.0f, 0u);
    endPage();

    /* 姿态去旋转增益即使在位置 PID 临时隐藏时仍需可调，用于隔离旋转光流。 */
    addPage("Vision Comp");
    addOpt("AttComp X", &menuFlightWork.posAttCompXGainPxPerRad, 1.0f, 10.0f, 0u);
    addOpt("AttComp Y", &menuFlightWork.posAttCompYGainPxPerRad, 1.0f, 10.0f, 0u);
    endPage();

    addPage("Rate PID PR");
    addOpt("P Rate Kp", &menuFlightWork.pitchRate.kp, 0.1f, 1.0f, 0u);
    addOpt("P Rate Ki", &menuFlightWork.pitchRate.ki, 0.001f, 0.01f, 0u);
    addOpt("P Rate Kd", &menuFlightWork.pitchRate.kd, 0.1f, 1.0f, 0u);
    addOpt("P Rate Imax", &menuFlightWork.pitchRate.integralMax, 0.5f, 5.0f, 0u);
    addOpt("R Rate Kp", &menuFlightWork.rollRate.kp, 0.1f, 1.0f, 0u);
    addOpt("R Rate Ki", &menuFlightWork.rollRate.ki, 0.001f, 0.01f, 0u);
    addOpt("R Rate Kd", &menuFlightWork.rollRate.kd, 0.1f, 1.0f, 0u);
    addOpt("R Rate Imax", &menuFlightWork.rollRate.integralMax, 0.5f, 5.0f, 0u);
    addOpt("CtrlLim P", &menuFlightWork.ctrlLimitPctPitch, 1.0f, 10.0f, 0u);
    addOpt("CtrlLim R", &menuFlightWork.ctrlLimitPctRoll, 1.0f, 10.0f, 0u);
    addOpt("P RateFF", &menuFlightWork.pitchRateFF, 0.01f, 0.1f, 0u);
    addOpt("R RateFF", &menuFlightWork.rollRateFF, 0.01f, 0.1f, 0u);
    endPage();

    addPage("Yaw Rate");
    addOpt("Y Rate Kp", &menuFlightWork.yawRate.kp, 0.1f, 1.0f, 0u);
    addOpt("Y Rate Ki", &menuFlightWork.yawRate.ki, 0.01f, 0.1f, 0u);
    addOpt("Y Rate Kd", &menuFlightWork.yawRate.kd, 0.1f, 1.0f, 0u);
    addOpt("Y Rate Imax", &menuFlightWork.yawRate.integralMax, 0.1f, 1.0f, 0u);
    addOpt("Y Rate Ref", &menuFlightWork.yawRateRefRadS, 0.01f, 0.1f, 0u);
    addOpt("CtrlLim Y", &menuFlightWork.ctrlLimitPctYaw, 1.0f, 10.0f, 0u);
    addOpt("Gyro LPF", &menuFlightWork.gyroLpfAlpha, 0.01f, 0.1f, 0u);
    endPage();

    addPage("Pos Loop");
    addOpt("PosX Kp", &menuFlightWork.posX.kp, 0.0001f, 0.001f, 0u);
    addOpt("PosX Ki", &menuFlightWork.posX.ki, 0.0001f, 0.001f, 0u);
    addOpt("PosX Kd", &menuFlightWork.posX.kd, 0.001f, 0.01f, 0u);
    addOpt("PosY Kp", &menuFlightWork.posY.kp, 0.0001f, 0.001f, 0u);
    addOpt("PosY Ki", &menuFlightWork.posY.ki, 0.0001f, 0.001f, 0u);
    addOpt("PosY Kd", &menuFlightWork.posY.kd, 0.001f, 0.01f, 0u);
    addOpt("PosVelLim", &menuFlightWork.posVelCmdLimit, 0.01f, 0.1f, 0u);
    addOpt("PosAngLim", &menuFlightWork.posAngleLimitRad, 0.001f, 0.01f, 0u);
    endPage();

    addPage("Pos Vel");
    addOpt("PVx Kp", &menuFlightWork.posVelX.kp, 0.01f, 0.1f, 0u);
    addOpt("PVx Ki", &menuFlightWork.posVelX.ki, 0.00001f, 0.0001f, 0u);
    addOpt("PVx Kd", &menuFlightWork.posVelX.kd, 0.01f, 0.1f, 0u);
    addOpt("PVx Imax", &menuFlightWork.posVelX.integralMax, 0.01f, 0.1f, 0u);
    addOpt("PVy Kp", &menuFlightWork.posVelY.kp, 0.01f, 0.1f, 0u);
    addOpt("PVy Ki", &menuFlightWork.posVelY.ki, 0.00001f, 0.0001f, 0u);
    addOpt("PVy Kd", &menuFlightWork.posVelY.kd, 0.01f, 0.1f, 0u);
    addOpt("PVy Imax", &menuFlightWork.posVelY.integralMax, 0.01f, 0.1f, 0u);
    endPage();

    addPage("Yaw Angle");
    addOpt("YAng Kp", &menuFlightWork.yawAngle.kp, 0.01f, 0.1f, 0u);
    addOpt("YAng Ki", &menuFlightWork.yawAngle.ki, 0.001f, 0.01f, 0u);
    addOpt("YAng Kd", &menuFlightWork.yawAngle.kd, 0.01f, 0.1f, 0u);
    addOpt("YRateCmdLim", &menuFlightWork.yawRateCmdLimit, 0.1f, 1.0f, 0u);
    endPage();

    addPage("Alt Gain");
    addOpt("AltPos Kp", &menuFlightWork.altPos.kp, 0.1f, 1.0f, 0u);
    addOpt("AltPos Ki", &menuFlightWork.altPos.ki, 0.001f, 0.01f, 0u);
    addOpt("AltPos Kd", &menuFlightWork.altPos.kd, 0.1f, 1.0f, 0u);
    addOpt("AltVel Kp", &menuFlightWork.altVel.kp, 0.001f, 0.01f, 0u);
    addOpt("AltVel Ki", &menuFlightWork.altVel.ki, 0.0001f, 0.001f, 0u);
    addOpt("AltVel Kd", &menuFlightWork.altVel.kd, 0.001f, 0.01f, 0u);
    addOpt("AltVel Imax", &menuFlightWork.altVel.integralMax, 0.5f, 5.0f, 0u);
    addOpt("AltVelFF", &menuFlightWork.altVelFF, 0.001f, 0.01f, 0u);
    addOpt("OffsetLim", &menuFlightWork.altOffsetLimitPct, 0.5f, 5.0f, 0u);
    endPage();

    addPage("Alt Config");
    addOpt("Target mm", &menuFlightWork.altTargetMm, 10.0f, 100.0f, 0u);
    addOpt("Dist Min", &menuFlightWork.altDistMinMm, 10.0f, 50.0f, 0u);
    addOpt("Dist Max", &menuFlightWork.altDistMaxMm, 100.0f, 500.0f, 0u);
    addOpt("Timeout ms", &menuFlightWork.altTimeoutMs, 100.0f, 500.0f, 0u);
    addOpt("VelLpf a", &menuFlightWork.altVelLpfAlpha, 0.01f, 0.1f, 0u);
    addOpt("VelCmdLim", &menuFlightWork.altVelCmdLimit, 1000.0f, 10000.0f, 0u);
    addOpt("TofMaxV", &menuFlightWork.altTofMaxSpeedMmS, 100.0f, 1000.0f, 0u);
    endPage();

    addPage("Posture");
    addOpt("PitchMin", &menuFlightWork.postureSafePitchMinRad, 0.05f, 0.1f, 0u);
    addOpt("PitchMax", &menuFlightWork.postureSafePitchMaxRad, 0.05f, 0.1f, 0u);
    addOpt("RollMin", &menuFlightWork.postureSafeRollMinRad, 0.05f, 0.1f, 0u);
    addOpt("RollMax", &menuFlightWork.postureSafeRollMaxRad, 0.05f, 0.1f, 0u);
    addOpt("GyroMax", &menuFlightWork.postureSafeGyroMaxRadS, 1.0f, 10.0f, 0u);
    endPage();

    addPage("FF/Switch");
    addOpt("VFF Vx>Fwd", &menuFlightWork.motionVelFfVxToFwd, 0.001f, 0.01f, 0u);
    addOpt("VFF Vy>Rgt", &menuFlightWork.motionVelFfVyToRight, 0.001f, 0.01f, 0u);
    addOpt("FF Vx>Pit", &menuFlightWork.motionFfVxToPitch, 0.0001f, 0.001f, 0u);
    addOpt("FF Vy>Rol", &menuFlightWork.motionFfVyToRoll, 0.0001f, 0.001f, 0u);
    addOpt("FF Wz>Yaw", &menuFlightWork.motionFfWzToYaw, 0.001f, 0.01f, 0u);
    addOpt("Vx dLim", &menuFlightWork.motionFfVxDiffLimitMps2, 0.1f, 1.0f, 0u);
    addOpt("Vy dLim", &menuFlightWork.motionFfVyDiffLimitMps2, 0.1f, 1.0f, 0u);
    addOpt("Vx dLpf", &menuFlightWork.motionFfVxDiffLpfAlpha, 0.01f, 0.1f, 0u);
    addOpt("Vy dLpf", &menuFlightWork.motionFfVyDiffLpfAlpha, 0.01f, 0.1f, 0u);
    addOpt("Orb FwdM", &menuFlightWork.motionYawOrbitOffsetFwdM, 0.01f, 0.1f, 0u);
    addOpt("Orb RgtM", &menuFlightWork.motionYawOrbitOffsetRightM, 0.01f, 0.1f, 0u);
    addOpt("VisPosErr", &visionPosErrEnableF, 1.0f, 1.0f, 0u);
    endPage();

    /* 空地系统模式（1=车不动 2=RS485自主 3=LoRa转发）：步长 1 整数循环编辑。
     * VisPosErr 为独立调试开关，模式切换不覆盖。 */
    addPage("System");
    addOpt("SysMode", &systemModeF, 1.0f, 1.0f, 0u);
    endPage();

    addPage("Param Slots");
    paramSlotPageIndex = menuPageCount;
    endPage();
}

/* ============================================================
 * 编辑应用：本地视觉即时生效；飞控推 cm_7_0
 * ============================================================ */
void applyAfterEdit(uint8_t isVisionOpt)
{
    if (isVisionOpt)
    {
        applyVisionLocal();
    }
    else
    {
        seqParam++;
        menuPushParams();
    }
}

/* ============================================================
 * 保存 / 清空恢复默认
 * ============================================================ */
void menuSaveSettings(void)
{
#if GLOBAL_PARAM_PERSIST_ENABLE
    applyVisionLocal();
    seqParam++;
    menuPushParams();
    menuFlashSave();
#else
    /* 持久化关闭：人工保存键无效（可调参数不落盘）。
     * 标定自动落盘走 menuTick 直接调 menuFlashSave，不经本路径，不受影响。 */
#endif
}

void menuRestoreDefaults(void)
{
    menuLoadDefaults();
#if GLOBAL_PARAM_PERSIST_ENABLE
    imageResetActiveTemplate(); /* 清两套 RAM 标定模板，回退各自出厂默认 */
#endif
    applyVisionLocal();
#if GLOBAL_PARAM_PERSIST_ENABLE
    menuFlashErase();
#endif
    seqParam++;
#if GLOBAL_PARAM_PERSIST_ENABLE
    seqClear++;
#endif
    /* seq 增量须在 menuPushParams 之前——它一次性快照 seqParam/seqClear/seqLaunch 下发 cm_7_0。
     * 持久化关闭时不擦 flash、不清标定模板、不动 seqClear（标定不受开关影响；
     * seqParam 边沿已足以触发 cm_7_0 整块回默认）。 */
    menuPushParams();
}
