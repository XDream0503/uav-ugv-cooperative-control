#include "menu.h"
#include "menuInternal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "zf_driver_flash.h"

#include "boardConfig.h" /* GLOBAL_PARAM_PERSIST_ENABLE 编译期开关 */
#include "commonDef.h"   /* clampf */
#include "configFlightControlDefaults.h"
#include "configVision.h"
#include "crc32Ieee.h"
#include "flightParams.h"
#include "image.h"
#include "menuParamSlots.h"
#include "paramSlotStore.h"

/*
 * menuPersistence.c — core0 cm_7_1 菜单参数 Flash 持久化：
 *   blob 布局、CRC 及 load/save/erase。非当前版本统一回退默认值。
 *   公共菜单 API 不变，模型默认值仍由 menuModel.c 提供。
 */

/* ============================================================
 * flash 持久化布局（单页，magic+version+CRC）
 * ============================================================ */
#define MENU_FLASH_PAGE        (0u)
#define MENU_FLASH_MAGIC       (0x4D314B30u) /* "M1K0" core0 cm_7_1 菜单参数 */
#define MENU_FLASH_VERSION     (42u)

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t payloadBytes;     /* sizeof(载荷区)，用于一致性校验 */
    visionTuningStruct vision; /* 视觉目标中点/极性 */
    float cannyLow;
    float cannyHigh;
    float exposure;
    float detectMode;
    float binaryLow;
    float binaryHigh;
    float binaryAreaMin;
    float binaryAreaMax;
    float binaryBrightnessMin;
    float binaryEccMax;
    float binaryFillMin;
    float binaryHuMax;
    float binaryOrientBrightMin;
    float binaryOrientBorderMargin;
    float binaryOrientConfidenceMin;
    float binaryOrientHoldFrames;
    /* 朝向跳变保护 + Legacy 轮廓检测调参 */
    float orientJumpMax;
    float orientRecover;
    float orientConfirmFrames;
    float contourSizeMin;
    float contourSizeMax;
    float contourHuLost;
    float contourBrightnessMax;
    uint32_t legacyCalibValid;
    float legacyCalibHu[7];
    float legacyCalibSizeMin;
    float legacyCalibSizeMax;
    uint32_t binaryCalibValid;
    float binaryCalibHu[7];
    float binaryCalibSizeMin;
    float binaryCalibSizeMax;
    flightParamsStruct flight; /* 全量飞控参数 */
    uint32_t crc;              /* CRC32 over [magic..flight] */
} menuFlashBlobStruct;

typedef char menu_flash_blob_size_assert[(sizeof(menuFlashBlobStruct) == 648u) ? 1 : -1];

static uint8_t menuFlashBlobCrcValid(const void* blob, uint32_t blobBytes)
{
    uint32_t storedCrc;
    uint32_t crcLen;
    uint32_t crc;

    if (blobBytes <= sizeof(uint32_t)) return 0u;
    crcLen = blobBytes - (uint32_t) sizeof(uint32_t);
    memcpy(&storedCrc, ((const uint8_t*) blob) + crcLen, sizeof(storedCrc));
    crc = crc32IeeeCalc((const uint8_t*) blob, crcLen);
    return (crc == storedCrc) ? 1u : 0u;
}

static uint8_t menuFlashBlobValid(const menuFlashBlobStruct* blob)
{
    if (blob->payloadBytes != (uint32_t) sizeof(menuFlashBlobStruct)) return 0u;

    return menuFlashBlobCrcValid(blob, (uint32_t) sizeof(menuFlashBlobStruct));
}

#if !GLOBAL_PARAM_PERSIST_ENABLE
static void fillBinaryCcBlobDefaults(menuFlashBlobStruct* blob);
#endif

static paramSlotStore g_paramSlots;
static uint32_t g_localTransactionId = 1u;

static uint8_t menuFlashBlobSlotValid(const void *data, uint32_t bytes)
{
    const menuFlashBlobStruct *blob = (const menuFlashBlobStruct *) data;
    return (uint8_t) ((bytes == sizeof(*blob)) &&
        (blob->magic == MENU_FLASH_MAGIC) &&
        (blob->version == MENU_FLASH_VERSION) &&
        (menuFlashBlobValid(blob) != 0u));
}

static uint8_t menuFlashBlobExactValid(const menuFlashBlobStruct *blob)
{
    const uint32_t *words = (const uint32_t *) (const void *) blob;
    flightParamsStruct sanitized;
    uint32_t i;

    if (menuFlashBlobSlotValid(blob, sizeof(*blob)) == 0u) return 0u;
    for (i = 0u; i < (uint32_t) (offsetof(menuFlashBlobStruct, crc) / 4u); i++)
    {
        float value;
        memcpy(&value, &words[i], sizeof(value));
        if (!isfinite(value)) return 0u;
    }
    if ((blob->legacyCalibValid > 1u) || (blob->binaryCalibValid > 1u)) return 0u;
    if ((blob->legacyCalibSizeMin < 0.0f) || (blob->legacyCalibSizeMin > 65535.0f) ||
        (blob->legacyCalibSizeMax < 0.0f) || (blob->legacyCalibSizeMax > 65535.0f) ||
        (blob->binaryCalibSizeMin < 0.0f) || (blob->binaryCalibSizeMin > 65535.0f) ||
        (blob->binaryCalibSizeMax < 0.0f) || (blob->binaryCalibSizeMax > 65535.0f))
        return 0u;
    sanitized = blob->flight;
    flightParamsSanitize(&sanitized);
    return (uint8_t) (memcmp(&sanitized, &blob->flight, sizeof(sanitized)) == 0);
}

static uint32_t nextLocalTransaction(void)
{
    g_localTransactionId++;
    if (g_localTransactionId == 0u) g_localTransactionId = 1u;
    return g_localTransactionId;
}

static void menuFlashBlobBuild(menuFlashBlobStruct *blob)
{
    uint32_t crcLen;

    memset(blob, 0, sizeof(*blob));
    blob->magic = MENU_FLASH_MAGIC;
    blob->version = MENU_FLASH_VERSION;
    blob->payloadBytes = (uint32_t) sizeof(*blob);
#if GLOBAL_PARAM_PERSIST_ENABLE
    flightParamsStruct flight = menuFlightWork;
    flight.visionPosErrEnable = (visionPosErrEnableF >= 0.5f) ? 1u : 0u;
    flight.systemMode = (uint8_t) clampf(systemModeF, 1.0f, 3.0f);
    flightParamsSanitize(&flight);
    blob->vision = menuVisionTuning;
    blob->cannyLow = cannyLowF;
    blob->cannyHigh = cannyHighF;
    blob->exposure = exposureF;
    blob->detectMode = detectModeF;
    blob->binaryLow = binaryCcLowF;
    blob->binaryHigh = binaryCcHighF;
    blob->binaryAreaMin = binaryCcAreaMinF;
    blob->binaryAreaMax = binaryCcAreaMaxF;
    blob->binaryBrightnessMin = binaryCcBrightnessMinF;
    blob->binaryEccMax = binaryCcEccMaxF;
    blob->binaryFillMin = binaryCcFillMinF;
    blob->binaryHuMax = binaryCcHuMaxF;
    blob->binaryOrientBrightMin = binaryCcOrientBrightMinF;
    blob->binaryOrientBorderMargin = binaryCcOrientBorderMarginF;
    blob->binaryOrientConfidenceMin = binaryCcOrientConfidenceMinF;
    blob->binaryOrientHoldFrames = binaryCcOrientHoldFramesF;
    blob->orientJumpMax = orientJumpMaxF;
    blob->orientRecover = orientRecoverF;
    blob->orientConfirmFrames = orientConfirmFramesF;
    blob->contourSizeMin = contourSizeMinF;
    blob->contourSizeMax = contourSizeMaxF;
    blob->contourHuLost = contourHuLostF;
    blob->contourBrightnessMax = contourBrightnessMaxF;
    blob->flight = flight;
#else
    {
        flightParamsStruct defFlight;
        imageOrientationProtectTuningStruct orientDefaults;
        flightParamsLoadDefaults(&defFlight);
        imageGetOrientationProtectDefaults(&orientDefaults);
        menuFillVisionTuningDefaults(&blob->vision);
        blob->cannyLow = (float) VISION_CANNY_LOW_DEFAULT;
        blob->cannyHigh = (float) VISION_CANNY_HIGH_DEFAULT;
        blob->exposure = (float) VISION_EXPOSURE_DEFAULT;
        fillBinaryCcBlobDefaults(blob);
        blob->orientJumpMax = orientDefaults.jumpMax;
        blob->orientRecover = orientDefaults.recoverRad;
        blob->orientConfirmFrames = (float) orientDefaults.confirmFrames;
        blob->contourSizeMin = (float) VISION_CONTOUR_SIZE_MIN_DEFAULT;
        blob->contourSizeMax = (float) VISION_CONTOUR_SIZE_MAX_DEFAULT;
        blob->contourHuLost = VISION_CONTOUR_HU_LOST_DEFAULT;
        blob->contourBrightnessMax = (float) VISION_CONTOUR_BRIGHTNESS_MAX_DEF;
        blob->flight = defFlight;
    }
#endif
    {
        uint16_t sizeMin = 0u;
        uint16_t sizeMax = 0u;
        blob->legacyCalibValid = (uint32_t) imageGetActiveTemplateForMode(
            VISION_DETECT_MODE_LEGACY_CANNY, blob->legacyCalibHu, &sizeMin, &sizeMax);
        blob->legacyCalibSizeMin = (float) sizeMin;
        blob->legacyCalibSizeMax = (float) sizeMax;
        sizeMin = 0u;
        sizeMax = 0u;
        blob->binaryCalibValid = (uint32_t) imageGetActiveTemplateForMode(
            VISION_DETECT_MODE_BINARYCC, blob->binaryCalibHu, &sizeMin, &sizeMax);
        blob->binaryCalibSizeMin = (float) sizeMin;
        blob->binaryCalibSizeMax = (float) sizeMax;
    }
    crcLen = (uint32_t) (sizeof(*blob) - sizeof(uint32_t));
    blob->crc = crc32IeeeCalc((const uint8_t *) blob, crcLen);
}

#if !GLOBAL_PARAM_PERSIST_ENABLE
static void fillBinaryCcBlobDefaults(menuFlashBlobStruct* blob)
{
    blob->detectMode = (float) VISION_DETECT_MODE_DEFAULT;
    blob->binaryLow = (float) VISION_BINARYCC_LOW_DEFAULT;
    blob->binaryHigh = (float) VISION_BINARYCC_HIGH_DEFAULT;
    blob->binaryAreaMin = (float) VISION_BINARYCC_AREA_MIN_DEFAULT;
    blob->binaryAreaMax = (float) VISION_BINARYCC_AREA_MAX_DEFAULT;
    blob->binaryBrightnessMin = (float) VISION_BINARYCC_BRIGHT_MIN_DEFAULT;
    blob->binaryEccMax = VISION_BINARYCC_ECC_MAX_DEFAULT;
    blob->binaryFillMin = VISION_BINARYCC_FILL_MIN_DEFAULT;
    blob->binaryHuMax = VISION_BINARYCC_HU_MAX_DEFAULT;
    blob->binaryOrientBrightMin = (float) VISION_BINARYCC_ORI_BRIGHT_MIN_DEFAULT;
    blob->binaryOrientBorderMargin = (float) VISION_BINARYCC_ORI_BORDER_MARGIN_DEFAULT;
    blob->binaryOrientConfidenceMin = VISION_BINARYCC_ORI_CONF_MIN_DEFAULT;
    blob->binaryOrientHoldFrames = (float) VISION_BINARYCC_ORI_HOLD_FRAMES_DEFAULT;
}
#endif

/* ============================================================
 * flash 持久化（magic+version+CRC，失败回退默认）
 *   FLASH_PAGE_LENGTH = 512 words (2KB)，blob 远小于一页。
 *   blob 经 flash_union_buffer 中转（库要求），按 word 对齐写入。
 * ============================================================ */
static void menuFlashApplyBlob(const menuFlashBlobStruct *blob)
{
#if GLOBAL_PARAM_PERSIST_ENABLE
    menuVisionTuning = blob->vision;
    cannyLowF = blob->cannyLow;
    cannyHighF = blob->cannyHigh;
    exposureF = blob->exposure;
    detectModeF = blob->detectMode;
    binaryCcLowF = blob->binaryLow;
    binaryCcHighF = blob->binaryHigh;
    binaryCcAreaMinF = blob->binaryAreaMin;
    binaryCcAreaMaxF = blob->binaryAreaMax;
    binaryCcBrightnessMinF = blob->binaryBrightnessMin;
    binaryCcEccMaxF = blob->binaryEccMax;
    binaryCcFillMinF = blob->binaryFillMin;
    binaryCcHuMaxF = blob->binaryHuMax;
    binaryCcOrientBrightMinF = blob->binaryOrientBrightMin;
    binaryCcOrientBorderMarginF = blob->binaryOrientBorderMargin;
    binaryCcOrientConfidenceMinF = blob->binaryOrientConfidenceMin;
    binaryCcOrientHoldFramesF = blob->binaryOrientHoldFrames;
    orientJumpMaxF = blob->orientJumpMax;
    orientRecoverF = blob->orientRecover;
    orientConfirmFramesF = blob->orientConfirmFrames;
    contourSizeMinF = blob->contourSizeMin;
    contourSizeMaxF = blob->contourSizeMax;
    contourHuLostF = blob->contourHuLost;
    contourBrightnessMaxF = blob->contourBrightnessMax;
    menuFlightWork = blob->flight;
#if (FLIGHT_SYSTEM_MODE_FORCE_DEFAULT_ON_BOOT != 0u)
    menuFlightWork.systemMode = FLIGHT_SYSTEM_MODE_DEFAULT;
#endif
    flightParamsSanitize(&menuFlightWork);
    visionPosErrEnableF = (float) menuFlightWork.visionPosErrEnable;
    systemModeF = (float) menuFlightWork.systemMode;
#endif
    if (blob->legacyCalibValid == 1u)
    {
        imageSetActiveTemplateForMode(VISION_DETECT_MODE_LEGACY_CANNY, blob->legacyCalibHu,
            (uint16_t) blob->legacyCalibSizeMin, (uint16_t) blob->legacyCalibSizeMax);
    }
    if (blob->binaryCalibValid == 1u)
    {
        imageSetActiveTemplateForMode(VISION_DETECT_MODE_BINARYCC, blob->binaryCalibHu,
            (uint16_t) blob->binaryCalibSizeMin, (uint16_t) blob->binaryCalibSizeMax);
    }
}

void menuFlashLoad(void)
{
    menuFlashBlobStruct blob;
    menuFlashBlobStruct defaults;
    uint8_t valid = 0u;

    if (sizeof(menuFlashBlobStruct) > FLASH_PAGE_SIZE) return;
    menuFlashBlobBuild(&defaults);
    if (paramSlotStoreInit(&g_paramSlots, sizeof(menuFlashBlobStruct),
        menuFlashBlobSlotValid, &defaults) != PARAM_SLOT_OK) return;
    valid = (uint8_t) (paramSlotStoreReadRuntime(&g_paramSlots,
        &blob, sizeof(blob)) == PARAM_SLOT_OK);

    if (valid)
    {
        menuFlashApplyBlob(&blob);
        return;
    }

    /* Selector指向的数据损坏时保持调用方已加载的完整源码默认值。 */
}

void menuFlashSave(void)
{
    menuFlashBlobStruct blob;
    menuFlashBlobBuild(&blob);
    (void) paramSlotStoreSaveRuntime(&g_paramSlots, &blob, sizeof(blob));
}

void menuFlashErase(void)
{
    /* menuRestoreDefaults已先恢复RAM默认和清空标定；只覆盖runtime。 */
    menuFlashSave();
}

uint8_t menuParamSlotsGetActive(void)
{
    return paramSlotStoreGetActive(&g_paramSlots);
}

uint8_t menuParamSlotsHasPending(void)
{
    paramSlotPendingInfo pending;
    paramSlotStatus status = paramSlotStoreGetPending(&g_paramSlots, &pending);
    if (status == PARAM_SLOT_EMPTY) return 0u;
    return (uint8_t) ((status != PARAM_SLOT_OK) || (pending.valid != 0u));
}

uint32_t menuParamSlotsGetActiveBlobCrc(void)
{
    paramRuntimeMeta meta;
    return paramSlotStoreGetRuntimeMeta(&g_paramSlots, &meta) == PARAM_SLOT_OK ?
        meta.blobCrc : 0u;
}

uint32_t menuParamCurrentBlobCrc(void)
{
    menuFlashBlobStruct blob;
    menuFlashBlobBuild(&blob);
    return crc32IeeeCalc((const uint8_t *) &blob, sizeof(blob));
}

uint8_t menuParamRuntimeIsDirty(void)
{
    paramRuntimeMeta meta;
    if (paramSlotStoreGetRuntimeMeta(&g_paramSlots, &meta) != PARAM_SLOT_OK)
        return 1u;
    return (uint8_t) (menuParamCurrentBlobCrc() != meta.blobCrc);
}

uint8_t menuParamSlotsGetMeta(uint8_t slot, menuParamSlotMeta *meta)
{
    paramSlotMeta generic;
    paramSlotStatus status;
    if (meta == NULL) return 0u;
    status = paramSlotStoreGetMeta(&g_paramSlots, slot, &generic);
    memset(meta, 0, sizeof(*meta));
    meta->slot = slot;
    if ((status != PARAM_SLOT_OK) && (status != PARAM_SLOT_EMPTY)) return 0u;
    meta->valid = generic.valid;
    meta->active = generic.active;
    meta->bank = generic.bank;
    meta->generation = generic.generation;
    meta->blobCrc = generic.blobCrc;
    meta->transactionId = generic.transactionId;
    return 1u;
}

uint8_t menuParamSlotsRead(uint8_t slot, uint8_t *blob, uint32_t blobBytes)
{
    return (uint8_t) (paramSlotStoreRead(&g_paramSlots, slot, blob, blobBytes) ==
        PARAM_SLOT_OK);
}

uint8_t menuParamSlotsSaveCurrent(uint8_t slot)
{
    menuFlashBlobStruct blob;
    menuFlashBlobBuild(&blob);
    return (uint8_t) (paramSlotStoreSave(&g_paramSlots, slot, &blob, sizeof(blob),
        nextLocalTransaction(), 0u) == PARAM_SLOT_OK);
}

uint8_t menuParamSlotsActivate(uint8_t slot)
{
    menuFlashBlobStruct blob;
    if (paramSlotStoreRead(&g_paramSlots, slot, &blob, sizeof(blob)) != PARAM_SLOT_OK)
        return 0u;
    if (paramSlotStoreSetActive(&g_paramSlots, slot) != PARAM_SLOT_OK) return 0u;
    menuFlashApplyBlob(&blob);
    applyVisionLocal();
    seqParam++;
    menuPushParams();
    return 1u;
}

uint8_t menuParamSlotsActivatePrepared(uint8_t slot, uint32_t transactionId)
{
    menuFlashBlobStruct blob;
    if (paramSlotStoreRead(&g_paramSlots, slot, &blob, sizeof(blob)) != PARAM_SLOT_OK)
        return 0u;
    if (paramSlotStoreActivatePrepared(&g_paramSlots, slot, transactionId) !=
        PARAM_SLOT_OK) return 0u;
    menuFlashApplyBlob(&blob);
    applyVisionLocal();
    seqParam++;
    menuPushParams();
    return 1u;
}

uint8_t menuParamSlotsActivatePending(uint8_t slot)
{
    menuFlashBlobStruct blob;
    if (paramSlotStoreRead(&g_paramSlots, slot, &blob, sizeof(blob)) != PARAM_SLOT_OK)
        return 0u;
    if (paramSlotStoreSetActivePending(&g_paramSlots, slot) != PARAM_SLOT_OK) return 0u;
    menuFlashApplyBlob(&blob);
    applyVisionLocal();
    seqParam++;
    menuPushParams();
    return 1u;
}

uint8_t menuParamSlotsAbortPendingActivation(void)
{
    paramSlotPendingInfo pending;
    menuFlashBlobStruct rollback;
    paramSlotStatus status = paramSlotStoreGetPending(&g_paramSlots, &pending);
    if (status == PARAM_SLOT_EMPTY) return 1u;
    if (status != PARAM_SLOT_OK || (pending.valid == 0u) ||
        (pending.activationOnly == 0u)) return 0u;
    if (pending.active != 0u)
    {
        if (paramSlotStoreReadRuntime(&g_paramSlots, &rollback,
            sizeof(rollback)) != PARAM_SLOT_OK) return 0u;
        menuFlashApplyBlob(&rollback);
        applyVisionLocal();
        seqParam++;
        menuPushParams();
    }
    if (paramSlotStoreAbortPendingActivation(&g_paramSlots) != PARAM_SLOT_OK)
        return 0u;
    return 1u;
}

uint8_t menuParamSlotsFinishPendingActivation(void)
{
    paramSlotPendingInfo pending;
    menuFlashBlobStruct blob;
    paramSlotStatus status = paramSlotStoreGetPending(&g_paramSlots, &pending);
    if (status == PARAM_SLOT_EMPTY) return 1u;
    if (status != PARAM_SLOT_OK || (pending.valid == 0u) ||
        (pending.active == 0u) ||
        (pending.activationOnly == 0u) ||
        (paramSlotStoreReadPreparedRuntime(&g_paramSlots, UINT32_MAX,
            &blob, sizeof(blob)) != PARAM_SLOT_OK)) return 0u;
    menuFlashApplyBlob(&blob);
    applyVisionLocal();
    seqParam++;
    menuPushParams();
    if (paramSlotStoreFinishPendingActivation(&g_paramSlots) != PARAM_SLOT_OK)
        return 0u;
    return 1u;
}

uint8_t menuParamSlotsPrepare(uint8_t slot, const uint8_t *blob,
    uint32_t blobBytes, uint32_t transactionId)
{
    if ((blob == NULL) || (blobBytes != sizeof(menuFlashBlobStruct)) ||
        (menuFlashBlobExactValid((const menuFlashBlobStruct *) (const void *) blob) == 0u))
        return 0u;
    return (uint8_t) (paramSlotStorePrepare(&g_paramSlots, slot, blob, blobBytes,
        transactionId) == PARAM_SLOT_OK);
}

uint8_t menuParamSlotsPrepareCurrent(uint8_t slot, uint32_t transactionId)
{
    menuFlashBlobStruct blob;
    menuFlashBlobBuild(&blob);
    return (uint8_t) (paramSlotStorePrepare(&g_paramSlots, slot, &blob,
        sizeof(blob), transactionId) == PARAM_SLOT_OK);
}

uint8_t menuParamSlotsCommit(uint8_t slot, uint32_t transactionId)
{
    return (uint8_t) (paramSlotStoreCommit(&g_paramSlots, slot, transactionId, 0u) ==
        PARAM_SLOT_OK);
}

uint8_t menuParamSlotsAbort(uint32_t transactionId)
{
    paramSlotPendingInfo pending;
    paramSlotStatus pendingStatus = paramSlotStoreGetPending(&g_paramSlots,
        &pending);
    menuFlashBlobStruct rollback;
    uint8_t runtimePending;

    if ((pendingStatus != PARAM_SLOT_OK) &&
        (pendingStatus != PARAM_SLOT_EMPTY)) return 0u;
    if ((pendingStatus == PARAM_SLOT_OK) && (pending.valid != 0u) &&
        (pending.active != 0u) &&
        ((pending.activationOnly != 0u) ||
         (pending.transactionId != transactionId))) return 0u;
    runtimePending = (uint8_t) ((pendingStatus == PARAM_SLOT_OK) &&
        (pending.valid != 0u) && (pending.active != 0u) &&
        (pending.activationOnly == 0u) &&
        (pending.transactionId == transactionId));
    if (runtimePending != 0u)
    {
        if (paramSlotStoreReadRuntime(&g_paramSlots, &rollback,
            sizeof(rollback)) != PARAM_SLOT_OK) return 0u;
        menuFlashApplyBlob(&rollback);
        applyVisionLocal();
        seqParam++;
        menuPushParams();
    }
    if (paramSlotStoreAbort(&g_paramSlots, transactionId) != PARAM_SLOT_OK)
        return 0u;
    return 1u;
}

uint8_t menuParamSlotsFinish(uint32_t transactionId)
{
    paramSlotPendingInfo pending;
    paramSlotStatus pendingStatus = paramSlotStoreGetPending(&g_paramSlots,
        &pending);
    menuFlashBlobStruct blob;
    uint8_t runtimePending;

    if ((pendingStatus != PARAM_SLOT_OK) &&
        (pendingStatus != PARAM_SLOT_EMPTY)) return 0u;
    runtimePending = (uint8_t) ((pendingStatus == PARAM_SLOT_OK) &&
        (pending.valid != 0u) && (pending.active != 0u));
    if (runtimePending != 0u)
    {
        if (paramSlotStoreReadPreparedRuntime(&g_paramSlots, transactionId,
            &blob, sizeof(blob)) != PARAM_SLOT_OK) return 0u;
        menuFlashApplyBlob(&blob);
        applyVisionLocal();
        seqParam++;
        menuPushParams();
    }
    if (paramSlotStoreFinish(&g_paramSlots, transactionId) != PARAM_SLOT_OK)
        return 0u;
    return 1u;
}

uint8_t menuParamSlotsInspect(uint8_t slot, menuParamLibraryMeta *meta)
{
    paramSlotMeta raw;
    menuFlashBlobStruct blob;
    paramSlotStatus status;
    if (meta == NULL) return 0u;
    memset(meta, 0, sizeof(*meta));
    status = paramSlotStoreGetMeta(&g_paramSlots, slot, &raw);
    if (status == PARAM_SLOT_EMPTY)
    {
        meta->state = MENU_PARAM_SLOT_EMPTY;
        return 1u;
    }
    if (status != PARAM_SLOT_OK) return 0u;
    meta->bank = raw.bank;
    meta->generation = raw.generation;
    meta->blobCrc = raw.blobCrc;
    meta->transactionId = raw.transactionId;
    status = paramSlotStoreRead(&g_paramSlots, slot, &blob, sizeof(blob));
    if (status == PARAM_SLOT_OK) meta->state = MENU_PARAM_SLOT_VALID;
    else if ((status == PARAM_SLOT_INVALID) ||
        (status == PARAM_SLOT_VERIFY_FAILED))
        meta->state = MENU_PARAM_SLOT_INVALID;
    else return 0u;
    return 1u;
}

uint8_t menuParamRuntimeRead(uint8_t *blob, uint32_t blobBytes)
{
    return (uint8_t) (paramSlotStoreReadRuntime(&g_paramSlots, blob,
        blobBytes) == PARAM_SLOT_OK);
}

uint8_t menuParamRuntimeGetMeta(menuParamRuntimeMeta *meta)
{
    paramRuntimeMeta raw;
    if ((meta == NULL) ||
        (paramSlotStoreGetRuntimeMeta(&g_paramSlots, &raw) != PARAM_SLOT_OK))
        return 0u;
    memset(meta, 0, sizeof(*meta));
    meta->valid = raw.valid;
    meta->bank = raw.bank;
    meta->pending = raw.pending;
    meta->sourceSlot = raw.sourceSlot;
    meta->diagnosticFlags = paramSlotStoreRuntimeDefaultsRewritten(&g_paramSlots) ?
        MENU_PARAM_RUNTIME_DIAGNOSTIC_DEFAULTS_REWRITTEN : 0u;
    meta->generation = raw.generation;
    meta->blobCrc = raw.blobCrc;
    meta->transactionId = raw.transactionId;
    return 1u;
}

uint8_t menuParamRuntimeSaveCurrent(void)
{
    menuFlashBlobStruct blob;
    menuFlashBlobBuild(&blob);
    return (uint8_t) (paramSlotStoreSaveRuntime(&g_paramSlots, &blob,
        sizeof(blob)) == PARAM_SLOT_OK);
}

uint8_t menuParamRuntimePrepare(const uint8_t *blob, uint32_t blobBytes,
    uint32_t transactionId, uint8_t sourceSlot)
{
    if ((blob == NULL) || (blobBytes != sizeof(menuFlashBlobStruct)) ||
        (menuFlashBlobExactValid((const menuFlashBlobStruct *)
            (const void *) blob) == 0u)) return 0u;
    return (uint8_t) (paramSlotStorePrepareRuntime(&g_paramSlots, blob,
        blobBytes, transactionId, sourceSlot) == PARAM_SLOT_OK);
}

uint8_t menuParamRuntimePrepareFromSlot(uint8_t slot,
    uint32_t transactionId)
{
    return (uint8_t) (paramSlotStorePrepareRuntimeFromSlot(&g_paramSlots,
        slot, transactionId) == PARAM_SLOT_OK);
}

uint8_t menuParamRuntimeApplyPrepared(uint32_t transactionId)
{
    menuFlashBlobStruct blob;
    if (paramSlotStoreReadPreparedRuntime(&g_paramSlots, transactionId,
        &blob, sizeof(blob)) != PARAM_SLOT_OK) return 0u;
    menuFlashApplyBlob(&blob);
    applyVisionLocal();
    seqParam++;
    menuPushParams();
    return 1u;
}

uint8_t menuParamRuntimeCommit(uint32_t transactionId)
{
    return (uint8_t) (paramSlotStoreCommitRuntime(&g_paramSlots,
        transactionId) == PARAM_SLOT_OK);
}
