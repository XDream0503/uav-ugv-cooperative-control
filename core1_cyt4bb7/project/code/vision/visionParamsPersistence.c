#include "visionParams.h"

#include <stddef.h>
#include <string.h>

#include "../../../../core0_cyt4bb7/project/code/util/paramSlotStore.h"
#include "crc32Ieee.h"
#include "visionParamsFlashSchemaInternal.h"
#include "visionParamsInternal.h"
#include "zf_driver_flash.h"

#define VISION_FLASH_ASSET_PAGE_FIRST (0u)
#define VISION_FLASH_ASSET_PAGE_LAST  (17u)

typedef char visionFlashEpochPageExistsAssert[
    (VISION_FLASH_EPOCH_PAGE_A + 1u == VISION_FLASH_EPOCH_PAGE_B &&
     VISION_FLASH_EPOCH_PAGE_B < FLASH_PAGE_NUM) ? 1 : -1];

static paramSlotStore g_slotStore;
static uint8_t g_slotReady;

static uint8_t visionFlashBlobIsValidRaw(const void *data, uint32_t bytes)
{
    const visionFlashBlobStruct *stored = (const visionFlashBlobStruct *) data;
    return (uint8_t) ((bytes == sizeof(*stored)) &&
        (stored->magic == VISION_FLASH_MAGIC) &&
        (stored->version == VISION_FLASH_VERSION) &&
        (stored->payloadBytes == sizeof(*stored)) &&
        (crc32IeeeCalc((const uint8_t *) stored,
            (uint32_t) offsetof(visionFlashBlobStruct, crc)) == stored->crc));
}

static void cleanFlashSource(const void *source, uint32_t bytes)
{
#if CY_CORE_CM7_0 || CY_CORE_CM7_1
    uintptr_t start = ((uintptr_t) source) & ~(uintptr_t) 31u;
    uintptr_t end = ((uintptr_t) source + bytes + 31u) & ~(uintptr_t) 31u;
    SCB_CleanDCache_by_Addr((volatile void *) start,
        (int32_t) (end - start));
#else
    (void) source;
    (void) bytes;
#endif
}

static uint8_t schemaEpochPageIsCurrent(uint32_t page)
{
    visionFlashEpochStruct epoch;
    flash_read_page_to_buffer(0u, page,
        (uint32_t) (sizeof(epoch) / sizeof(uint32_t)));
    memcpy(&epoch, flash_union_buffer, sizeof(epoch));
    return (uint8_t) ((epoch.magic == VISION_FLASH_EPOCH_MAGIC) &&
        (epoch.version == VISION_FLASH_VERSION) &&
        (epoch.recordBytes == sizeof(epoch)) &&
        (epoch.crc == crc32IeeeCalc((const uint8_t *) &epoch,
            (uint32_t) offsetof(visionFlashEpochStruct, crc))));
}

static uint8_t schemaEpochMask(void)
{
    uint8_t mask = 0u;
    if (schemaEpochPageIsCurrent(VISION_FLASH_EPOCH_PAGE_A) != 0u) mask |= 1u;
    if (schemaEpochPageIsCurrent(VISION_FLASH_EPOCH_PAGE_B) != 0u) mask |= 2u;
    return mask;
}

static uint8_t eraseLegacyParamAssets(void)
{
    uint32_t page;
    for (page = VISION_FLASH_ASSET_PAGE_FIRST;
         page <= VISION_FLASH_ASSET_PAGE_LAST; page++)
    {
        if (flash_check(0u, page) != 0u) flash_erase_page(0u, page);
    }
    for (page = VISION_FLASH_ASSET_PAGE_FIRST;
         page <= VISION_FLASH_ASSET_PAGE_LAST; page++)
    {
        if (flash_check(0u, page) != 0u) return 0u;
    }
    return 1u;
}

static uint8_t commitSchemaEpochPage(uint32_t page)
{
    visionFlashEpochStruct epoch;
    visionFlashEpochStruct verified;
    memset(&epoch, 0, sizeof(epoch));
    epoch.magic = VISION_FLASH_EPOCH_MAGIC;
    epoch.version = VISION_FLASH_VERSION;
    epoch.recordBytes = sizeof(epoch);
    epoch.crc = crc32IeeeCalc((const uint8_t *) &epoch,
        (uint32_t) offsetof(visionFlashEpochStruct, crc));
    if (flash_check(0u, page) != 0u) flash_erase_page(0u, page);
    if (flash_check(0u, page) != 0u) return 0u;
    flash_buffer_clear();
    memcpy(flash_union_buffer, &epoch, sizeof(epoch));
    cleanFlashSource((const void *) flash_union_buffer, sizeof(epoch));
    if (flash_write_page_from_buffer(0u, page,
            (uint32_t) (sizeof(epoch) / sizeof(uint32_t))) != 0u) return 0u;
    flash_read_page_to_buffer(0u, page,
        (uint32_t) (sizeof(verified) / sizeof(uint32_t)));
    memcpy(&verified, flash_union_buffer, sizeof(verified));
    return (uint8_t) (memcmp(&verified, &epoch, sizeof(epoch)) == 0);
}

static void encodeBlob(const visionParamsStruct *params,
    visionFlashBlobStruct *blob)
{
    memset(blob, 0, sizeof(*blob));
    blob->magic = VISION_FLASH_MAGIC;
    blob->version = VISION_FLASH_VERSION;
    blob->payloadBytes = sizeof(*blob);
    blob->param = *params;
    blob->crc = crc32IeeeCalc((const uint8_t *) blob,
        (uint32_t) offsetof(visionFlashBlobStruct, crc));
}

static void sanitizeCopy(const visionParamsStruct *source,
    visionParamsStruct *sanitized)
{
    visionParamsStruct old = visionParams;
    visionParams = *source;
    visionParamsClamp();
    *sanitized = visionParams;
    visionParams = old;
}

static visionParamsSlotStatus mapStatus(paramSlotStatus status)
{
    return (status == PARAM_SLOT_OK) ? VISION_PARAMS_SLOT_OK :
        VISION_PARAMS_SLOT_ERROR;
}

void visionParamsLoad(void)
{
    visionFlashBlobStruct defaults;
    visionFlashBlobStruct stored;
    uint8_t epochMask;

    visionParamsLoadDefaults();
    visionParamsClamp();
    encodeBlob(&visionParams, &defaults);
    flash_init();
    epochMask = schemaEpochMask();
    if ((epochMask == 0u) && (eraseLegacyParamAssets() == 0u))
    {
        g_slotReady = 0u;
        visionParamsApply();
        return;
    }
    g_slotReady = (uint8_t) (paramSlotStoreInit(&g_slotStore,
        sizeof(defaults), visionFlashBlobIsValidRaw, &defaults) == PARAM_SLOT_OK);
    if (g_slotReady != 0u)
    {
        if ((epochMask & 1u) == 0u)
            (void) commitSchemaEpochPage(VISION_FLASH_EPOCH_PAGE_A);
        if ((epochMask & 2u) == 0u)
            (void) commitSchemaEpochPage(VISION_FLASH_EPOCH_PAGE_B);
        /* 任一有效epoch已足以证明当前布局；另一副本只做可用性修复。 */
        if (schemaEpochMask() == 0u) g_slotReady = 0u;
    }
    if (g_slotReady != 0u)
    {
        if (paramSlotStoreReadRuntime(&g_slotStore, &stored,
                sizeof(stored)) == PARAM_SLOT_OK)
        {
            visionParams = stored.param;
            visionParamsClamp();
        }
    }
    visionParamsApply();
}

void visionParamsSave(void)
{
    visionParamsClamp();
    (void) visionParamsSaveRuntime(&visionParams);
}

void visionParamsRestoreDefaults(void)
{
    (void) visionParamsRestoreActiveSlotDefaults();
}

uint8_t visionParamsGetActiveSlot(void)
{
    return (g_slotReady != 0u) ? paramSlotStoreGetActive(&g_slotStore) : 0u;
}

visionParamsSlotStatus visionParamsReadSlot(uint8_t slot,
    visionParamsStruct *params, visionParamsSlotMeta *meta)
{
    visionFlashBlobStruct blob;
    paramSlotMeta raw;
    if ((g_slotReady == 0u) || (params == NULL) ||
        (paramSlotStoreRead(&g_slotStore, slot, &blob, sizeof(blob)) != PARAM_SLOT_OK))
        return VISION_PARAMS_SLOT_ERROR;
    sanitizeCopy(&blob.param, params);
    if (meta != NULL)
    {
        if (paramSlotStoreGetMeta(&g_slotStore, slot, &raw) != PARAM_SLOT_OK)
            return VISION_PARAMS_SLOT_ERROR;
        memcpy(meta, &raw, sizeof(*meta));
    }
    return VISION_PARAMS_SLOT_OK;
}

visionParamsSlotStatus visionParamsPrepareSlot(uint8_t slot,
    const visionParamsStruct *params, uint32_t transactionId)
{
    visionFlashBlobStruct blob;
    visionParamsStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return VISION_PARAMS_SLOT_ERROR;
    sanitizeCopy(params, &sanitized);
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStorePrepare(&g_slotStore, slot, &blob,
        sizeof(blob), transactionId));
}

visionParamsSlotStatus visionParamsCommitPreparedSlot(uint8_t slot,
    uint32_t transactionId, uint8_t activate)
{
    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreCommit(&g_slotStore, slot,
        transactionId, activate));
}

visionParamsSlotStatus visionParamsAbortPreparedSlot(uint32_t transactionId)
{
    paramSlotPendingInfo pending;
    paramSlotStatus pendingStatus;
    visionParamsStruct candidate;

    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    pendingStatus = paramSlotStoreGetPending(&g_slotStore, &pending);
    if ((pendingStatus != PARAM_SLOT_OK) &&
        (pendingStatus != PARAM_SLOT_EMPTY)) return VISION_PARAMS_SLOT_ERROR;
    if ((pendingStatus == PARAM_SLOT_OK) && (pending.valid != 0u) &&
        (pending.active != 0u) &&
        ((pending.activationOnly != 0u) ||
         (pending.transactionId != transactionId)))
        return VISION_PARAMS_SLOT_ERROR;
    if ((pendingStatus == PARAM_SLOT_OK) && (pending.valid != 0u) &&
        (pending.active != 0u) && (pending.activationOnly == 0u) &&
        (pending.transactionId == transactionId))
    {
        if (visionParamsReadRuntime(&candidate, NULL) != VISION_PARAMS_SLOT_OK ||
            !visionParamsCommit(&candidate)) return VISION_PARAMS_SLOT_ERROR;
    }
    return mapStatus(paramSlotStoreAbort(&g_slotStore, transactionId));
}

visionParamsSlotStatus visionParamsFinishPreparedSlot(uint32_t transactionId)
{
    paramSlotPendingInfo pending;
    paramSlotStatus pendingStatus;

    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    pendingStatus = paramSlotStoreGetPending(&g_slotStore, &pending);
    if ((pendingStatus != PARAM_SLOT_OK) &&
        (pendingStatus != PARAM_SLOT_EMPTY)) return VISION_PARAMS_SLOT_ERROR;
    if ((pendingStatus == PARAM_SLOT_OK) && (pending.valid != 0u) &&
        (pending.active != 0u) &&
        visionParamsApplyPreparedRuntime(transactionId) != VISION_PARAMS_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreFinish(&g_slotStore, transactionId));
}

visionParamsSlotStatus visionParamsSaveSlot(uint8_t slot,
    const visionParamsStruct *params, uint32_t transactionId)
{
    visionFlashBlobStruct blob;
    visionParamsStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return VISION_PARAMS_SLOT_ERROR;
    sanitizeCopy(params, &sanitized);
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStoreSave(&g_slotStore, slot, &blob,
        sizeof(blob), transactionId, 0u));
}

visionParamsSlotStatus visionParamsActivateSlot(uint8_t slot)
{
    visionParamsStruct candidate;
    if (visionParamsReadSlot(slot, &candidate, NULL) != VISION_PARAMS_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    if (paramSlotStoreSetActive(&g_slotStore, slot) != PARAM_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    if (visionParamsCommit(&candidate) == 0u) return VISION_PARAMS_SLOT_ERROR;
    return VISION_PARAMS_SLOT_OK;
}

visionParamsSlotStatus visionParamsActivatePreparedSlot(uint8_t slot,
    uint32_t transactionId)
{
    visionParamsStruct candidate;
    if (visionParamsReadSlot(slot, &candidate, NULL) != VISION_PARAMS_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    if (paramSlotStoreActivatePrepared(&g_slotStore, slot, transactionId) !=
        PARAM_SLOT_OK) return VISION_PARAMS_SLOT_ERROR;
    return visionParamsCommit(&candidate) ? VISION_PARAMS_SLOT_OK :
        VISION_PARAMS_SLOT_ERROR;
}

visionParamsSlotStatus visionParamsActivateSlotPending(uint8_t slot)
{
    visionParamsStruct candidate;
    if (visionParamsReadSlot(slot, &candidate, NULL) != VISION_PARAMS_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    if (paramSlotStoreSetActivePending(&g_slotStore, slot) != PARAM_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    return visionParamsCommit(&candidate) ? VISION_PARAMS_SLOT_OK : VISION_PARAMS_SLOT_ERROR;
}

visionParamsSlotStatus visionParamsAbortPendingActivation(void)
{
    paramSlotPendingInfo pending;
    visionParamsStruct candidate;
    paramSlotStatus status;
    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    status = paramSlotStoreGetPending(&g_slotStore, &pending);
    if (status == PARAM_SLOT_EMPTY) return VISION_PARAMS_SLOT_OK;
    if (status != PARAM_SLOT_OK || !pending.valid || !pending.activationOnly)
        return VISION_PARAMS_SLOT_ERROR;
    if (pending.active &&
        (visionParamsReadRuntime(&candidate, NULL) != VISION_PARAMS_SLOT_OK ||
         !visionParamsCommit(&candidate))) return VISION_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreAbortPendingActivation(&g_slotStore));
}

visionParamsSlotStatus visionParamsFinishPendingActivation(void)
{
    paramSlotPendingInfo pending;
    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    if (paramSlotStoreGetPending(&g_slotStore, &pending) != PARAM_SLOT_OK ||
        !pending.valid || !pending.active || !pending.activationOnly ||
        visionParamsApplyPreparedRuntime(UINT32_MAX) != VISION_PARAMS_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreFinishPendingActivation(&g_slotStore));
}

visionParamsSlotStatus visionParamsGetPending(visionParamsPendingInfo *pending)
{
    paramSlotPendingInfo raw;
    paramSlotStatus status;
    if ((g_slotReady == 0u) || (pending == NULL))
        return VISION_PARAMS_SLOT_ERROR;
    memset(pending, 0, sizeof(*pending));
    status = paramSlotStoreGetPending(&g_slotStore, &raw);
    if (status == PARAM_SLOT_EMPTY) return VISION_PARAMS_SLOT_OK;
    if (status != PARAM_SLOT_OK) return VISION_PARAMS_SLOT_ERROR;
    pending->transactionId = raw.transactionId;
    pending->slot = raw.slot;
    pending->valid = raw.valid;
    pending->activationOnly = raw.activationOnly;
    pending->active = raw.active;
    return VISION_PARAMS_SLOT_OK;
}

visionParamsSlotStatus visionParamsRestoreActiveSlotDefaults(void)
{
    visionParamsStruct old = visionParams;
    visionParamsStruct defaults;
    visionParamsLoadDefaults();
    defaults = visionParams;
    visionParams = old;
    if (visionParamsSaveRuntime(&defaults) != VISION_PARAMS_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    return visionParamsCommit(&defaults) ? VISION_PARAMS_SLOT_OK :
        VISION_PARAMS_SLOT_ERROR;
}

visionParamsSlotStatus visionParamsReadRuntime(visionParamsStruct *params,
    visionParamsRuntimeMeta *meta)
{
    visionFlashBlobStruct blob;
    paramRuntimeMeta raw;
    if ((g_slotReady == 0u) || (params == NULL) ||
        (paramSlotStoreReadRuntime(&g_slotStore, &blob, sizeof(blob)) !=
            PARAM_SLOT_OK)) return VISION_PARAMS_SLOT_ERROR;
    sanitizeCopy(&blob.param, params);
    if (meta != NULL)
    {
        if (paramSlotStoreGetRuntimeMeta(&g_slotStore, &raw) != PARAM_SLOT_OK)
            return VISION_PARAMS_SLOT_ERROR;
        memset(meta, 0, sizeof(*meta));
        meta->valid = raw.valid;
        meta->bank = raw.bank;
        meta->pending = raw.pending;
        meta->sourceSlot = raw.sourceSlot;
        meta->diagnosticFlags = paramSlotStoreRuntimeDefaultsRewritten(&g_slotStore) ?
            VISION_PARAMS_RUNTIME_DIAGNOSTIC_DEFAULTS_REWRITTEN : 0u;
        meta->generation = raw.generation;
        meta->blobCrc = raw.blobCrc;
        meta->transactionId = raw.transactionId;
    }
    return VISION_PARAMS_SLOT_OK;
}

visionParamsSlotStatus visionParamsInspectSlot(uint8_t slot,
    visionParamsLibraryMeta *meta)
{
    paramSlotMeta raw;
    visionFlashBlobStruct blob;
    paramSlotStatus status;
    if ((g_slotReady == 0u) || (meta == NULL))
        return VISION_PARAMS_SLOT_ERROR;
    memset(meta, 0, sizeof(*meta));
    status = paramSlotStoreGetMeta(&g_slotStore, slot, &raw);
    if (status == PARAM_SLOT_EMPTY)
    {
        meta->state = VISION_PARAMS_LIBRARY_EMPTY;
        return VISION_PARAMS_SLOT_OK;
    }
    if (status != PARAM_SLOT_OK) return VISION_PARAMS_SLOT_ERROR;
    meta->bank = raw.bank;
    meta->generation = raw.generation;
    meta->blobCrc = raw.blobCrc;
    meta->transactionId = raw.transactionId;
    status = paramSlotStoreRead(&g_slotStore, slot, &blob, sizeof(blob));
    if (status == PARAM_SLOT_OK) meta->state = VISION_PARAMS_LIBRARY_VALID;
    else if ((status == PARAM_SLOT_INVALID) ||
        (status == PARAM_SLOT_VERIFY_FAILED))
        meta->state = VISION_PARAMS_LIBRARY_INVALID;
    else return VISION_PARAMS_SLOT_ERROR;
    return VISION_PARAMS_SLOT_OK;
}

visionParamsSlotStatus visionParamsGetRuntimeMeta(
    visionParamsRuntimeMeta *meta)
{
    paramRuntimeMeta raw;
    if ((g_slotReady == 0u) || (meta == NULL) ||
        (paramSlotStoreGetRuntimeMeta(&g_slotStore, &raw) != PARAM_SLOT_OK))
        return VISION_PARAMS_SLOT_ERROR;
    memset(meta, 0, sizeof(*meta));
    meta->valid = raw.valid;
    meta->bank = raw.bank;
    meta->pending = raw.pending;
    meta->sourceSlot = raw.sourceSlot;
    meta->diagnosticFlags = paramSlotStoreRuntimeDefaultsRewritten(&g_slotStore) ?
        VISION_PARAMS_RUNTIME_DIAGNOSTIC_DEFAULTS_REWRITTEN : 0u;
    meta->generation = raw.generation;
    meta->blobCrc = raw.blobCrc;
    meta->transactionId = raw.transactionId;
    return VISION_PARAMS_SLOT_OK;
}

visionParamsSlotStatus visionParamsSaveRuntime(
    const visionParamsStruct *params)
{
    visionFlashBlobStruct blob;
    visionParamsStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return VISION_PARAMS_SLOT_ERROR;
    sanitizeCopy(params, &sanitized);
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStoreSaveRuntime(&g_slotStore, &blob,
        sizeof(blob)));
}

visionParamsSlotStatus visionParamsPrepareRuntime(
    const visionParamsStruct *params, uint32_t transactionId,
    uint8_t sourceSlot)
{
    visionFlashBlobStruct blob;
    visionParamsStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return VISION_PARAMS_SLOT_ERROR;
    sanitizeCopy(params, &sanitized);
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStorePrepareRuntime(&g_slotStore, &blob,
        sizeof(blob), transactionId, sourceSlot));
}

visionParamsSlotStatus visionParamsPrepareRuntimeFromSlot(uint8_t slot,
    uint32_t transactionId)
{
    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStorePrepareRuntimeFromSlot(&g_slotStore,
        slot, transactionId));
}

visionParamsSlotStatus visionParamsApplyPreparedRuntime(
    uint32_t transactionId)
{
    visionFlashBlobStruct blob;
    visionParamsStruct candidate;
    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    if (paramSlotStoreReadPreparedRuntime(&g_slotStore, transactionId,
        &blob, sizeof(blob)) != PARAM_SLOT_OK)
        return VISION_PARAMS_SLOT_ERROR;
    sanitizeCopy(&blob.param, &candidate);
    return visionParamsCommit(&candidate) ? VISION_PARAMS_SLOT_OK :
        VISION_PARAMS_SLOT_ERROR;
}

visionParamsSlotStatus visionParamsCommitRuntime(uint32_t transactionId)
{
    if (g_slotReady == 0u) return VISION_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreCommitRuntime(&g_slotStore,
        transactionId));
}
