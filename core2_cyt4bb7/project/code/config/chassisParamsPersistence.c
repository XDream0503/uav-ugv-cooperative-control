#include "chassisParams.h"

#include <stddef.h>
#include <string.h>

#include "../../../../core0_cyt4bb7/project/code/util/paramSlotStore.h"
#include "configCore2Build.h"
#include "crc32Ieee.h"

#define CHASSIS_FLASH_MAGIC   (0x4D324B30u)
#define CHASSIS_FLASH_VERSION (9u)

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t payloadBytes;
    chassisParamStruct params;
    uint32_t crc;
} chassisFlashBlobStruct;

typedef char chassisParamV9SizeMustRemain160[(sizeof(chassisParamStruct) == 160u) ? 1 : -1];
typedef char chassisBlobV9SizeMustRemain176[(sizeof(chassisFlashBlobStruct) == 176u) ? 1 : -1];

static paramSlotStore g_slotStore;
static uint8_t g_slotReady;

static void fillRuntimeMeta(chassisParamsRuntimeMeta *meta,
    const paramRuntimeMeta *raw)
{
    memset(meta, 0, sizeof(*meta));
    meta->valid = raw->valid;
    meta->bank = raw->bank;
    meta->pending = raw->pending;
    meta->sourceSlot = raw->sourceSlot;
    meta->generation = raw->generation;
    meta->blobCrc = raw->blobCrc;
    meta->transactionId = raw->transactionId;
    meta->diagnosticFlags = paramSlotStoreRuntimeDefaultsRewritten(
        &g_slotStore);
}

static uint8_t blobValid(const void *data, uint32_t bytes)
{
    const chassisFlashBlobStruct *blob = (const chassisFlashBlobStruct *) data;
    return (uint8_t) ((bytes == sizeof(*blob)) &&
        (blob->magic == CHASSIS_FLASH_MAGIC) &&
        (blob->version == CHASSIS_FLASH_VERSION) &&
        (blob->payloadBytes == sizeof(*blob)) &&
        (crc32IeeeCalc((const uint8_t *) blob,
            (uint32_t) offsetof(chassisFlashBlobStruct, crc)) == blob->crc));
}

static void encodeBlob(const chassisParamStruct *params,
    chassisFlashBlobStruct *blob)
{
    memset(blob, 0, sizeof(*blob));
    blob->magic = CHASSIS_FLASH_MAGIC;
    blob->version = CHASSIS_FLASH_VERSION;
    blob->payloadBytes = sizeof(*blob);
    blob->params = *params;
    blob->crc = crc32IeeeCalc((const uint8_t *) blob,
        (uint32_t) offsetof(chassisFlashBlobStruct, crc));
}

static chassisParamsSlotStatus mapStatus(paramSlotStatus status)
{
    return status == PARAM_SLOT_OK ? CHASSIS_PARAMS_SLOT_OK :
        CHASSIS_PARAMS_SLOT_ERROR;
}

void chassisParamsFlashLoad(chassisParamStruct *params)
{
    chassisFlashBlobStruct defaults;
    chassisFlashBlobStruct stored;
    if (params == NULL) return;
    chassisParamsSanitize(params);
    encodeBlob(params, &defaults);
#if GLOBAL_PARAM_PERSIST_ENABLE
    g_slotReady = (uint8_t) (paramSlotStoreInit(&g_slotStore,
        sizeof(defaults), blobValid, &defaults) == PARAM_SLOT_OK);
    if (g_slotReady != 0u)
    {
        if (paramSlotStoreReadRuntime(&g_slotStore, &stored,
                sizeof(stored)) == PARAM_SLOT_OK)
        {
            *params = stored.params;
            chassisParamsSanitize(params);
        }
    }
#else
    (void) stored;
    g_slotReady = 0u;
#endif
}

void chassisParamsFlashSave(const chassisParamStruct *params)
{
#if GLOBAL_PARAM_PERSIST_ENABLE
    (void) chassisParamsSaveRuntime(params);
#else
    (void) params;
#endif
}

void chassisParamsFlashErase(void)
{
    chassisParamStruct defaults;
    chassisParamsLoadDefaults(&defaults);
    chassisParamsSanitize(&defaults);
    (void) chassisParamsRestoreActiveSlotDefaults(&defaults);
}

uint8_t chassisParamsGetActiveSlot(void)
{
    return (g_slotReady != 0u) ? paramSlotStoreGetActive(&g_slotStore) : 0u;
}

chassisParamsSlotStatus chassisParamsReadSlot(uint8_t slot,
    chassisParamStruct *params, chassisParamsSlotMeta *meta)
{
    chassisFlashBlobStruct blob;
    paramSlotMeta raw;
    if ((g_slotReady == 0u) || (params == NULL) ||
        (paramSlotStoreRead(&g_slotStore, slot, &blob, sizeof(blob)) != PARAM_SLOT_OK))
        return CHASSIS_PARAMS_SLOT_ERROR;
    *params = blob.params;
    chassisParamsSanitize(params);
    if (meta != NULL)
    {
        if (paramSlotStoreGetMeta(&g_slotStore, slot, &raw) != PARAM_SLOT_OK)
            return CHASSIS_PARAMS_SLOT_ERROR;
        memcpy(meta, &raw, sizeof(*meta));
    }
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsPrepareSlot(uint8_t slot,
    const chassisParamStruct *params, uint32_t transactionId)
{
    chassisFlashBlobStruct blob;
    chassisParamStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return CHASSIS_PARAMS_SLOT_ERROR;
    sanitized = *params;
    chassisParamsSanitize(&sanitized);
    if (memcmp(params, &sanitized, sizeof(sanitized)) != 0)
        return CHASSIS_PARAMS_SLOT_ERROR;
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStorePrepare(&g_slotStore, slot, &blob,
        sizeof(blob), transactionId));
}

chassisParamsSlotStatus chassisParamsCommitPreparedSlot(uint8_t slot,
    uint32_t transactionId, uint8_t activate)
{
    return mapStatus(paramSlotStoreCommit(&g_slotStore, slot,
        transactionId, activate));
}

chassisParamsSlotStatus chassisParamsAbortPreparedSlot(uint32_t transactionId)
{
    return mapStatus(paramSlotStoreAbort(&g_slotStore, transactionId));
}

chassisParamsSlotStatus chassisParamsInspectSlot(uint8_t slot,
    chassisParamsLibraryMeta *meta)
{
    paramSlotMeta raw;
    chassisFlashBlobStruct blob;
    paramSlotStatus status;
    if ((g_slotReady == 0u) || (meta == NULL))
        return CHASSIS_PARAMS_SLOT_ERROR;
    memset(meta, 0, sizeof(*meta));
    status = paramSlotStoreGetMeta(&g_slotStore, slot, &raw);
    if (status == PARAM_SLOT_EMPTY)
    {
        meta->state = CHASSIS_PARAMS_LIBRARY_EMPTY;
        return CHASSIS_PARAMS_SLOT_OK;
    }
    if (status != PARAM_SLOT_OK) return CHASSIS_PARAMS_SLOT_ERROR;
    meta->bank = raw.bank;
    meta->generation = raw.generation;
    meta->blobCrc = raw.blobCrc;
    meta->transactionId = raw.transactionId;
    status = paramSlotStoreRead(&g_slotStore, slot, &blob, sizeof(blob));
    if (status == PARAM_SLOT_OK) meta->state = CHASSIS_PARAMS_LIBRARY_VALID;
    else if ((status == PARAM_SLOT_INVALID) ||
        (status == PARAM_SLOT_VERIFY_FAILED))
        meta->state = CHASSIS_PARAMS_LIBRARY_INVALID;
    else return CHASSIS_PARAMS_SLOT_ERROR;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsFinishPreparedSlot(uint32_t transactionId)
{
    return mapStatus(paramSlotStoreFinish(&g_slotStore, transactionId));
}

chassisParamsSlotStatus chassisParamsSaveSlot(uint8_t slot,
    const chassisParamStruct *params, uint32_t transactionId)
{
    chassisFlashBlobStruct blob;
    chassisParamStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return CHASSIS_PARAMS_SLOT_ERROR;
    sanitized = *params;
    chassisParamsSanitize(&sanitized);
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStoreSave(&g_slotStore, slot, &blob,
        sizeof(blob), transactionId, 0u));
}

chassisParamsSlotStatus chassisParamsActivateSlot(uint8_t slot,
    chassisParamStruct *params)
{
    if (chassisParamsReadSlot(slot, params, NULL) != CHASSIS_PARAMS_SLOT_OK)
        return CHASSIS_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreSetActive(&g_slotStore, slot));
}

chassisParamsSlotStatus chassisParamsActivatePreparedSlot(uint8_t slot,
    uint32_t transactionId, chassisParamStruct *params)
{
    if (chassisParamsReadSlot(slot, params, NULL) != CHASSIS_PARAMS_SLOT_OK)
        return CHASSIS_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreActivatePrepared(&g_slotStore, slot,
        transactionId));
}

chassisParamsSlotStatus chassisParamsActivateSlotPending(uint8_t slot,
    chassisParamStruct *params)
{
    if (chassisParamsReadSlot(slot, params, NULL) != CHASSIS_PARAMS_SLOT_OK)
        return CHASSIS_PARAMS_SLOT_ERROR;
    return mapStatus(paramSlotStoreSetActivePending(&g_slotStore, slot));
}

chassisParamsSlotStatus chassisParamsAbortPendingActivation(
    chassisParamStruct *params)
{
    if (params == NULL ||
        paramSlotStoreAbortPendingActivation(&g_slotStore) != PARAM_SLOT_OK)
        return CHASSIS_PARAMS_SLOT_ERROR;
    return chassisParamsReadRuntime(params, NULL);
}

chassisParamsSlotStatus chassisParamsFinishPendingActivation(void)
{
    return mapStatus(paramSlotStoreFinishPendingActivation(&g_slotStore));
}

chassisParamsSlotStatus chassisParamsRestoreActiveSlotDefaults(
    chassisParamStruct *params)
{
    if (params == NULL) return CHASSIS_PARAMS_SLOT_ERROR;
    chassisParamsLoadDefaults(params);
    chassisParamsSanitize(params);
    return chassisParamsSaveRuntime(params);
}

chassisParamsSlotStatus chassisParamsReadRuntime(chassisParamStruct *params,
    chassisParamsRuntimeMeta *meta)
{
    chassisFlashBlobStruct blob;
    paramRuntimeMeta raw;
    if ((g_slotReady == 0u) || (params == NULL) ||
        (paramSlotStoreReadRuntime(&g_slotStore, &blob, sizeof(blob)) !=
            PARAM_SLOT_OK)) return CHASSIS_PARAMS_SLOT_ERROR;
    *params = blob.params;
    chassisParamsSanitize(params);
    if (meta != NULL)
    {
        if (paramSlotStoreGetRuntimeMeta(&g_slotStore, &raw) != PARAM_SLOT_OK)
            return CHASSIS_PARAMS_SLOT_ERROR;
        fillRuntimeMeta(meta, &raw);
    }
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsGetRuntimeMeta(
    chassisParamsRuntimeMeta *meta)
{
    paramRuntimeMeta raw;
    if ((meta == NULL) ||
        (paramSlotStoreGetRuntimeMeta(&g_slotStore, &raw) != PARAM_SLOT_OK))
        return CHASSIS_PARAMS_SLOT_ERROR;
    fillRuntimeMeta(meta, &raw);
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsGetPending(
    chassisParamsPendingInfo *pending)
{
    paramSlotPendingInfo raw;
    paramSlotStatus status;
    if ((g_slotReady == 0u) || (pending == NULL))
        return CHASSIS_PARAMS_SLOT_ERROR;
    memset(pending, 0, sizeof(*pending));
    status = paramSlotStoreGetPending(&g_slotStore, &raw);
    if (status == PARAM_SLOT_EMPTY) return CHASSIS_PARAMS_SLOT_OK;
    if (status != PARAM_SLOT_OK) return CHASSIS_PARAMS_SLOT_ERROR;
    pending->valid = raw.valid;
    pending->active = raw.active;
    pending->activationOnly = raw.activationOnly;
    pending->slot = raw.slot;
    pending->transactionId = raw.transactionId;
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsSaveRuntime(
    const chassisParamStruct *params)
{
    chassisFlashBlobStruct blob;
    chassisParamStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return CHASSIS_PARAMS_SLOT_ERROR;
    sanitized = *params;
    chassisParamsSanitize(&sanitized);
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStoreSaveRuntime(&g_slotStore, &blob,
        sizeof(blob)));
}

chassisParamsSlotStatus chassisParamsPrepareRuntime(
    const chassisParamStruct *params, uint32_t transactionId,
    uint8_t sourceSlot)
{
    chassisFlashBlobStruct blob;
    chassisParamStruct sanitized;
    if ((g_slotReady == 0u) || (params == NULL)) return CHASSIS_PARAMS_SLOT_ERROR;
    sanitized = *params;
    chassisParamsSanitize(&sanitized);
    if (memcmp(params, &sanitized, sizeof(sanitized)) != 0)
        return CHASSIS_PARAMS_SLOT_ERROR;
    encodeBlob(&sanitized, &blob);
    return mapStatus(paramSlotStorePrepareRuntime(&g_slotStore, &blob,
        sizeof(blob), transactionId, sourceSlot));
}

chassisParamsSlotStatus chassisParamsPrepareRuntimeFromSlot(uint8_t slot,
    uint32_t transactionId)
{
    return mapStatus(paramSlotStorePrepareRuntimeFromSlot(&g_slotStore,
        slot, transactionId));
}

chassisParamsSlotStatus chassisParamsApplyPreparedRuntime(
    uint32_t transactionId, chassisParamStruct *candidate)
{
    chassisFlashBlobStruct blob;
    if ((candidate == NULL) ||
        (paramSlotStoreReadPreparedRuntime(&g_slotStore, transactionId,
            &blob, sizeof(blob)) != PARAM_SLOT_OK))
        return CHASSIS_PARAMS_SLOT_ERROR;
    *candidate = blob.params;
    chassisParamsSanitize(candidate);
    return CHASSIS_PARAMS_SLOT_OK;
}

chassisParamsSlotStatus chassisParamsCommitRuntime(uint32_t transactionId)
{
    return mapStatus(paramSlotStoreCommitRuntime(&g_slotStore,
        transactionId));
}
