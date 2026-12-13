#ifndef MENU_PARAM_SLOTS_H
#define MENU_PARAM_SLOTS_H

#include <stdint.h>

#define MENU_PARAM_SLOT_COUNT      (5u)
#define MENU_PARAM_SLOT_BLOB_BYTES (648u)
#define MENU_PARAM_SLOT_EMPTY      (0u)
#define MENU_PARAM_SLOT_VALID      (1u)
#define MENU_PARAM_SLOT_INVALID    (2u)

typedef struct
{
    uint8_t slot;
    uint8_t valid;
    uint8_t active;
    uint8_t bank;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} menuParamSlotMeta;

typedef struct
{
    uint8_t valid;
    uint8_t bank;
    uint8_t pending;
    uint8_t sourceSlot;
    uint8_t diagnosticFlags;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} menuParamRuntimeMeta;

#define MENU_PARAM_RUNTIME_DIAGNOSTIC_DEFAULTS_REWRITTEN (0x01u)

typedef struct
{
    uint8_t state;
    uint8_t bank;
    uint16_t reserved;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} menuParamLibraryMeta;

uint8_t menuParamSlotsGetActive(void);
uint8_t menuParamSlotsHasPending(void);
uint32_t menuParamSlotsGetActiveBlobCrc(void);
uint32_t menuParamCurrentBlobCrc(void);
uint8_t menuParamRuntimeIsDirty(void);
uint8_t menuParamSlotsGetMeta(uint8_t slot, menuParamSlotMeta *meta);
uint8_t menuParamSlotsInspect(uint8_t slot, menuParamLibraryMeta *meta);
uint8_t menuParamSlotsRead(uint8_t slot, uint8_t *blob, uint32_t blobBytes);
uint8_t menuParamSlotsSaveCurrent(uint8_t slot);
uint8_t menuParamSlotsActivate(uint8_t slot);
uint8_t menuParamSlotsActivatePrepared(uint8_t slot, uint32_t transactionId);
uint8_t menuParamSlotsActivatePending(uint8_t slot);
uint8_t menuParamSlotsAbortPendingActivation(void);
uint8_t menuParamSlotsFinishPendingActivation(void);
uint8_t menuParamSlotsPrepare(uint8_t slot, const uint8_t *blob,
    uint32_t blobBytes, uint32_t transactionId);
uint8_t menuParamSlotsPrepareCurrent(uint8_t slot, uint32_t transactionId);
uint8_t menuParamSlotsCommit(uint8_t slot, uint32_t transactionId);
uint8_t menuParamSlotsAbort(uint32_t transactionId);
uint8_t menuParamSlotsFinish(uint32_t transactionId);
uint8_t menuParamRuntimeRead(uint8_t *blob, uint32_t blobBytes);
uint8_t menuParamRuntimeGetMeta(menuParamRuntimeMeta *meta);
uint8_t menuParamRuntimeSaveCurrent(void);
uint8_t menuParamRuntimePrepare(const uint8_t *blob, uint32_t blobBytes,
    uint32_t transactionId, uint8_t sourceSlot);
uint8_t menuParamRuntimePrepareFromSlot(uint8_t slot,
    uint32_t transactionId);
uint8_t menuParamRuntimeApplyPrepared(uint32_t transactionId);
uint8_t menuParamRuntimeCommit(uint32_t transactionId);

#endif
