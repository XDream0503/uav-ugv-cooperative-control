#ifndef PARAM_SLOT_STORE_H
#define PARAM_SLOT_STORE_H

#include <stdint.h>

#define PARAM_SLOT_COUNT (5u)
#define PARAM_SLOT_FIRST (1u)
#define PARAM_SLOT_LAST  (5u)

typedef enum
{
    PARAM_SLOT_OK = 0,
    PARAM_SLOT_BAD_ARGUMENT,
    PARAM_SLOT_EMPTY,
    PARAM_SLOT_INVALID,
    PARAM_SLOT_IO_FAILED,
    PARAM_SLOT_VERIFY_FAILED,
    PARAM_SLOT_NO_PREPARE,
    PARAM_SLOT_TRANSACTION_MISMATCH
} paramSlotStatus;

typedef uint8_t (*paramSlotBlobValidator)(const void *blob, uint32_t blobBytes);

typedef struct
{
    uint8_t slot;
    uint8_t valid;
    uint8_t active;
    uint8_t bank;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} paramSlotMeta;

typedef struct
{
    uint32_t transactionId;
    uint8_t slot;
    uint8_t valid;
    uint8_t activationOnly;
    uint8_t active;
} paramSlotPendingInfo;

typedef struct
{
    uint8_t valid;
    uint8_t bank;
    uint8_t pending;
    uint8_t sourceSlot;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} paramRuntimeMeta;

typedef struct
{
    uint32_t blobBytes;
    paramSlotBlobValidator validate;
    uint8_t initialized;
    uint8_t stagedValid;
    uint8_t stagedCommitted;
    uint8_t selectorUncertain;
    uint8_t runtimeInitialized;
    uint8_t runtimeStagedValid;
    uint8_t runtimeStagedCommitted;
    uint8_t runtimeSelectorUncertain;
    uint8_t runtimeDefaultsRewritten;
    uint8_t stagedSlot;
    uint8_t stagedBank;
    uint8_t runtimeStagedBank;
    uint8_t runtimeStagedSourceSlot;
    uint32_t stagedGeneration;
    uint32_t stagedBlobCrc;
    uint32_t stagedTransactionId;
    uint32_t runtimeStagedGeneration;
    uint32_t runtimeStagedBlobCrc;
    uint32_t runtimeStagedTransactionId;
    uint8_t rollbackSelectorBytes[96u];
    uint8_t selectorBytes[96u];
    uint8_t runtimeSelectorBytes[64u];
} paramSlotStore;

paramSlotStatus paramSlotStoreInit(paramSlotStore *store,
    uint32_t blobBytes,
    paramSlotBlobValidator validate,
    const void *defaultBlob);
paramSlotStatus paramSlotStoreGetMeta(const paramSlotStore *store,
    uint8_t slot,
    paramSlotMeta *meta);
paramSlotStatus paramSlotStoreRead(const paramSlotStore *store,
    uint8_t slot,
    void *blob,
    uint32_t blobBytes);
paramSlotStatus paramSlotStoreReadRuntime(const paramSlotStore *store,
    void *blob,
    uint32_t blobBytes);
paramSlotStatus paramSlotStoreReadPreparedRuntime(paramSlotStore *store,
    uint32_t transactionId,
    void *blob,
    uint32_t blobBytes);
paramSlotStatus paramSlotStoreSaveRuntime(paramSlotStore *store,
    const void *blob,
    uint32_t blobBytes);
paramSlotStatus paramSlotStorePrepareRuntime(paramSlotStore *store,
    const void *blob,
    uint32_t blobBytes,
    uint32_t transactionId,
    uint8_t sourceSlot);
paramSlotStatus paramSlotStorePrepareRuntimeFromSlot(paramSlotStore *store,
    uint8_t slot,
    uint32_t transactionId);
paramSlotStatus paramSlotStoreCommitRuntime(paramSlotStore *store,
    uint32_t transactionId);
paramSlotStatus paramSlotStoreGetRuntimeMeta(const paramSlotStore *store,
    paramRuntimeMeta *meta);
uint8_t paramSlotStoreRuntimeDefaultsRewritten(const paramSlotStore *store);
paramSlotStatus paramSlotStorePrepare(paramSlotStore *store,
    uint8_t slot,
    const void *blob,
    uint32_t blobBytes,
    uint32_t transactionId);
paramSlotStatus paramSlotStoreCommit(paramSlotStore *store,
    uint8_t slot,
    uint32_t transactionId,
    uint8_t activate);
paramSlotStatus paramSlotStoreSave(paramSlotStore *store,
    uint8_t slot,
    const void *blob,
    uint32_t blobBytes,
    uint32_t transactionId,
    uint8_t activate);
paramSlotStatus paramSlotStoreSetActive(paramSlotStore *store, uint8_t slot);
paramSlotStatus paramSlotStoreActivatePrepared(paramSlotStore *store,
    uint8_t slot, uint32_t transactionId);
paramSlotStatus paramSlotStoreSetActivePending(paramSlotStore *store, uint8_t slot);
paramSlotStatus paramSlotStoreAbortPendingActivation(paramSlotStore *store);
paramSlotStatus paramSlotStoreFinishPendingActivation(paramSlotStore *store);
paramSlotStatus paramSlotStoreAbort(paramSlotStore *store, uint32_t transactionId);
paramSlotStatus paramSlotStoreFinish(paramSlotStore *store, uint32_t transactionId);
paramSlotStatus paramSlotStoreGetPending(const paramSlotStore *store,
    paramSlotPendingInfo *pending);
uint8_t paramSlotStoreGetActive(const paramSlotStore *store);

#endif
