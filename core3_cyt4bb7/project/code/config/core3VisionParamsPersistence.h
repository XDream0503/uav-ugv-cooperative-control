#ifndef CORE3_VISION_PARAMS_PERSISTENCE_H
#define CORE3_VISION_PARAMS_PERSISTENCE_H

#include "core3VisionParamsStorage.h"

typedef struct
{
    core3VisionParamsLoadStatus lastLoad;
    core3VisionParamsSaveStatus lastSave;
    uint32_t writeVerifyFailures;
    core3VisionParamsLoadStatus libraryLoad;
    core3VisionParamsLoadStatus runtimeLoad;
    uint8_t runtimeDefaultsRewritten;
} core3VisionParamsPersistenceStatus;

#define CORE3_VISION_PARAMS_SLOT_COUNT (5u)

typedef struct
{
    uint32_t generation;
    uint32_t transactionId;
    uint8_t valid;
    uint8_t active;
    uint8_t legacy;
} core3VisionParamsSlotMeta;

typedef struct
{
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
    uint8_t sourceSlot;
    uint8_t valid;
    uint8_t pending;
    uint8_t bank;
} core3VisionParamsRuntimeMeta;

#define CORE3_VISION_PARAMS_LIBRARY_EMPTY   (0u)
#define CORE3_VISION_PARAMS_LIBRARY_VALID   (1u)
#define CORE3_VISION_PARAMS_LIBRARY_INVALID (2u)
typedef struct
{
    uint8_t state;
    uint8_t bank;
    uint16_t reserved;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} core3VisionParamsLibraryMeta;

core3VisionParamsLoadStatus core3VisionParamsFlashLoad(
    core3VisionParamsStruct *params);
core3VisionParamsSaveStatus core3VisionParamsFlashSave(
    const core3VisionParamsStruct *params);
core3VisionParamsLoadStatus core3VisionParamsFlashReadRuntime(
    core3VisionParamsStruct *params);
core3VisionParamsLoadStatus core3VisionParamsFlashGetRuntimeMeta(
    core3VisionParamsRuntimeMeta *meta);
core3VisionParamsSaveStatus core3VisionParamsFlashSaveRuntime(
    const core3VisionParamsStruct *params);
core3VisionParamsSaveStatus core3VisionParamsFlashPrepareRuntime(
    const core3VisionParamsStruct *params,
    uint32_t transactionId,
    uint8_t sourceSlot);
core3VisionParamsSaveStatus core3VisionParamsFlashPrepareRuntimeFromSlot(
    uint8_t slot,
    uint32_t transactionId);
core3VisionParamsSaveStatus core3VisionParamsFlashApplyPreparedRuntime(
    uint32_t transactionId);
core3VisionParamsSaveStatus core3VisionParamsFlashCommitRuntime(
    uint32_t transactionId);
core3VisionParamsLoadStatus core3VisionParamsFlashReadSlot(uint8_t slot,
    core3VisionParamsStruct *params,
    core3VisionParamsSlotMeta *meta);
core3VisionParamsLoadStatus core3VisionParamsFlashInspectSlot(uint8_t slot,
    core3VisionParamsLibraryMeta *meta);
core3VisionParamsSaveStatus core3VisionParamsFlashSaveSlot(uint8_t slot,
    const core3VisionParamsStruct *params,
    uint32_t transactionId);
core3VisionParamsSaveStatus core3VisionParamsFlashPrepareSlot(uint8_t slot,
    const core3VisionParamsStruct *params,
    uint32_t transactionId);
core3VisionParamsSaveStatus core3VisionParamsFlashCommitPrepared(uint8_t slot,
    uint32_t transactionId);
core3VisionParamsSaveStatus core3VisionParamsFlashAbortTransaction(
    uint32_t transactionId);
core3VisionParamsSaveStatus core3VisionParamsFlashFinishTransaction(uint32_t transactionId);
core3VisionParamsLoadStatus core3VisionParamsFlashActivateSlot(uint8_t slot,
    core3VisionParamsStruct *params);
core3VisionParamsLoadStatus core3VisionParamsFlashActivatePrepared(uint8_t slot,
    uint32_t transactionId, core3VisionParamsStruct *params);
core3VisionParamsLoadStatus core3VisionParamsFlashActivateSlotPending(uint8_t slot,
    core3VisionParamsStruct *params);
core3VisionParamsLoadStatus core3VisionParamsFlashAbortPendingActivation(
    core3VisionParamsStruct *params);
core3VisionParamsSaveStatus core3VisionParamsFlashFinishPendingActivation(void);
uint8_t core3VisionParamsFlashGetActiveSlot(void);
uint8_t core3VisionParamsFlashMutationPending(void);
void core3VisionParamsPersistenceGetStatus(
    core3VisionParamsPersistenceStatus *status);

#endif /* CORE3_VISION_PARAMS_PERSISTENCE_H */
