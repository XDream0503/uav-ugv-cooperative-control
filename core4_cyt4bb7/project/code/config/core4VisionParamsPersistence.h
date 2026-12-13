#ifndef CORE4_VISION_PARAMS_PERSISTENCE_H
#define CORE4_VISION_PARAMS_PERSISTENCE_H

#include "core4VisionParamsStorage.h"

typedef struct
{
    core4VisionParamsLoadStatus lastLoad;
    core4VisionParamsSaveStatus lastSave;
    uint32_t writeVerifyFailures;
    core4VisionParamsLoadStatus libraryLoad;
    core4VisionParamsLoadStatus runtimeLoad;
    uint8_t runtimeDefaultsRewritten;
} core4VisionParamsPersistenceStatus;

#define CORE4_VISION_PARAMS_SLOT_COUNT (5u)

typedef struct
{
    uint32_t generation;
    uint32_t transactionId;
    uint8_t valid;
    uint8_t active;
    uint8_t legacy;
} core4VisionParamsSlotMeta;

typedef struct
{
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
    uint8_t sourceSlot;
    uint8_t valid;
    uint8_t pending;
    uint8_t bank;
} core4VisionParamsRuntimeMeta;

#define CORE4_VISION_PARAMS_LIBRARY_EMPTY   (0u)
#define CORE4_VISION_PARAMS_LIBRARY_VALID   (1u)
#define CORE4_VISION_PARAMS_LIBRARY_INVALID (2u)
typedef struct
{
    uint8_t state;
    uint8_t bank;
    uint16_t reserved;
    uint32_t generation;
    uint32_t blobCrc;
    uint32_t transactionId;
} core4VisionParamsLibraryMeta;

core4VisionParamsLoadStatus core4VisionParamsFlashLoad(
    core4VisionParamsStruct *params);
core4VisionParamsSaveStatus core4VisionParamsFlashSave(
    const core4VisionParamsStruct *params);
core4VisionParamsLoadStatus core4VisionParamsFlashReadRuntime(
    core4VisionParamsStruct *params);
core4VisionParamsLoadStatus core4VisionParamsFlashGetRuntimeMeta(
    core4VisionParamsRuntimeMeta *meta);
core4VisionParamsSaveStatus core4VisionParamsFlashSaveRuntime(
    const core4VisionParamsStruct *params);
core4VisionParamsSaveStatus core4VisionParamsFlashPrepareRuntime(
    const core4VisionParamsStruct *params,
    uint32_t transactionId,
    uint8_t sourceSlot);
core4VisionParamsSaveStatus core4VisionParamsFlashPrepareRuntimeFromSlot(
    uint8_t slot,
    uint32_t transactionId);
core4VisionParamsSaveStatus core4VisionParamsFlashApplyPreparedRuntime(
    uint32_t transactionId);
core4VisionParamsSaveStatus core4VisionParamsFlashCommitRuntime(
    uint32_t transactionId);
core4VisionParamsLoadStatus core4VisionParamsFlashReadSlot(uint8_t slot,
    core4VisionParamsStruct *params,
    core4VisionParamsSlotMeta *meta);
core4VisionParamsLoadStatus core4VisionParamsFlashInspectSlot(uint8_t slot,
    core4VisionParamsLibraryMeta *meta);
core4VisionParamsSaveStatus core4VisionParamsFlashSaveSlot(uint8_t slot,
    const core4VisionParamsStruct *params,
    uint32_t transactionId);
core4VisionParamsSaveStatus core4VisionParamsFlashPrepareSlot(uint8_t slot,
    const core4VisionParamsStruct *params,
    uint32_t transactionId);
core4VisionParamsSaveStatus core4VisionParamsFlashCommitPrepared(uint8_t slot,
    uint32_t transactionId);
core4VisionParamsSaveStatus core4VisionParamsFlashAbortTransaction(
    uint32_t transactionId);
core4VisionParamsSaveStatus core4VisionParamsFlashFinishTransaction(uint32_t transactionId);
core4VisionParamsLoadStatus core4VisionParamsFlashActivateSlot(uint8_t slot,
    core4VisionParamsStruct *params);
core4VisionParamsLoadStatus core4VisionParamsFlashActivatePrepared(uint8_t slot,
    uint32_t transactionId, core4VisionParamsStruct *params);
core4VisionParamsLoadStatus core4VisionParamsFlashActivateSlotPending(uint8_t slot,
    core4VisionParamsStruct *params);
core4VisionParamsLoadStatus core4VisionParamsFlashAbortPendingActivation(
    core4VisionParamsStruct *params);
core4VisionParamsSaveStatus core4VisionParamsFlashFinishPendingActivation(void);
uint8_t core4VisionParamsFlashGetActiveSlot(void);
uint8_t core4VisionParamsFlashMutationPending(void);
void core4VisionParamsPersistenceGetStatus(
    core4VisionParamsPersistenceStatus *status);

#endif /* CORE4_VISION_PARAMS_PERSISTENCE_H */
