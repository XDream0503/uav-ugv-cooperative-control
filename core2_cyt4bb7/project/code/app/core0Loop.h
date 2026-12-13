#ifndef _CORE0LOOP_H_
#define _CORE0LOOP_H_

#include <stdint.h>

#include "chassisParams.h"
#include "paramSyncGlobal.h"

void processInit(void);
void pitProcess0(void);
void pitProcess1(void);
void whileProcess(void);

/* 菜单一次提交完整 working copy；动态字段同拍应用，控制器结构参数在安全态重建。 */
uint8_t core2RuntimeSubmitParams(const chassisParamStruct *candidate);
uint8_t core2RuntimeParamsApplyReady(void);
uint8_t core2RuntimeParamsApplied(void);
uint8_t core2RuntimeRequestSave(void);
uint8_t core2RuntimeRequestFactoryReset(void);
uint8_t core2RuntimeRequestGlobalParamAction(uint8_t action, uint8_t slot);

typedef enum
{
    CORE2_PARAM_GLOBAL_IDLE = 0u,
    CORE2_PARAM_GLOBAL_QUEUED,
    CORE2_PARAM_GLOBAL_PROGRESS,
    CORE2_PARAM_GLOBAL_SUCCESS,
    CORE2_PARAM_GLOBAL_FAILED
} core2ParamGlobalUiState;

typedef struct
{
    uint8_t state;
    uint8_t phase;
    uint8_t target;
    uint8_t error;
    uint8_t action;
    uint8_t slot;
    uint8_t slotUiState;
    uint8_t reserved;
    uint32_t eventSequence;
} core2ParamGlobalUiSnapshot;

static inline uint8_t core2ParamGlobalUiObserve(
    const paramSyncGlobalState *state,
    const paramSyncGlobalRequest *request,
    uint8_t *requestPending,
    core2ParamGlobalUiSnapshot *ui)
{
    if (state == 0 || request == 0 || requestPending == 0 || ui == 0 ||
        *requestPending == 0u ||
        paramSyncGlobalStateIsValid(state) == 0u ||
        paramSyncGlobalStateMatchesRequest(state, request) == 0u) return 0u;
    ui->phase = state->phase;
    ui->target = state->target;
    ui->error = state->error;
    ui->action = request->action;
    ui->slot = request->slot;
    if ((state->flags & PARAM_SYNC_GLOBAL_FLAG_TERMINAL) != 0u)
    {
        ui->state = ((state->flags & PARAM_SYNC_GLOBAL_FLAG_OK) != 0u) ?
            CORE2_PARAM_GLOBAL_SUCCESS : CORE2_PARAM_GLOBAL_FAILED;
        if (request->action == PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
            ui->slotUiState = (ui->state == CORE2_PARAM_GLOBAL_SUCCESS) ?
                paramSyncGlobalClassifySlotSummary(state->transactionId) :
                PARAM_SYNC_SLOT_UI_UNAVAILABLE;
        *requestPending = 0u;
        return 1u;
    }
    if ((state->flags & PARAM_SYNC_GLOBAL_FLAG_BUSY) != 0u)
    {
        ui->state = CORE2_PARAM_GLOBAL_PROGRESS;
        return 1u;
    }
    return 0u;
}

static inline uint8_t core2ParamGlobalUiCancel(uint8_t *requestPending,
    core2ParamGlobalUiSnapshot *ui, uint8_t error)
{
    if (requestPending == 0 || ui == 0 || *requestPending == 0u) return 0u;
    *requestPending = 0u;
    ui->state = CORE2_PARAM_GLOBAL_FAILED;
    ui->phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
    ui->target = 2u;
    ui->error = error;
    return 1u;
}

static inline uint8_t core2ParamGlobalRequestCancellationReason(
    const paramSyncGlobalState *state, uint8_t stateValid,
    const paramSyncGlobalRequest *request, uint32_t coordinatorBootGeneration)
{
    if (state == 0 || request == 0 || stateValid == 0u ||
        paramSyncGlobalStateIsValid(state) == 0u)
        return PARAM_SYNC_GLOBAL_ERROR_ROUTE;
    if (coordinatorBootGeneration == 0u ||
        state->coordinatorBootGeneration != coordinatorBootGeneration)
        return PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART;
    if (paramSyncGlobalStateReady(state) != 0u ||
        paramSyncGlobalStateMatchesRequest(state, request) != 0u)
        return PARAM_SYNC_GLOBAL_ERROR_NONE;
    if ((state->flags & PARAM_SYNC_GLOBAL_FLAG_RECOVERY) != 0u)
        return PARAM_SYNC_GLOBAL_ERROR_RECOVERY;
    return PARAM_SYNC_GLOBAL_ERROR_BUSY;
}

void core2RuntimeGetParamGlobalUi(core2ParamGlobalUiSnapshot *out);

typedef struct
{
    uint32_t seq;
    uint8_t valid;
    uint8_t runState;   /* 0=WAIT 1=485 2=LoRa linked 3=LoRa standalone */
    uint8_t standalone;
    uint8_t core1LinkReady;
    uint8_t core0ViaCore1Ready;
    uint8_t commandFresh;
    uint8_t enabled;
    uint8_t estop;
    uint8_t launched;
    uint8_t rejoin;
} core2RuntimeSnapshotStruct;

void core2RuntimeGetSnapshot(core2RuntimeSnapshotStruct *out);

#endif
