#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "menuInternal.h"
#include "menuKeyRemote.h"
#include "paramSyncGlobal.h"

menuContextStruct menuContext;

static paramSyncGlobalState injectedState;
static uint8_t injectedStateValid;
static paramSyncGlobalRequest capturedRequest;
static uint8_t capturedRequestCount;
static uint8_t mutationLocked;
static uint32_t localBootGeneration;
static uint32_t localTickMs;
static menuKeyStateEnum keyStates[MENU_KEY_COUNT];

uint8_t core1RuntimeParamSlotsSafe(void) { return 1u; }
uint32_t core1RuntimeGetTickMs(void) { return localTickMs; }
uint8_t paramSyncOwnerServiceMutationLocked(void) { return mutationLocked; }
uint32_t coreDataGetPlanBootGeneration(void) { return localBootGeneration; }
menuKeyStateEnum menuKeyGetState(menuKeyIndexEnum key)
{
    return keyStates[key];
}
void menuKeyClear(menuKeyIndexEnum key) { keyStates[key] = MENU_KEY_RELEASE; }
void menuRequestScreenClear(void) {}
void menuRequestFeedback(uint16_t color) { (void) color; }
void menuRequestParamFeedback(uint16_t color, uint8_t action, uint8_t slot)
{ (void) color; (void) action; (void) slot; }
void menuRequestSaveSettings(void) {}
void menuRequestRestoreDefaults(void) {}
void applyVisionLocal(void) {}
uint8_t coreDataTryReadParamGlobalState(paramSyncGlobalState *state)
{
    if (state == NULL || injectedStateValid == 0u) return 0u;
    *state = injectedState;
    injectedStateValid = 0u;
    return 1u;
}
void coreDataWriteParamGlobalRequest(const paramSyncGlobalRequest *request)
{
    capturedRequest = *request;
    capturedRequestCount++;
}

#include "../../core1_cyt4bb7/project/code/app/menuInput.c"

static paramSyncGlobalState readyState(uint32_t sequence)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 0xC101u;
    state.sequence = sequence;
    state.origin = 0xFFu;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_READY;
    state.target = 0xFFu;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_READY |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static paramSyncGlobalState requestState(uint32_t sequence, uint8_t phase,
    uint8_t target, uint8_t error, uint8_t flags)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 0xC101u;
    state.sequence = sequence;
    state.requestBootGeneration = capturedRequest.producerBootGeneration;
    state.requestSequence = capturedRequest.sequence;
    state.transactionId = 0x1234u;
    state.origin = capturedRequest.origin;
    state.action = capturedRequest.action;
    state.slot = capturedRequest.slot;
    state.phase = phase;
    state.target = target;
    state.error = error;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = flags;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static void inject(const paramSyncGlobalState *state)
{
    injectedState = *state;
    injectedStateValid = 1u;
}

int main(void)
{
    menuParamGlobalUiSnapshot ui;
    paramSyncGlobalState state;
    uint32_t firstRequestBoot;

    memset(&menuContext, 0, sizeof(menuContext));
    memset(&capturedRequest, 0, sizeof(capturedRequest));
    capturedRequestCount = 0u;
    mutationLocked = 0u;
    localBootGeneration = 0xC111u;
    localTickMs = 100u;
    menuParamGlobalReset();

    state = readyState(1u); /* 首帧只建立共享区身份基线。 */
    inject(&state);
    assert(tryReadFreshParamGlobalState(&state) == 0u);
    state = readyState(2u);
    inject(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        3u) != 0u);
    menuParamGlobalGetUi(&ui);
    assert(capturedRequestCount == 1u);
    assert(capturedRequest.origin == 1u);
    assert(capturedRequest.producerBootGeneration == localBootGeneration);
    assert(capturedRequest.sequence == 1u);
    firstRequestBoot = capturedRequest.producerBootGeneration;
    assert(ui.state == MENU_PARAM_GLOBAL_QUEUED);

    state = requestState(3u, PARAM_SYNC_GLOBAL_PHASE_APPLYING, 3u,
        PARAM_SYNC_GLOBAL_ERROR_NONE, PARAM_SYNC_GLOBAL_FLAG_BUSY);
    state.requestBootGeneration++;
    inject(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_FAILED);
    assert(ui.target == 1u && ui.error == PARAM_SYNC_GLOBAL_ERROR_BUSY);

    state = readyState(4u);
    inject(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        3u) != 0u);
    assert(capturedRequestCount == 2u);
    assert(capturedRequest.producerBootGeneration == firstRequestBoot);

    state = requestState(5u, PARAM_SYNC_GLOBAL_PHASE_APPLYING, 3u,
        PARAM_SYNC_GLOBAL_ERROR_NONE, PARAM_SYNC_GLOBAL_FLAG_BUSY);
    inject(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_PROGRESS);
    assert(ui.phase == PARAM_SYNC_GLOBAL_PHASE_APPLYING && ui.target == 3u);

    state = requestState(6u, PARAM_SYNC_GLOBAL_PHASE_FAILED, 4u,
        PARAM_SYNC_GLOBAL_ERROR_STORAGE, PARAM_SYNC_GLOBAL_FLAG_TERMINAL);
    inject(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_FAILED);
    assert(ui.target == 4u && ui.error == PARAM_SYNC_GLOBAL_ERROR_STORAGE);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY,
        5u) == 0u);
    assert(capturedRequestCount == 2u);

    state = readyState(7u);
    inject(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY,
        5u) != 0u);
    menuParamGlobalGetUi(&ui);
    assert(capturedRequestCount == 3u);
    assert(ui.state == MENU_PARAM_GLOBAL_QUEUED);
    state = requestState(8u, PARAM_SYNC_GLOBAL_PHASE_SUCCEEDED, 0xFFu,
        PARAM_SYNC_GLOBAL_ERROR_NONE,
        PARAM_SYNC_GLOBAL_FLAG_TERMINAL | PARAM_SYNC_GLOBAL_FLAG_OK);
    inject(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_SUCCESS);

    state = readyState(9u);
    inject(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        1u) != 0u);
    assert(capturedRequestCount == 4u);
    state = readyState(1u);
    state.coordinatorBootGeneration++;
    inject(&state);
    menuParamGlobalPoll();
    menuParamGlobalGetUi(&ui);
    assert(ui.state == MENU_PARAM_GLOBAL_FAILED);
    assert(ui.target == 1u &&
        ui.error == PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART);

    /* 同一协调器状态下模拟请求方重启：序号回到1，但本地启动代际必须变化。 */
    menuParamGlobalReset();
    paramGlobalRequestSequence = 0u;
    localBootGeneration++;
    state = readyState(1u);
    inject(&state);
    assert(tryReadFreshParamGlobalState(&state) == 0u);
    state = readyState(2u);
    inject(&state);
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        3u) != 0u);
    assert(capturedRequestCount == 5u);
    assert(capturedRequest.sequence == 1u);
    assert(capturedRequest.producerBootGeneration == localBootGeneration);
    assert(capturedRequest.producerBootGeneration != firstRequestBoot);

    /* 重复读同一 READY 不得续鲜；300 ms 不推进后禁止新事务。 */
    menuParamGlobalReset();
    state = readyState(100u);
    inject(&state);
    assert(tryReadFreshParamGlobalState(&state) == 0u);
    state = readyState(101u);
    inject(&state);
    assert(tryReadFreshParamGlobalState(&state) != 0u);
    localTickMs += MENU_PARAM_GLOBAL_STATE_FRESH_MS;
    injectedState = readyState(101u);
    injectedStateValid = 1u;
    assert(requestGlobalParamAction(PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME,
        2u) == 0u);
    assert(capturedRequestCount == 5u);

    /* mutation lock 期间阈值编辑不得修改工作副本或热提交。 */
    memset(keyStates, 0, sizeof(keyStates));
    mutationLocked = 1u;
    menuCurrentState = MENU_THRESH_EDIT;
    cannyLowF = 80.0f;
    keyStates[MENU_KEY_1] = MENU_KEY_SHORT_PRESS;
    handleThreshEditKeys();
    assert(menuCurrentState == MENU_HOME);
    assert(cannyLowF == 80.0f);
    return 0;
}
