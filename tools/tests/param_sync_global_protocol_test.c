#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../../core1_cyt4bb7/project/code/comm/paramSyncGlobal.h"

static paramSyncGlobalRequest validRequest(void)
{
    paramSyncGlobalRequest request;
    memset(&request, 0, sizeof(request));
    request.producerBootGeneration = 11u;
    request.sequence = 7u;
    request.origin = 2u;
    request.action = PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY;
    request.slot = 3u;
    return request;
}

static paramSyncGlobalState idleState(uint8_t phase, uint8_t flags)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 31u;
    state.sequence = 9u;
    state.origin = 0xFFu;
    state.phase = phase;
    state.target = 0xFFu;
    state.flags = flags;
    return state;
}

static paramSyncGlobalState progressState(void)
{
    paramSyncGlobalState state = idleState(
        PARAM_SYNC_GLOBAL_PHASE_REQUESTED, PARAM_SYNC_GLOBAL_FLAG_BUSY);
    state.requestBootGeneration = 11u;
    state.requestSequence = 7u;
    state.transactionId = 0x12345678u;
    state.origin = 2u;
    state.action = PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY;
    state.slot = 3u;
    state.target = 0u;
    return state;
}

static void testRequests(void)
{
    paramSyncGlobalRequest request = validRequest();
    uint8_t encoded[12];
    paramSyncGlobalRequest decoded;
    assert(paramSyncGlobalRequestIsValid(&request) != 0u);
    paramSyncGlobalEncodeRequest(&request, encoded);
    assert(paramSyncGlobalDecodeRequest(encoded, &decoded) != 0u);
    assert(memcmp(&decoded, &request, sizeof(request)) == 0);

    request.reserved = 1u;
    assert(paramSyncGlobalRequestIsValid(&request) == 0u);
    request = validRequest(); request.origin = 5u;
    assert(paramSyncGlobalRequestIsValid(&request) == 0u);
    request = validRequest(); request.action = PARAM_SYNC_GLOBAL_ACTION_NONE;
    assert(paramSyncGlobalRequestIsValid(&request) == 0u);
    request = validRequest(); request.action = 4u;
    assert(paramSyncGlobalRequestIsValid(&request) == 0u);
    request = validRequest(); request.slot = 0u;
    assert(paramSyncGlobalRequestIsValid(&request) == 0u);
    request = validRequest(); request.slot = 6u;
    assert(paramSyncGlobalRequestIsValid(&request) == 0u);
    request = validRequest(); request.action =
        PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY;
    assert(paramSyncGlobalRequestIsValid(&request) != 0u);
    request.producerBootGeneration = 0u;
    assert(paramSyncGlobalRequestIsValid(&request) == 0u);
}

static void testIdleAndRecoveryStates(void)
{
    paramSyncGlobalState state = idleState(
        PARAM_SYNC_GLOBAL_PHASE_UNINITIALIZED, 0u);
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    assert(paramSyncGlobalStateReady(&state) == 0u);
    assert(paramSyncGlobalStateRuntimeReady(&state) == 0u);

    state.flags = PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY;
    state.readyMask = 0x07u;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    assert(paramSyncGlobalStateReady(&state) == 0u);
    assert(paramSyncGlobalStateRuntimeReady(&state) != 0u);

    state.phase = PARAM_SYNC_GLOBAL_PHASE_READY;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_READY |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    assert(paramSyncGlobalStateReady(&state) != 0u);
    state.readyMask = 0x0Fu;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = idleState(PARAM_SYNC_GLOBAL_PHASE_READY,
        PARAM_SYNC_GLOBAL_FLAG_READY | PARAM_SYNC_GLOBAL_FLAG_TERMINAL);
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);

    state = idleState(PARAM_SYNC_GLOBAL_PHASE_RECOVERING,
        PARAM_SYNC_GLOBAL_FLAG_BUSY | PARAM_SYNC_GLOBAL_FLAG_RECOVERY);
    state.transactionId = 0xA5A5u;
    state.error = PARAM_SYNC_GLOBAL_ERROR_RECOVERY;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    state.target = 0u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = idleState(PARAM_SYNC_GLOBAL_PHASE_RECOVERING,
        PARAM_SYNC_GLOBAL_FLAG_BUSY);
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
}

static void testProgressAndTerminalStates(void)
{
    paramSyncGlobalRequest request = validRequest();
    paramSyncGlobalState state = progressState();
    uint8_t encoded[28];
    paramSyncGlobalState decoded;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    assert(paramSyncGlobalStateMatchesRequest(&state, &request) != 0u);
    state.target = 0xFFu;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    state.target = 4u;
    state.error = PARAM_SYNC_GLOBAL_ERROR_STORAGE;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);

    state = progressState(); state.phase = 13u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.target = 5u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.error = 9u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.readyMask = 0x20u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.flags |= 0x80u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.flags |= PARAM_SYNC_GLOBAL_FLAG_OK;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.origin = 5u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.action = 4u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.slot = 0u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.requestSequence = 0u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state = progressState(); state.transactionId = 0u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);

    state = progressState();
    state.phase = PARAM_SYNC_GLOBAL_PHASE_SUCCEEDED;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_TERMINAL | PARAM_SYNC_GLOBAL_FLAG_OK;
    state.target = 0xFFu;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    paramSyncGlobalEncodeState(&state, encoded);
    assert(paramSyncGlobalDecodeState(encoded, &decoded) != 0u);
    assert(memcmp(&decoded, &state, sizeof(state)) == 0);
    state.target = 1u;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state.target = 0xFFu; state.error = PARAM_SYNC_GLOBAL_ERROR_STORAGE;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);

    state = progressState();
    state.phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_TERMINAL;
    state.target = 3u;
    state.error = PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    state.error = PARAM_SYNC_GLOBAL_ERROR_NONE;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);
    state.error = PARAM_SYNC_GLOBAL_ERROR_STORAGE;
    state.flags |= PARAM_SYNC_GLOBAL_FLAG_OK;
    assert(paramSyncGlobalStateIsValid(&state) == 0u);

    state = progressState(); state.action =
        PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    state = progressState();
    request.sequence++;
    assert(paramSyncGlobalStateMatchesRequest(&state, &request) == 0u);
}

int main(void)
{
    testRequests();
    testIdleAndRecoveryStates();
    testProgressAndTerminalStates();
    puts("param_sync_global_protocol_test: PASS");
    return 0;
}
