#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "coreDataTransfer.h"

extern volatile core1ParamGlobalRequestStruct paramGlobalRequestRegion;
extern volatile core1ParamGlobalStateStruct paramGlobalStateRegion;
extern volatile core1ParamObserverBridgeStruct paramObserver3Region;

void coreDataTestClean(volatile void *address, int32_t size)
{
    (void) address;
    (void) size;
}

void coreDataTestInvalidate(volatile void *address, int32_t size)
{
    (void) address;
    (void) size;
}

void coreDataTestDsb(void)
{
}

int main(void)
{
    paramSyncGlobalRequest request;
    paramSyncGlobalRequest requestReadback;
    paramSyncGlobalState state;
    paramSyncGlobalState stateReadback;
    core1ParamObserverBridgeStruct bridge;
    core1ParamObserverBridgeStruct bridgeReadback;

    memset((void *) &paramGlobalRequestRegion, 0,
        sizeof(paramGlobalRequestRegion));
    memset((void *) &paramGlobalStateRegion, 0,
        sizeof(paramGlobalStateRegion));
    memset((void *) &paramObserver3Region, 0,
        sizeof(paramObserver3Region));

    memset(&request, 0, sizeof(request));
    request.producerBootGeneration = 10u;
    request.sequence = 11u;
    request.origin = 3u;
    request.action = PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME;
    request.slot = 4u;
    coreDataWriteParamGlobalRequest(&request);
    assert(coreDataTryReadParamGlobalRequest(&requestReadback) != 0u);
    assert(memcmp(&request, &requestReadback, sizeof(request)) == 0);

    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 20u;
    state.sequence = 21u;
    state.requestBootGeneration = request.producerBootGeneration;
    state.requestSequence = request.sequence;
    state.transactionId = 22u;
    state.origin = request.origin;
    state.action = request.action;
    state.slot = request.slot;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_LOCKING;
    state.target = 3u;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_BUSY;
    coreDataWriteParamGlobalState(&state);
    assert(coreDataTryReadParamGlobalState(&stateReadback) != 0u);
    assert(memcmp(&state, &stateReadback, sizeof(state)) == 0);

    memset(&bridge, 0, sizeof(bridge));
    bridge.magic = CORE1_PARAM_OBSERVER_MAGIC;
    bridge.producerBootGeneration = 30u;
    bridge.publishSequence = 31u;
    bridge.peerSession = 32u;
    bridge.request = request;
    bridge.source = 3u;
    bridge.flags = CORE1_PARAM_OBSERVER_FLAG_READY |
        CORE1_PARAM_OBSERVER_FLAG_REQUEST_VALID;
    coreDataWriteParamObserverBridge(&bridge);
    assert(coreDataTryReadParamObserverBridge(3u, &bridgeReadback) != 0u);
    assert(memcmp(&bridge, &bridgeReadback, sizeof(bridge)) == 0);

    bridge.flags = CORE1_PARAM_OBSERVER_FLAG_READY;
    assert(coreDataParamObserverBridgeIsValid(&bridge) == 0u);
    memset(&bridge.request, 0, sizeof(bridge.request));
    assert(coreDataParamObserverBridgeIsValid(&bridge) != 0u);
    return 0;
}
