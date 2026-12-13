#ifndef PARAM_SYNC_PLATFORM_POLICY_H
#define PARAM_SYNC_PLATFORM_POLICY_H

#include <stdint.h>
#include <string.h>

#include "coreDataTransfer.h"

#define CORE1_PARAM_SYNC_OBSERVER_TARGET_FRESH_MS (600u)

typedef struct
{
    uint32_t producerBootGeneration;
    uint32_t publishSequence;
    uint32_t peerSession;
    uint32_t lastAdvanceMs;
    uint8_t primed;
    uint8_t ready;
} core1ParamSyncObserverBridgeCache;

static inline void core1ParamSyncObserverBridgeReset(
    core1ParamSyncObserverBridgeCache *cache)
{
    if (cache != 0) memset(cache, 0, sizeof(*cache));
}

static inline uint8_t core1ParamSyncObserverBridgeAccept(
    core1ParamSyncObserverBridgeCache *cache,
    const core1ParamObserverBridgeStruct *bridge, uint32_t nowMs)
{
    if (cache == 0 || bridge == 0 ||
        coreDataParamObserverBridgeIsValid(bridge) == 0u)
    {
        return 0u;
    }
    if (cache->primed != 0u &&
        cache->producerBootGeneration == bridge->producerBootGeneration &&
        cache->peerSession == bridge->peerSession &&
        (int32_t) (bridge->publishSequence - cache->publishSequence) <= 0)
    {
        return 0u;
    }
    if (cache->primed == 0u ||
        cache->producerBootGeneration != bridge->producerBootGeneration ||
        cache->peerSession != bridge->peerSession)
    {
        core1ParamSyncObserverBridgeReset(cache);
    }
    cache->producerBootGeneration = bridge->producerBootGeneration;
    cache->publishSequence = bridge->publishSequence;
    cache->peerSession = bridge->peerSession;
    cache->lastAdvanceMs = nowMs;
    cache->primed = 1u;
    cache->ready = (uint8_t) ((bridge->flags &
        CORE1_PARAM_OBSERVER_FLAG_READY) != 0u);
    return 1u;
}

static inline void core1ParamSyncObserverBridgeExpire(
    core1ParamSyncObserverBridgeCache *cache, uint32_t nowMs)
{
    if (cache == 0 || cache->primed == 0u ||
        (uint32_t) (nowMs - cache->lastAdvanceMs) <
            CORE1_PARAM_SYNC_OBSERVER_TARGET_FRESH_MS)
    {
        return;
    }
    cache->ready = 0u;
}

static inline uint8_t core1ParamSyncObserverBridgeReady(
    const core1ParamSyncObserverBridgeCache *cache, uint32_t nowMs)
{
    return (uint8_t) (cache != 0 && cache->primed != 0u &&
        cache->ready != 0u &&
        (uint32_t) (nowMs - cache->lastAdvanceMs) <
            CORE1_PARAM_SYNC_OBSERVER_TARGET_FRESH_MS);
}

static inline void core1ParamSyncObserverBridgePoll(
    core1ParamSyncObserverBridgeCache *cache,
    const core1ParamObserverBridgeStruct *bridge, uint32_t nowMs)
{
    if (cache == 0) return;
    if (bridge != 0)
        (void) core1ParamSyncObserverBridgeAccept(cache, bridge, nowMs);
    core1ParamSyncObserverBridgeExpire(cache, nowMs);
}

#endif
