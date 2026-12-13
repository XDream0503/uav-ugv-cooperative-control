#ifndef PARAM_SYNC_GLOBAL_H
#define PARAM_SYNC_GLOBAL_H

#include <stdint.h>

#define PARAM_SYNC_GLOBAL_TARGET_MASK (0x1Fu)

typedef enum
{
    PARAM_SYNC_GLOBAL_ACTION_NONE = 0u,
    PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY = 1u,
    PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME = 2u,
    PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY = 3u
} paramSyncGlobalAction;

#define PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_VALID   (0u)
#define PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_EMPTY   (5u)
#define PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_INVALID (10u)

static inline uint32_t paramSyncGlobalPackSlotSummary(uint8_t validMask,
    uint8_t emptyMask, uint8_t invalidMask)
{
    return ((uint32_t) (validMask & PARAM_SYNC_GLOBAL_TARGET_MASK) <<
            PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_VALID) |
        ((uint32_t) (emptyMask & PARAM_SYNC_GLOBAL_TARGET_MASK) <<
            PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_EMPTY) |
        ((uint32_t) (invalidMask & PARAM_SYNC_GLOBAL_TARGET_MASK) <<
            PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_INVALID);
}

static inline uint8_t paramSyncGlobalSlotSummaryMask(uint32_t summary,
    uint8_t shift)
{
    return (uint8_t) ((summary >> shift) & PARAM_SYNC_GLOBAL_TARGET_MASK);
}

typedef enum
{
    PARAM_SYNC_SLOT_UI_UNKNOWN = 0u,
    PARAM_SYNC_SLOT_UI_CHECKING,
    PARAM_SYNC_SLOT_UI_FULL,
    PARAM_SYNC_SLOT_UI_EMPTY,
    PARAM_SYNC_SLOT_UI_PARTIAL,
    PARAM_SYNC_SLOT_UI_INVALID,
    PARAM_SYNC_SLOT_UI_UNAVAILABLE
} paramSyncSlotUiState;

static inline uint8_t paramSyncGlobalClassifySlotSummary(uint32_t summary)
{
    uint8_t validMask = paramSyncGlobalSlotSummaryMask(summary,
        PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_VALID);
    uint8_t emptyMask = paramSyncGlobalSlotSummaryMask(summary,
        PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_EMPTY);
    uint8_t invalidMask = paramSyncGlobalSlotSummaryMask(summary,
        PARAM_SYNC_GLOBAL_SLOT_MASK_SHIFT_INVALID);
    if (invalidMask != 0u) return PARAM_SYNC_SLOT_UI_INVALID;
    if (validMask == PARAM_SYNC_GLOBAL_TARGET_MASK && emptyMask == 0u)
        return PARAM_SYNC_SLOT_UI_FULL;
    if (emptyMask == PARAM_SYNC_GLOBAL_TARGET_MASK && validMask == 0u)
        return PARAM_SYNC_SLOT_UI_EMPTY;
    if ((uint8_t) (validMask | emptyMask) == PARAM_SYNC_GLOBAL_TARGET_MASK)
        return PARAM_SYNC_SLOT_UI_PARTIAL;
    return PARAM_SYNC_SLOT_UI_UNAVAILABLE;
}

typedef enum
{
    PARAM_SYNC_GLOBAL_PHASE_UNINITIALIZED = 0u,
    PARAM_SYNC_GLOBAL_PHASE_READY = 1u,
    PARAM_SYNC_GLOBAL_PHASE_REQUESTED = 2u,
    PARAM_SYNC_GLOBAL_PHASE_LOCKING = 3u,
    PARAM_SYNC_GLOBAL_PHASE_PREPARING = 4u,
    PARAM_SYNC_GLOBAL_PHASE_COMMITTING = 5u,
    PARAM_SYNC_GLOBAL_PHASE_APPLYING = 6u,
    PARAM_SYNC_GLOBAL_PHASE_DECIDING = 7u,
    PARAM_SYNC_GLOBAL_PHASE_FINISHING = 8u,
    PARAM_SYNC_GLOBAL_PHASE_ABORTING = 9u,
    PARAM_SYNC_GLOBAL_PHASE_RECOVERING = 10u,
    PARAM_SYNC_GLOBAL_PHASE_SUCCEEDED = 11u,
    PARAM_SYNC_GLOBAL_PHASE_FAILED = 12u
} paramSyncGlobalPhase;

typedef enum
{
    PARAM_SYNC_GLOBAL_ERROR_NONE = 0u,
    PARAM_SYNC_GLOBAL_ERROR_BUSY = 1u,
    PARAM_SYNC_GLOBAL_ERROR_REJECTED = 2u,
    PARAM_SYNC_GLOBAL_ERROR_INCOMPLETE = 3u,
    PARAM_SYNC_GLOBAL_ERROR_ROUTE = 4u,
    PARAM_SYNC_GLOBAL_ERROR_STORAGE = 5u,
    PARAM_SYNC_GLOBAL_ERROR_RECOVERY = 6u,
    PARAM_SYNC_GLOBAL_ERROR_PEER_RESTART = 7u,
    PARAM_SYNC_GLOBAL_ERROR_INVALID = 8u
} paramSyncGlobalError;

#define PARAM_SYNC_GLOBAL_FLAG_READY    (1u << 0)
#define PARAM_SYNC_GLOBAL_FLAG_BUSY     (1u << 1)
#define PARAM_SYNC_GLOBAL_FLAG_RECOVERY (1u << 2)
#define PARAM_SYNC_GLOBAL_FLAG_TERMINAL (1u << 3)
#define PARAM_SYNC_GLOBAL_FLAG_OK       (1u << 4)
#define PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY (1u << 5)

typedef struct
{
    uint32_t producerBootGeneration;
    uint32_t sequence;
    uint8_t origin;
    uint8_t action;
    uint8_t slot;
    uint8_t reserved;
} paramSyncGlobalRequest;

typedef struct
{
    uint32_t coordinatorBootGeneration;
    uint32_t sequence;
    uint32_t requestBootGeneration;
    uint32_t requestSequence;
    uint32_t transactionId;
    uint8_t origin;
    uint8_t action;
    uint8_t slot;
    uint8_t phase;
    uint8_t target;
    uint8_t error;
    uint8_t readyMask;
    uint8_t flags;
} paramSyncGlobalState;

static inline uint8_t paramSyncGlobalStateIsValid(
    const paramSyncGlobalState *state)
{
    const uint8_t allowedFlags = PARAM_SYNC_GLOBAL_FLAG_READY |
        PARAM_SYNC_GLOBAL_FLAG_BUSY | PARAM_SYNC_GLOBAL_FLAG_RECOVERY |
        PARAM_SYNC_GLOBAL_FLAG_TERMINAL | PARAM_SYNC_GLOBAL_FLAG_OK |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY;
    uint8_t identityPresent;
    if (state == 0 || state->coordinatorBootGeneration == 0u ||
        state->sequence == 0u || state->phase > PARAM_SYNC_GLOBAL_PHASE_FAILED ||
        (state->target != 0xFFu && state->target > 4u) ||
        state->error > PARAM_SYNC_GLOBAL_ERROR_INVALID ||
        (state->readyMask & (uint8_t) ~PARAM_SYNC_GLOBAL_TARGET_MASK) != 0u ||
        (state->flags & (uint8_t) ~allowedFlags) != 0u) return 0u;
    identityPresent = (uint8_t) (state->requestBootGeneration != 0u);
    if (identityPresent != (uint8_t) (state->requestSequence != 0u)) return 0u;
    if (state->action == PARAM_SYNC_GLOBAL_ACTION_NONE)
    {
        if (state->slot != 0u || state->origin != 0xFFu) return 0u;
    }
    else
    {
        if (state->action > PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY ||
            (state->origin > 4u && state->origin != 0xFFu)) return 0u;
        if (state->slot < 1u || state->slot > 5u) return 0u;
    }
    if (state->phase == PARAM_SYNC_GLOBAL_PHASE_UNINITIALIZED)
    {
        return (uint8_t) ((state->flags == 0u ||
                           state->flags == PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY) &&
            state->action == PARAM_SYNC_GLOBAL_ACTION_NONE &&
            identityPresent == 0u && state->transactionId == 0u &&
            state->target == 0xFFu && state->error == PARAM_SYNC_GLOBAL_ERROR_NONE);
    }
    if (state->phase == PARAM_SYNC_GLOBAL_PHASE_READY)
    {
        return (uint8_t) (state->flags ==
                (PARAM_SYNC_GLOBAL_FLAG_READY |
                 PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY) &&
            state->readyMask == PARAM_SYNC_GLOBAL_TARGET_MASK &&
            state->action == PARAM_SYNC_GLOBAL_ACTION_NONE &&
            identityPresent == 0u && state->transactionId == 0u &&
            state->target == 0xFFu && state->error == PARAM_SYNC_GLOBAL_ERROR_NONE);
    }
    if (state->phase == PARAM_SYNC_GLOBAL_PHASE_RECOVERING)
    {
        return (uint8_t) (state->flags == (PARAM_SYNC_GLOBAL_FLAG_BUSY |
                                          PARAM_SYNC_GLOBAL_FLAG_RECOVERY) &&
            state->action == PARAM_SYNC_GLOBAL_ACTION_NONE &&
            identityPresent == 0u && state->target == 0xFFu &&
            (state->error == PARAM_SYNC_GLOBAL_ERROR_NONE ||
             state->error == PARAM_SYNC_GLOBAL_ERROR_RECOVERY));
    }
    if (state->phase == PARAM_SYNC_GLOBAL_PHASE_SUCCEEDED)
    {
        return (uint8_t) ((state->flags == (PARAM_SYNC_GLOBAL_FLAG_TERMINAL |
                                           PARAM_SYNC_GLOBAL_FLAG_OK) ||
                           state->flags == (PARAM_SYNC_GLOBAL_FLAG_TERMINAL |
                                           PARAM_SYNC_GLOBAL_FLAG_OK |
                                           PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY)) &&
            state->action != PARAM_SYNC_GLOBAL_ACTION_NONE &&
            identityPresent != 0u && state->transactionId != 0u &&
            state->target == 0xFFu && state->error == PARAM_SYNC_GLOBAL_ERROR_NONE);
    }
    if (state->phase == PARAM_SYNC_GLOBAL_PHASE_FAILED)
    {
        return (uint8_t) ((state->flags == PARAM_SYNC_GLOBAL_FLAG_TERMINAL ||
                           state->flags == (PARAM_SYNC_GLOBAL_FLAG_TERMINAL |
                                           PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY)) &&
            state->action != PARAM_SYNC_GLOBAL_ACTION_NONE &&
            identityPresent != 0u &&
            state->error != PARAM_SYNC_GLOBAL_ERROR_NONE);
    }
    return (uint8_t) (state->phase >= PARAM_SYNC_GLOBAL_PHASE_REQUESTED &&
        state->phase <= PARAM_SYNC_GLOBAL_PHASE_ABORTING &&
        state->flags == PARAM_SYNC_GLOBAL_FLAG_BUSY &&
        state->action != PARAM_SYNC_GLOBAL_ACTION_NONE &&
        identityPresent != 0u && state->transactionId != 0u);
}

static inline uint8_t paramSyncGlobalRequestIsValid(
    const paramSyncGlobalRequest *request)
{
    if (request == 0 || request->producerBootGeneration == 0u ||
        request->sequence == 0u || request->origin > 4u ||
        request->reserved != 0u ||
        request->action < PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY ||
        request->action > PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY)
        return 0u;
    return (uint8_t) (request->slot >= 1u && request->slot <= 5u);
}

static inline uint8_t paramSyncGlobalStateReady(
    const paramSyncGlobalState *state)
{
    return (uint8_t) (paramSyncGlobalStateIsValid(state) != 0u &&
        state->phase == PARAM_SYNC_GLOBAL_PHASE_READY &&
        state->action == PARAM_SYNC_GLOBAL_ACTION_NONE &&
        state->target == 0xFFu && state->error == PARAM_SYNC_GLOBAL_ERROR_NONE &&
        state->readyMask == PARAM_SYNC_GLOBAL_TARGET_MASK &&
        state->flags == (PARAM_SYNC_GLOBAL_FLAG_READY |
                         PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY));
}

static inline uint8_t paramSyncGlobalStateRuntimeReady(
    const paramSyncGlobalState *state)
{
    return (uint8_t) (paramSyncGlobalStateIsValid(state) != 0u &&
        (state->flags & PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY) != 0u);
}

static inline uint8_t paramSyncGlobalStateMatchesRequest(
    const paramSyncGlobalState *state, const paramSyncGlobalRequest *request)
{
    return (uint8_t) (paramSyncGlobalStateIsValid(state) != 0u &&
        paramSyncGlobalRequestIsValid(request) != 0u &&
        state->requestBootGeneration == request->producerBootGeneration &&
        state->requestSequence == request->sequence &&
        state->origin == request->origin && state->action == request->action &&
        state->slot == request->slot);
}

static inline void paramSyncGlobalPutU32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t) value; p[1] = (uint8_t) (value >> 8);
    p[2] = (uint8_t) (value >> 16); p[3] = (uint8_t) (value >> 24);
}
static inline uint32_t paramSyncGlobalGetU32(const uint8_t *p)
{
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) |
        ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}
static inline void paramSyncGlobalEncodeRequest(
    const paramSyncGlobalRequest *value, uint8_t out[12])
{
    paramSyncGlobalPutU32(&out[0], value->producerBootGeneration);
    paramSyncGlobalPutU32(&out[4], value->sequence);
    out[8] = value->origin; out[9] = value->action;
    out[10] = value->slot; out[11] = value->reserved;
}
static inline uint8_t paramSyncGlobalDecodeRequest(const uint8_t in[12],
    paramSyncGlobalRequest *value)
{
    value->producerBootGeneration = paramSyncGlobalGetU32(&in[0]);
    value->sequence = paramSyncGlobalGetU32(&in[4]);
    value->origin = in[8]; value->action = in[9];
    value->slot = in[10]; value->reserved = in[11];
    return paramSyncGlobalRequestIsValid(value);
}
static inline void paramSyncGlobalEncodeState(
    const paramSyncGlobalState *value, uint8_t out[28])
{
    paramSyncGlobalPutU32(&out[0], value->coordinatorBootGeneration);
    paramSyncGlobalPutU32(&out[4], value->sequence);
    paramSyncGlobalPutU32(&out[8], value->requestBootGeneration);
    paramSyncGlobalPutU32(&out[12], value->requestSequence);
    paramSyncGlobalPutU32(&out[16], value->transactionId);
    out[20] = value->origin; out[21] = value->action; out[22] = value->slot;
    out[23] = value->phase; out[24] = value->target; out[25] = value->error;
    out[26] = value->readyMask; out[27] = value->flags;
}
static inline uint8_t paramSyncGlobalDecodeState(const uint8_t in[28],
    paramSyncGlobalState *value)
{
    value->coordinatorBootGeneration = paramSyncGlobalGetU32(&in[0]);
    value->sequence = paramSyncGlobalGetU32(&in[4]);
    value->requestBootGeneration = paramSyncGlobalGetU32(&in[8]);
    value->requestSequence = paramSyncGlobalGetU32(&in[12]);
    value->transactionId = paramSyncGlobalGetU32(&in[16]);
    value->origin = in[20]; value->action = in[21]; value->slot = in[22];
    value->phase = in[23]; value->target = in[24]; value->error = in[25];
    value->readyMask = in[26]; value->flags = in[27];
    return paramSyncGlobalStateIsValid(value);
}

typedef char paramSyncGlobal_request_size_assert[
    (sizeof(paramSyncGlobalRequest) == 12u) ? 1 : -1];
typedef char paramSyncGlobal_state_size_assert[
    (sizeof(paramSyncGlobalState) == 28u) ? 1 : -1];

#endif
