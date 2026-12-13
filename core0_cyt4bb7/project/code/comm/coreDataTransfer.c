#include "coreDataTransfer.h"

#include "cy_device_headers.h"

#include <string.h>

#define CORE_DATA_CACHE_LINE_SIZE       (32u)
#define CORE_DATA_PARAM_TXN_TAG         (0xC03A0000u)
#define CORE_DATA_PARAM_TXN_TAG_MASK    (0xFFFF0001u)
#define CORE_DATA_PARAM_TXN_COUNTER_MASK (0x0000FFFEu)
#define CORE_DATA_VISDBG_BUSY_MAGIC      (0u)

/* 用 #pragma location 把两个结构体强制放在共享 RAM 区固定地址,
 * 让链接器为其保留空间 (沿用旧 sharedObject 的 __no_init 绝对放置机制)。
 * 两区相距 256 字节, 各自独立 cache line, 杜绝 false-sharing。 */
#pragma location = CORE_DATA_VISION_ADDR
__no_init volatile visionToFlightStruct visionRegion;

#pragma location = CORE_DATA_FLIGHT_ADDR
__no_init volatile flightToVisionStruct flightRegion;

#pragma location = CORE_DATA_KVM_STATUS_ADDR
__no_init volatile kvmStatusToMenuStruct kvmStatusRegion;

#pragma location = CORE_DATA_PARAM_GLOBAL_STATE_ADDR
__no_init volatile coreDataParamGlobalStateStruct paramGlobalStateRegion;

#pragma location = CORE_DATA_PARAM_GLOBAL_REQUEST_ADDR
__no_init volatile coreDataParamGlobalRequestStruct paramGlobalRequestRegion;

#pragma location = CORE_DATA_FLIGHT_MARKER_ADDR
__no_init volatile coreDataFlightMarkerStruct flightMarkerRegion;

#pragma location = CORE_DATA_PARAM_ADDR
__no_init volatile paramToFlightStruct paramRegion;

static uint32_t paramPublishCounter;
static uint32_t flightPublishGeneration;
static uint8_t flightPublishPrimed;

static uint32_t nextFlightPublishGeneration(void)
{
    coreDataFlightMarkerStruct marker;
    if (flightPublishPrimed == 0u)
    {
        SCB_InvalidateDCache_by_Addr((volatile void*) &flightMarkerRegion,
            sizeof(flightMarkerRegion));
        __DSB();
        memcpy(&marker, (const void*) &flightMarkerRegion, sizeof(marker));
        if ((marker.magic == CORE_DATA_READY_MAGIC) &&
            (marker.generation != 0u))
            flightPublishGeneration = marker.generation;
        flightPublishPrimed = 1u;
    }
    if ((flightPublishGeneration & 1u) != 0u)
        flightPublishGeneration += 1u;
    else
        flightPublishGeneration += 2u;
    if (flightPublishGeneration == 0u) flightPublishGeneration = 2u;
    return flightPublishGeneration;
}

static void publishFlightMarker(uint32_t generation)
{
    coreDataFlightMarkerStruct marker;
    memset(&marker, 0, sizeof(marker));
    marker.magic = CORE_DATA_READY_MAGIC;
    marker.generation = generation;
    memcpy((void*) &flightMarkerRegion, &marker, sizeof(marker));
    SCB_CleanDCache_by_Addr((volatile void*) &flightMarkerRegion,
        sizeof(flightMarkerRegion));
    __DSB();
}

static volatile void* paramMarkerCacheLine(void)
{
    uintptr_t marker = (uintptr_t) &paramRegion.cm71ParamReady;
    return (volatile void*) (marker & ~((uintptr_t) CORE_DATA_CACHE_LINE_SIZE - 1u));
}

static void cleanParamMarker(void)
{
    SCB_CleanDCache_by_Addr(paramMarkerCacheLine(), CORE_DATA_CACHE_LINE_SIZE);
    __DSB();
}

static void invalidateParamMarker(void)
{
    SCB_InvalidateDCache_by_Addr(paramMarkerCacheLine(), CORE_DATA_CACHE_LINE_SIZE);
    __DSB();
}

static uint32_t nextParamCommitToken(void)
{
    paramPublishCounter = (paramPublishCounter + 2u) & CORE_DATA_PARAM_TXN_COUNTER_MASK;
    if (paramPublishCounter == 0u) paramPublishCounter = 2u;
    return CORE_DATA_PARAM_TXN_TAG | paramPublishCounter;
}

static uint8_t paramTokenIsCommitted(uint32_t token)
{
    return (uint8_t) (((token & CORE_DATA_PARAM_TXN_TAG_MASK) == CORE_DATA_PARAM_TXN_TAG) &&
                      ((token & CORE_DATA_PARAM_TXN_COUNTER_MASK) != 0u));
}

#pragma location = CORE_DATA_VISDBG_ADDR
__no_init volatile visionDebugToFlightStruct visionDebugRegion;

static volatile void* visionDebugMarkerCacheLine(void)
{
    uintptr_t marker = (uintptr_t) &visionDebugRegion.magic;
    return (volatile void*) (marker & ~((uintptr_t) CORE_DATA_CACHE_LINE_SIZE - 1u));
}

static void cleanVisionDebugMarker(void)
{
    SCB_CleanDCache_by_Addr(visionDebugMarkerCacheLine(), CORE_DATA_CACHE_LINE_SIZE);
    __DSB();
}

static void invalidateVisionDebugMarker(void)
{
    SCB_InvalidateDCache_by_Addr(visionDebugMarkerCacheLine(), CORE_DATA_CACHE_LINE_SIZE);
    __DSB();
}

void coreDataWriteVisionToFlight(const visionToFlightStruct* src)
{
    if (0 == src) return;
    memcpy((void*) &visionRegion, src, sizeof(visionToFlightStruct));
    SCB_CleanDCache_by_Addr((volatile void*) &visionRegion, sizeof(visionToFlightStruct));
}

void coreDataReadVisionToFlight(visionToFlightStruct* dst)
{
    if (0 == dst) return;
    SCB_InvalidateDCache_by_Addr((volatile void*) &visionRegion, sizeof(visionToFlightStruct));
    memcpy(dst, (const void*) &visionRegion, sizeof(visionToFlightStruct));
}

void coreDataWriteFlightToVision(const flightToVisionStruct* src)
{
    uint32_t generation;
    if (0 == src) return;
    generation = nextFlightPublishGeneration();
    publishFlightMarker(generation - 1u);
    memcpy((void*) &flightRegion, src, sizeof(flightToVisionStruct));
    SCB_CleanDCache_by_Addr((volatile void*) &flightRegion, sizeof(flightToVisionStruct));
    __DSB();
    publishFlightMarker(generation);
}

uint8_t coreDataTryReadFlightToVision(flightToVisionStruct* dst,
    uint32_t* generation)
{
    coreDataFlightMarkerStruct before;
    coreDataFlightMarkerStruct after;
    flightToVisionStruct snapshot;

    if ((dst == 0) || (generation == 0)) return 0u;
    SCB_InvalidateDCache_by_Addr((volatile void*) &flightMarkerRegion,
        sizeof(flightMarkerRegion));
    __DSB();
    memcpy(&before, (const void*) &flightMarkerRegion, sizeof(before));
    if ((before.magic != CORE_DATA_READY_MAGIC) ||
        (before.generation == 0u) || ((before.generation & 1u) != 0u))
        return 0u;

    SCB_InvalidateDCache_by_Addr((volatile void*) &flightRegion,
        sizeof(flightToVisionStruct));
    __DSB();
    memcpy(&snapshot, (const void*) &flightRegion, sizeof(snapshot));

    SCB_InvalidateDCache_by_Addr((volatile void*) &flightMarkerRegion,
        sizeof(flightMarkerRegion));
    __DSB();
    memcpy(&after, (const void*) &flightMarkerRegion, sizeof(after));
    if ((after.magic != before.magic) ||
        (after.generation != before.generation) ||
        ((after.generation & 1u) != 0u))
        return 0u;

    *dst = snapshot;
    *generation = after.generation;
    return 1u;
}

void coreDataWriteKvmStatusToMenu(const kvmStatusToMenuStruct* src)
{
    if (0 == src) return;
    memcpy((void*) &kvmStatusRegion, src, sizeof(kvmStatusToMenuStruct));
    SCB_CleanDCache_by_Addr((volatile void*) &kvmStatusRegion, sizeof(kvmStatusToMenuStruct));
}

uint8_t coreDataTryReadKvmStatusToMenu(kvmStatusToMenuStruct* dst)
{
    kvmStatusToMenuStruct first;
    kvmStatusToMenuStruct second;
    uint8_t attempt;
    if (0 == dst) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void*) &kvmStatusRegion, sizeof(kvmStatusToMenuStruct));
        memcpy(&first, (const void*) &kvmStatusRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void*) &kvmStatusRegion, sizeof(kvmStatusToMenuStruct));
        memcpy(&second, (const void*) &kvmStatusRegion, sizeof(second));
        if (memcmp(&first, &second, sizeof(first)) == 0)
        {
            *dst = second;
            return 1u;
        }
    }
    return 0u;
}

void coreDataWriteParamGlobalState(const paramSyncGlobalState *src)
{
    coreDataParamGlobalStateStruct frame;
    if ((src == 0) || (paramSyncGlobalStateIsValid(src) == 0u)) return;
    memset(&frame, 0, sizeof(frame));
    frame.magic = CORE_DATA_PARAM_GLOBAL_MAGIC;
    frame.value = *src;
    memcpy((void *) &paramGlobalStateRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void *) &paramGlobalStateRegion,
        sizeof(paramGlobalStateRegion));
    __DSB();
}

void coreDataClearParamGlobalState(void)
{
    coreDataParamGlobalStateStruct frame;
    memset(&frame, 0, sizeof(frame));
    memcpy((void *) &paramGlobalStateRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void *) &paramGlobalStateRegion,
        sizeof(paramGlobalStateRegion));
    __DSB();
}

uint8_t coreDataTryReadParamGlobalState(paramSyncGlobalState *dst)
{
    coreDataParamGlobalStateStruct first, second;
    uint8_t attempt;
    if (dst == 0) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void *) &paramGlobalStateRegion,
            sizeof(paramGlobalStateRegion));
        __DSB();
        memcpy(&first, (const void *) &paramGlobalStateRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void *) &paramGlobalStateRegion,
            sizeof(paramGlobalStateRegion));
        __DSB();
        memcpy(&second, (const void *) &paramGlobalStateRegion, sizeof(second));
        if ((memcmp(&first, &second, sizeof(first)) == 0) &&
            (second.magic == CORE_DATA_PARAM_GLOBAL_MAGIC) &&
            (paramSyncGlobalStateIsValid(&second.value) != 0u))
        {
            *dst = second.value;
            return 1u;
        }
    }
    return 0u;
}

void coreDataWriteParamGlobalRequest(const paramSyncGlobalRequest *src)
{
    coreDataParamGlobalRequestStruct frame;
    if ((src == 0) || (paramSyncGlobalRequestIsValid(src) == 0u)) return;
    memset(&frame, 0, sizeof(frame));
    frame.magic = CORE_DATA_PARAM_GLOBAL_MAGIC;
    frame.value = *src;
    memcpy((void *) &paramGlobalRequestRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void *) &paramGlobalRequestRegion,
        sizeof(paramGlobalRequestRegion));
    __DSB();
}

uint8_t coreDataTryReadParamGlobalRequest(paramSyncGlobalRequest *dst)
{
    coreDataParamGlobalRequestStruct first, second;
    uint8_t attempt;
    if (dst == 0) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void *) &paramGlobalRequestRegion,
            sizeof(paramGlobalRequestRegion));
        __DSB();
        memcpy(&first, (const void *) &paramGlobalRequestRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void *) &paramGlobalRequestRegion,
            sizeof(paramGlobalRequestRegion));
        __DSB();
        memcpy(&second, (const void *) &paramGlobalRequestRegion, sizeof(second));
        if ((memcmp(&first, &second, sizeof(first)) == 0) &&
            (second.magic == CORE_DATA_PARAM_GLOBAL_MAGIC) &&
            (paramSyncGlobalRequestIsValid(&second.value) != 0u))
        {
            *dst = second.value;
            return 1u;
        }
    }
    return 0u;
}

void coreDataWriteParamToFlight(const paramToFlightStruct* src)
{
    paramToFlightStruct frame;
    uint32_t committed;

    if (0 == src) return;

    frame = *src;
    committed = nextParamCommitToken();

    /* 先单独发布奇数marker，使跨多cache line的后续复制全程不可被接受。 */
    paramRegion.cm71ParamReady = committed | 1u;
    cleanParamMarker();

    frame.cm71ParamReady = committed | 1u;
    memcpy((void*) &paramRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void*) &paramRegion, sizeof(paramToFlightStruct));
    __DSB();

    /* payload全部可见后，最后把marker提交为对应偶数。 */
    paramRegion.cm71ParamReady = committed;
    cleanParamMarker();
}

uint8_t coreDataReadParamToFlight(paramToFlightStruct* dst)
{
    uint8_t attempt;

    if (0 == dst) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        uint32_t before;
        uint32_t after;

        invalidateParamMarker();
        before = paramRegion.cm71ParamReady;
        if (paramTokenIsCommitted(before) == 0u) continue;

        SCB_InvalidateDCache_by_Addr((volatile void*) &paramRegion, sizeof(paramToFlightStruct));
        __DSB();
        memcpy(dst, (const void*) &paramRegion, sizeof(*dst));

        invalidateParamMarker();
        after = paramRegion.cm71ParamReady;
        if ((before == dst->cm71ParamReady) && (before == after) &&
            (paramTokenIsCommitted(after) != 0u))
        {
            return 1u;
        }
    }

    memset(dst, 0, sizeof(*dst));
    return 0u;
}

void coreDataWriteVisionDebugToFlight(const visionDebugToFlightStruct* src)
{
    visionDebugToFlightStruct frame;
    if (0 == src) return;

    frame = *src;
    if (frame.seq == 0u) return;

    /* 先发布BUSY，再写跨两条cache line的payload；最后单独提交READY。
     * payload阶段必须继续携带BUSY，避免第一条line先clean时提前公开半帧。 */
    visionDebugRegion.magic = CORE_DATA_VISDBG_BUSY_MAGIC;
    cleanVisionDebugMarker();
    frame.magic = CORE_DATA_VISDBG_BUSY_MAGIC;
    memcpy((void*) &visionDebugRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void*) &visionDebugRegion, sizeof(visionDebugToFlightStruct));
    __DSB();
    visionDebugRegion.magic = CORE_DATA_READY_MAGIC;
    cleanVisionDebugMarker();
}

uint8_t coreDataTryReadVisionDebugToFlight(visionDebugToFlightStruct* dst)
{
    uint8_t attempt;
    if (0 == dst) return 0u;

    for (attempt = 0u; attempt < 3u; attempt++)
    {
        visionDebugToFlightStruct frame;
        uint32_t beforeMagic;
        uint32_t beforeSeq;
        uint32_t afterMagic;
        uint32_t afterSeq;

        invalidateVisionDebugMarker();
        beforeMagic = visionDebugRegion.magic;
        beforeSeq = visionDebugRegion.seq;
        if ((beforeMagic != CORE_DATA_READY_MAGIC) || (beforeSeq == 0u)) continue;

        SCB_InvalidateDCache_by_Addr((volatile void*) &visionDebugRegion,
            sizeof(visionDebugToFlightStruct));
        __DSB();
        memcpy(&frame, (const void*) &visionDebugRegion, sizeof(frame));

        invalidateVisionDebugMarker();
        afterMagic = visionDebugRegion.magic;
        afterSeq = visionDebugRegion.seq;
        if ((frame.magic == CORE_DATA_READY_MAGIC) &&
            (beforeMagic == afterMagic) &&
            (beforeSeq == frame.seq) && (beforeSeq == afterSeq))
        {
            *dst = frame;
            return 1u;
        }
    }
    return 0u;
}
