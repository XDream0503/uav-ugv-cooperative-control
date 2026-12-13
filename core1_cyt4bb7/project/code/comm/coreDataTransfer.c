#include "coreDataTransfer.h"

#include "cy_device_headers.h"

#include <string.h>

#define CORE1_PLAN_CACHE_LINE_SIZE (32u)

/* #pragma location 把共享结构强制放共享 RAM 固定地址(__no_init 绝对放置),
 * 让链接器保留空间。照搬 core0 coreDataTransfer 机制。 */
#pragma location = CORE1_DATA_KEY_ADDR
__no_init volatile keyEventToMenuStruct keyEventRegion;

void coreDataWriteKeyEvent(const keyEventToMenuStruct* src)
{
    if (0 == src) return;
    memcpy((void*) &keyEventRegion, src, sizeof(keyEventToMenuStruct));
    SCB_CleanDCache_by_Addr((volatile void*) &keyEventRegion, sizeof(keyEventToMenuStruct));
}
uint8_t coreDataTryReadKeyEvent(keyEventToMenuStruct* dst)
{
    keyEventToMenuStruct first;
    keyEventToMenuStruct second;
    uint8_t attempt;
    if (0 == dst) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void*) &keyEventRegion,
            sizeof(keyEventToMenuStruct));
        memcpy(&first, (const void*) &keyEventRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void*) &keyEventRegion,
            sizeof(keyEventToMenuStruct));
        memcpy(&second, (const void*) &keyEventRegion, sizeof(second));
        if (memcmp(&first, &second, sizeof(first)) == 0)
        {
            *dst = second;
            return 1u;
        }
    }
    return 0u;
}

void coreDataReadKeyEvent(keyEventToMenuStruct* dst)
{
    if (0 == dst) return;
    if (coreDataTryReadKeyEvent(dst) == 0u)
    {
        /* 兼容旧consumer：未迁移调用仍保持原fail-closed语义。 */
        memset(dst, 0, sizeof(*dst));
    }
}

/* core0 位姿区: cm_7_0 链路核 → cm_7_1 规划/显示核。 */
#pragma location = CORE1_DATA_C0POSE_ADDR
__no_init volatile core0PoseToVisionStruct core0PoseRegion;

#pragma location = CORE1_DATA_KVM_STATUS_ADDR
__no_init volatile core1KvmStatusStruct kvmStatusRegion;

#pragma location = CORE1_DATA_KVM_INGRESS_ADDR
__no_init volatile core1KvmIngressStruct kvmIngressRegion;

#pragma location = CORE1_DATA_PARAM_GLOBAL_REQUEST_ADDR
__no_init volatile core1ParamGlobalRequestStruct paramGlobalRequestRegion;

#pragma location = CORE1_DATA_PARAM_GLOBAL_STATE_ADDR
__no_init volatile core1ParamGlobalStateStruct paramGlobalStateRegion;

#pragma location = CORE1_DATA_PARAM_OBSERVER3_ADDR
__no_init volatile core1ParamObserverBridgeStruct paramObserver3Region;

#pragma location = CORE1_DATA_PARAM_OBSERVER4_ADDR
__no_init volatile core1ParamObserverBridgeStruct paramObserver4Region;

void coreDataWriteCore0Pose(const core0PoseToVisionStruct* src)
{
    if (0 == src) return;
    memcpy((void*) &core0PoseRegion, src, sizeof(core0PoseToVisionStruct));
    SCB_CleanDCache_by_Addr((volatile void*) &core0PoseRegion, sizeof(core0PoseToVisionStruct));
}

void coreDataReadCore0Pose(core0PoseToVisionStruct* dst)
{
    if (0 == dst) return;
    if (coreDataTryReadCore0Pose(dst) == 0u) memset(dst, 0, sizeof(*dst));
}

uint8_t coreDataTryReadCore0Pose(core0PoseToVisionStruct* dst)
{
    core0PoseToVisionStruct first;
    core0PoseToVisionStruct second;
    uint8_t attempt;
    if (dst == 0) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void*) &core0PoseRegion,
            sizeof(core0PoseToVisionStruct));
        memcpy(&first, (const void*) &core0PoseRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void*) &core0PoseRegion,
            sizeof(core0PoseToVisionStruct));
        memcpy(&second, (const void*) &core0PoseRegion, sizeof(second));
        if (memcmp(&first, &second, sizeof(first)) == 0)
        {
            *dst = second;
            return 1u;
        }
    }
    return 0u;
}

void coreDataWriteKvmStatus(const core1KvmStatusStruct* src)
{
    if (0 == src) return;
    memcpy((void*) &kvmStatusRegion, src, sizeof(core1KvmStatusStruct));
    SCB_CleanDCache_by_Addr((volatile void*) &kvmStatusRegion, sizeof(core1KvmStatusStruct));
}

uint8_t coreDataTryReadKvmStatus(core1KvmStatusStruct* dst)
{
    core1KvmStatusStruct first;
    core1KvmStatusStruct second;
    uint8_t attempt;
    if (0 == dst) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void*) &kvmStatusRegion, sizeof(core1KvmStatusStruct));
        memcpy(&first, (const void*) &kvmStatusRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void*) &kvmStatusRegion, sizeof(core1KvmStatusStruct));
        memcpy(&second, (const void*) &kvmStatusRegion, sizeof(second));
        if (memcmp(&first, &second, sizeof(first)) == 0)
        {
            *dst = second;
            return 1u;
        }
    }
    return 0u;
}

void coreDataWriteKvmIngress(const core1KvmIngressStruct* src)
{
    if (0 == src) return;
    memcpy((void*) &kvmIngressRegion, src, sizeof(core1KvmIngressStruct));
    SCB_CleanDCache_by_Addr((volatile void*) &kvmIngressRegion, sizeof(core1KvmIngressStruct));
}

void coreDataReadKvmIngress(core1KvmIngressStruct* dst)
{
    core1KvmIngressStruct first;
    core1KvmIngressStruct second;
    uint8_t attempt;
    if (0 == dst) return;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void*) &kvmIngressRegion, sizeof(core1KvmIngressStruct));
        memcpy(&first, (const void*) &kvmIngressRegion, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void*) &kvmIngressRegion, sizeof(core1KvmIngressStruct));
        memcpy(&second, (const void*) &kvmIngressRegion, sizeof(second));
        if (memcmp(&first, &second, sizeof(first)) == 0)
        {
            *dst = second;
            return;
        }
    }
    memset(dst, 0, sizeof(*dst));
}

void coreDataWriteParamObserverBridge(
    const core1ParamObserverBridgeStruct *src)
{
    volatile core1ParamObserverBridgeStruct *region;
    if (coreDataParamObserverBridgeIsValid(src) == 0u) return;
    region = (src->source == 3u) ? &paramObserver3Region :
        &paramObserver4Region;
    memcpy((void *) region, src, sizeof(*src));
    SCB_CleanDCache_by_Addr((volatile void *) region, sizeof(*src));
    __DSB();
}

uint8_t coreDataTryReadParamObserverBridge(uint8_t source,
    core1ParamObserverBridgeStruct *dst)
{
    volatile core1ParamObserverBridgeStruct *region;
    core1ParamObserverBridgeStruct first, second;
    uint8_t attempt;
    if (dst == 0 || (source != 3u && source != 4u)) return 0u;
    region = (source == 3u) ? &paramObserver3Region :
        &paramObserver4Region;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        SCB_InvalidateDCache_by_Addr((volatile void *) region, sizeof(*dst));
        __DSB();
        memcpy(&first, (const void *) region, sizeof(first));
        SCB_InvalidateDCache_by_Addr((volatile void *) region, sizeof(*dst));
        __DSB();
        memcpy(&second, (const void *) region, sizeof(second));
        if (memcmp(&first, &second, sizeof(first)) == 0 &&
            second.source == source &&
            coreDataParamObserverBridgeIsValid(&second) != 0u)
        {
            *dst = second;
            return 1u;
        }
    }
    return 0u;
}

/* 反向区: cm_7_1 规划核 → cm_7_0 链路核(运动意图)。另起一固定地址, 与 keyEventRegion 无重叠。 */
#pragma location = CORE1_DATA_PLAN_ADDR
__no_init volatile planToLinkStruct planRegion;

static uint32_t planPublishGeneration;
__no_init uint32_t planBootGenerationRetained;
__no_init uint32_t planBootGenerationInverseRetained;
static uint32_t planBootGeneration;

uint32_t coreDataGetPlanBootGeneration(void)
{
    if (planBootGeneration == 0u)
    {
        uint32_t previous = planBootGenerationRetained;
        if ((previous == 0u) ||
            (planBootGenerationInverseRetained != ~previous))
        {
            previous = 0u;
        }
        previous++;
        if (previous == 0u) previous = 1u;
        planBootGenerationRetained = previous;
        planBootGenerationInverseRetained = ~previous;
        planBootGeneration = previous;
    }
    return planBootGeneration;
}

static volatile void* planGenerationCacheLine(void)
{
    uintptr_t marker = (uintptr_t) &planRegion.publishGeneration;
    return (volatile void*) (marker & ~((uintptr_t) CORE1_PLAN_CACHE_LINE_SIZE - 1u));
}

static void cleanPlanGeneration(void)
{
    SCB_CleanDCache_by_Addr(planGenerationCacheLine(), CORE1_PLAN_CACHE_LINE_SIZE);
    __DSB();
}

static void invalidatePlanGeneration(void)
{
    SCB_InvalidateDCache_by_Addr(planGenerationCacheLine(), CORE1_PLAN_CACHE_LINE_SIZE);
    __DSB();
}

static uint32_t nextPlanGeneration(void)
{
    planPublishGeneration += 2u;
    if (planPublishGeneration == 0u) planPublishGeneration = 2u;
    return planPublishGeneration;
}

void coreDataWritePlan(const planToLinkStruct* src)
{
    planToLinkStruct frame;
    uint32_t committed;

    if (0 == src) return;

    frame = *src;
    frame.producerBootGeneration = coreDataGetPlanBootGeneration();
    committed = nextPlanGeneration();

    planRegion.publishGeneration = committed | 1u;
    cleanPlanGeneration();

    frame.publishGeneration = committed | 1u;
    memcpy((void*) &planRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void*) &planRegion, sizeof(planToLinkStruct));
    __DSB();

    planRegion.publishGeneration = committed;
    cleanPlanGeneration();
}

uint8_t coreDataReadPlan(planToLinkStruct* dst)
{
    uint8_t attempt;

    if (0 == dst) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        uint32_t before;
        uint32_t after;

        invalidatePlanGeneration();
        before = planRegion.publishGeneration;
        if ((before == 0u) || ((before & 1u) != 0u)) continue;

        SCB_InvalidateDCache_by_Addr((volatile void*) &planRegion, sizeof(planToLinkStruct));
        __DSB();
        memcpy(dst, (const void*) &planRegion, sizeof(*dst));

        invalidatePlanGeneration();
        after = planRegion.publishGeneration;
        if ((before == dst->publishGeneration) && (before == after) &&
            ((after & 1u) == 0u) && (dst->magic == CORE1_PLAN_READY_MAGIC))
        {
            return 1u;
        }
    }

    memset(dst, 0, sizeof(*dst));
    return 0u;
}

void coreDataWriteParamGlobalRequest(const paramSyncGlobalRequest *src)
{
    core1ParamGlobalRequestStruct frame;
    if ((src == 0) || (paramSyncGlobalRequestIsValid(src) == 0u)) return;
    memset(&frame, 0, sizeof(frame));
    frame.magic = CORE1_PARAM_GLOBAL_MAGIC;
    frame.value = *src;
    memcpy((void *) &paramGlobalRequestRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void *) &paramGlobalRequestRegion,
        sizeof(paramGlobalRequestRegion));
    __DSB();
}

uint8_t coreDataTryReadParamGlobalRequest(paramSyncGlobalRequest *dst)
{
    core1ParamGlobalRequestStruct first, second;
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
            second.magic == CORE1_PARAM_GLOBAL_MAGIC &&
            paramSyncGlobalRequestIsValid(&second.value) != 0u)
        {
            *dst = second.value;
            return 1u;
        }
    }
    return 0u;
}

void coreDataWriteParamGlobalState(const paramSyncGlobalState *src)
{
    core1ParamGlobalStateStruct frame;
    if ((src == 0) || (paramSyncGlobalStateIsValid(src) == 0u)) return;
    memset(&frame, 0, sizeof(frame));
    frame.magic = CORE1_PARAM_GLOBAL_MAGIC;
    frame.value = *src;
    memcpy((void *) &paramGlobalStateRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void *) &paramGlobalStateRegion,
        sizeof(paramGlobalStateRegion));
    __DSB();
}

uint8_t coreDataTryReadParamGlobalState(paramSyncGlobalState *dst)
{
    core1ParamGlobalStateStruct first, second;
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
            second.magic == CORE1_PARAM_GLOBAL_MAGIC &&
            paramSyncGlobalStateIsValid(&second.value) != 0u)
        {
            *dst = second.value;
            return 1u;
        }
    }
    return 0u;
}
