#include "coreDataTransfer.h"

#include "cy_device_headers.h"

#include <string.h>

#define CORE2_CACHE_LINE_SIZE (32u)

/* #pragma location 把共享结构强制放共享 RAM 固定地址(__no_init 绝对放置)，
 * 让链接器保留空间。照搬 core0/core1 coreDataTransfer 机制。 */
#pragma location = CORE2_COMM_TO_CTRL_ADDR
__no_init volatile commToControlStruct commToControlRegion;

static uint32_t commPublishGeneration;

static volatile void* cacheLineFor(const volatile void* address)
{
    uintptr_t value = (uintptr_t) address;
    return (volatile void*) (value & ~((uintptr_t) CORE2_CACHE_LINE_SIZE - 1u));
}

static void cleanLine(const volatile void* address)
{
    SCB_CleanDCache_by_Addr(cacheLineFor(address), CORE2_CACHE_LINE_SIZE);
    __DSB();
}

static void invalidateLine(const volatile void* address)
{
    SCB_InvalidateDCache_by_Addr(cacheLineFor(address), CORE2_CACHE_LINE_SIZE);
    __DSB();
}

static uint32_t nextGeneration(uint32_t* generation)
{
    *generation += 2u;
    if (*generation == 0u) *generation = 2u;
    return *generation;
}

void coreDataWriteCommToControl(const commToControlStruct* src)
{
    commToControlStruct frame;
    uint32_t committed;

    if (0 == src) return;

    frame = *src;
    committed = nextGeneration(&commPublishGeneration);

    commToControlRegion.seq = committed | 1u;
    cleanLine(&commToControlRegion.seq);

    frame.magic = CORE2_COMM_READY_MAGIC;
    frame.seq = committed | 1u;
    frame.publishConfirm = committed | 1u;
    memcpy((void*) &commToControlRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void*) &commToControlRegion, sizeof(commToControlStruct));
    __DSB();

    commToControlRegion.publishConfirm = committed;
    cleanLine(&commToControlRegion.publishConfirm);
    commToControlRegion.seq = committed;
    cleanLine(&commToControlRegion.seq);
}

uint8_t coreDataReadCommToControl(commToControlStruct* dst)
{
    uint8_t attempt;

    if (0 == dst) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        uint32_t before;
        uint32_t after;
        uint32_t confirm;

        invalidateLine(&commToControlRegion.seq);
        before = commToControlRegion.seq;
        if ((before == 0u) || ((before & 1u) != 0u)) continue;

        SCB_InvalidateDCache_by_Addr((volatile void*) &commToControlRegion, sizeof(commToControlStruct));
        __DSB();
        memcpy(dst, (const void*) &commToControlRegion, sizeof(*dst));

        invalidateLine(&commToControlRegion.publishConfirm);
        confirm = commToControlRegion.publishConfirm;
        invalidateLine(&commToControlRegion.seq);
        after = commToControlRegion.seq;
        if ((before == after) && (before == dst->seq) &&
            (before == dst->publishConfirm) && (before == confirm) &&
            (dst->magic == CORE2_COMM_READY_MAGIC))
        {
            return 1u;
        }
    }

    memset(dst, 0, sizeof(*dst));
    return 0u;
}

/* 反向区: cm_7_0 控制核 → cm_7_1 通信核(应答快照)。另起固定地址，与 commToControlRegion 无重叠。 */
#pragma location = CORE2_CTRL_TO_COMM_ADDR
__no_init volatile controlToCommStruct controlToCommRegion;

static uint32_t controlPublishGeneration;

void coreDataWriteControlToComm(const controlToCommStruct* src)
{
    controlToCommStruct frame;
    uint32_t committed;

    if (0 == src) return;

    frame = *src;
    committed = nextGeneration(&controlPublishGeneration);

    controlToCommRegion.seq = committed | 1u;
    cleanLine(&controlToCommRegion.seq);

    frame.magic = CORE2_CTRL_READY_MAGIC;
    frame.seq = committed | 1u;
    frame.publishConfirm = committed | 1u;
    memcpy((void*) &controlToCommRegion, &frame, sizeof(frame));
    SCB_CleanDCache_by_Addr((volatile void*) &controlToCommRegion, sizeof(controlToCommStruct));
    __DSB();

    controlToCommRegion.publishConfirm = committed;
    cleanLine(&controlToCommRegion.publishConfirm);
    controlToCommRegion.seq = committed;
    cleanLine(&controlToCommRegion.seq);
}

uint8_t coreDataReadControlToComm(controlToCommStruct* dst)
{
    uint8_t attempt;

    if (0 == dst) return 0u;
    for (attempt = 0u; attempt < 3u; attempt++)
    {
        uint32_t before;
        uint32_t after;
        uint32_t confirm;

        invalidateLine(&controlToCommRegion.seq);
        before = controlToCommRegion.seq;
        if ((before == 0u) || ((before & 1u) != 0u)) continue;

        SCB_InvalidateDCache_by_Addr((volatile void*) &controlToCommRegion, sizeof(controlToCommStruct));
        __DSB();
        memcpy(dst, (const void*) &controlToCommRegion, sizeof(*dst));

        invalidateLine(&controlToCommRegion.publishConfirm);
        confirm = controlToCommRegion.publishConfirm;
        invalidateLine(&controlToCommRegion.seq);
        after = controlToCommRegion.seq;
        if ((before == after) && (before == dst->seq) &&
            (before == dst->publishConfirm) && (before == confirm) &&
            (dst->magic == CORE2_CTRL_READY_MAGIC))
        {
            return 1u;
        }
    }

    memset(dst, 0, sizeof(*dst));
    return 0u;
}
