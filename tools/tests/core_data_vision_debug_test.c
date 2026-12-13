#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "factFreshness.h"

#include "coreDataTransfer.h"

extern volatile visionDebugToFlightStruct visionDebugRegion;

static uint32_t cleanCount;
static uint32_t invalidateCount;
static uint32_t cleanMagic[3];
static uint8_t forceCollision;

void coreDataTestClean(volatile void *address, int32_t size)
{
    (void) address;
    (void) size;
    if (cleanCount < 3u) cleanMagic[cleanCount] = visionDebugRegion.magic;
    cleanCount++;
}

void coreDataTestInvalidate(volatile void *address, int32_t size)
{
    visionDebugToFlightStruct next;
    (void) address;
    (void) size;
    invalidateCount++;
    if (forceCollision && ((invalidateCount % 3u) == 2u))
    {
        memcpy(&next, (const void *) &visionDebugRegion, sizeof(next));
        next.magic = CORE_DATA_READY_MAGIC;
        next.seq++;
        if (next.seq == 0u) next.seq = 1u;
        next.filteredCenterX += 1.0f;
        memcpy((void *) &visionDebugRegion, &next, sizeof(next));
    }
}

void coreDataTestDsb(void) {}

static visionDebugToFlightStruct frameAt(uint32_t seq, float x)
{
    visionDebugToFlightStruct frame;
    memset(&frame, 0, sizeof(frame));
    frame.magic = CORE_DATA_READY_MAGIC;
    frame.seq = seq;
    frame.trackingState = 2u;
    frame.filteredCenterX = x;
    frame.filteredCenterY = 60.0f;
    frame.orientationFresh = 1u;
    frame.orientation = 0.2f;
    frame.orientationConfidence = 0.8f;
    return frame;
}

int main(void)
{
    visionDebugToFlightStruct source = frameAt(1u, 80.0f);
    visionDebugToFlightStruct output;
    uint16_t factAgeMs = 0u;
    uint32_t previousTickMs = 0xFFFFFF00u;
    uint32_t baselineSeq = 0u;
    uint8_t seqPrimed = 0u;
    visionDebugToFlightStruct sentinel;

    assert(sizeof(visionDebugToFlightStruct) == 44u);
    assert(offsetof(visionDebugToFlightStruct, seq) == 4u);
    assert(offsetof(visionDebugToFlightStruct, orientationFresh) == 26u);
    assert((CORE_DATA_VISDBG_ADDR % 32u) == 0u);
    assert(sizeof(visionDebugToFlightStruct) > 32u);

    memset((void *) &visionDebugRegion, 0, sizeof(visionDebugRegion));
    coreDataWriteVisionDebugToFlight(&source);
    assert(cleanCount == 3u);
    assert(cleanMagic[0] != CORE_DATA_READY_MAGIC);
    assert(cleanMagic[1] != CORE_DATA_READY_MAGIC);
    assert(cleanMagic[2] == CORE_DATA_READY_MAGIC);
    memset(&output, 0, sizeof(output));
    assert(coreDataTryReadVisionDebugToFlight(&output) == 1u);
    assert(memcmp(&output, &source, sizeof(output)) == 0);

    /* 相邻tick跨回绕仍累计；一旦陈旧饱和，完整时钟周期也不能令旧事实复活。 */
    factAgeMs = factFreshnessAdvanceAgeU16(factAgeMs,
        (uint32_t) (0x00000100u - previousTickMs));
    assert(factAgeMs == 512u);
    factAgeMs = factFreshnessAdvanceAgeU16(factAgeMs, 0xFFFFFFFFu);
    assert(factAgeMs == 0xFFFFu);
    factAgeMs = factFreshnessAdvanceAgeU16(factAgeMs, 1u);
    assert(factAgeMs == 0xFFFFu);
    assert(factFreshnessAcceptSeq(&seqPrimed, &baselineSeq, 77u) == 0u);
    assert(baselineSeq == 77u); /* 历史READY首次只建立会话基线。 */
    assert(factFreshnessAcceptSeq(&seqPrimed, &baselineSeq, 77u) == 0u);
    assert(factFreshnessAcceptSeq(&seqPrimed, &baselineSeq, 78u) == 1u);
    factAgeMs = 0u; /* 只有后续不同的已提交seq允许消费者显式恢复。 */
    assert(factAgeMs == 0u);

    /* BUSY/未提交态必须失败，且不能把伪零或半帧写给调用方。 */
    sentinel = frameAt(77u, 33.0f);
    output = sentinel;
    visionDebugRegion.magic = 0u;
    assert(coreDataTryReadVisionDebugToFlight(&output) == 0u);
    assert(memcmp(&output, &sentinel, sizeof(output)) == 0);

    /* 每轮before之后都插入新提交，三次碰撞后仍不得修改dst。 */
    source = frameAt(5u, 40.0f);
    memcpy((void *) &visionDebugRegion, &source, sizeof(source));
    output = sentinel;
    invalidateCount = 0u;
    forceCollision = 1u;
    assert(coreDataTryReadVisionDebugToFlight(&output) == 0u);
    assert(memcmp(&output, &sentinel, sizeof(output)) == 0);
    forceCollision = 0u;
    assert(coreDataTryReadVisionDebugToFlight(&output) == 1u);
    assert(output.magic == CORE_DATA_READY_MAGIC);
    assert(output.seq != 0u);

    puts("core_data_vision_debug_test: PASS");
    return 0;
}
