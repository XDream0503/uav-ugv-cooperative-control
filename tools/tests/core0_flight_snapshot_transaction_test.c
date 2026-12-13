#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "coreDataTransfer.h"

extern volatile flightToVisionStruct flightRegion;
extern volatile coreDataFlightMarkerStruct flightMarkerRegion;

static uint32_t markerInvalidateCount;
static uint8_t forceMarkerCollision;
static uint64_t cleanedMarkerGeneration[2];
static uint8_t cleanedMarkerCount;

void coreDataTestClean(volatile void *address, int32_t size)
{
    (void) size;
    if ((address == (volatile void *) &flightMarkerRegion) &&
        (cleanedMarkerCount < 2u))
    {
        cleanedMarkerGeneration[cleanedMarkerCount] =
            flightMarkerRegion.generation;
        cleanedMarkerCount++;
    }
}

void coreDataTestInvalidate(volatile void *address, int32_t size)
{
    (void) size;
    if (address != (volatile void *) &flightMarkerRegion) return;
    markerInvalidateCount++;
    if ((forceMarkerCollision != 0u) && (markerInvalidateCount == 2u))
    {
        flightMarkerRegion.generation += 2u;
    }
}

void coreDataTestDsb(void) {}

static flightToVisionStruct makeFrame(float altitude, uint8_t core1Up)
{
    flightToVisionStruct frame;
    memset(&frame, 0, sizeof(frame));
    frame.cm70Ready = CORE_DATA_READY_MAGIC;
    frame.altMm = altitude;
    frame.tofHealthy = 1u;
    frame.core1LinkUp = core1Up;
    return frame;
}

int main(void)
{
    flightToVisionStruct source = makeFrame(1234.0f, 1u);
    flightToVisionStruct output;
    flightToVisionStruct sentinel = makeFrame(4321.0f, 0u);
    uint32_t generation = 0u;
    uint32_t generationSentinel = UINT32_C(0x55667788);

    memset((void *) &flightRegion, 0, sizeof(flightRegion));
    memset((void *) &flightMarkerRegion, 0, sizeof(flightMarkerRegion));
    coreDataWriteFlightToVision(&source);
    assert(cleanedMarkerCount == 2u);
    assert((cleanedMarkerGeneration[0] & 1u) != 0u);
    assert((cleanedMarkerGeneration[1] & 1u) == 0u);
    assert(cleanedMarkerGeneration[1] != 0u);

    memset(&output, 0, sizeof(output));
    assert(coreDataTryReadFlightToVision(&output, &generation) == 1u);
    assert(memcmp(&output, &source, sizeof(output)) == 0);
    assert(generation == cleanedMarkerGeneration[1]);

    output = sentinel;
    generation = generationSentinel;
    flightMarkerRegion.generation |= 1u;
    assert(coreDataTryReadFlightToVision(&output, &generation) == 0u);
    assert(memcmp(&output, &sentinel, sizeof(output)) == 0);
    assert(generation == generationSentinel);

    flightMarkerRegion.magic = CORE_DATA_READY_MAGIC;
    flightMarkerRegion.generation = 20u;
    memcpy((void *) &flightRegion, &source, sizeof(source));
    output = sentinel;
    generation = generationSentinel;
    markerInvalidateCount = 0u;
    forceMarkerCollision = 1u;
    assert(coreDataTryReadFlightToVision(&output, &generation) == 0u);
    assert(memcmp(&output, &sentinel, sizeof(output)) == 0);
    assert(generation == generationSentinel);

    forceMarkerCollision = 0u;
    markerInvalidateCount = 0u;
    assert(coreDataTryReadFlightToVision(&output, &generation) == 1u);
    assert(memcmp(&output, &source, sizeof(output)) == 0);
    assert(generation == flightMarkerRegion.generation);

    puts("core0_flight_snapshot_transaction_test: PASS");
    return 0;
}
