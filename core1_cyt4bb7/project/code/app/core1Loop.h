#ifndef _CORE1LOOP_H_
#define _CORE1LOOP_H_

#include <stdint.h>

typedef struct
{
    uint32_t seq;
    uint8_t valid;
    uint8_t dispatchEnable;
    uint8_t barrier;
    uint8_t standalone;
    uint8_t systemPhase;
} core1RuntimePlanSnapshotStruct;

typedef struct
{
    uint8_t valid;
    uint8_t fresh;
    uint8_t holding;
    uint8_t sourceId;
    uint16_t trackId;
    uint16_t size;
    uint16_t controlX;
    uint16_t controlY;
} core1RuntimeDisplayTargetSnapshotStruct;

void processInit(void);
void pitProcess0(void);
void whileProcess(void);
void core1RuntimeGetPlanSnapshot(core1RuntimePlanSnapshotStruct *out);
void core1RuntimeGetDisplayTargetSnapshot(
    core1RuntimeDisplayTargetSnapshotStruct *out);
uint32_t core1RuntimeGetTickMs(void);

#endif
