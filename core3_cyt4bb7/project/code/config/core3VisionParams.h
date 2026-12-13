#ifndef CORE3_VISION_PARAMS_H
#define CORE3_VISION_PARAMS_H

#include <stdint.h>

#include "configCore3VisionParams.h"

typedef struct
{
    uint16_t exposure;
    uint32_t hudPeriodMs;
    uint32_t previewPeriodMs;
    uint32_t statsPeriodMs;
    uint16_t binaryLow;
    uint16_t binaryHigh;
    uint16_t legacyCannyLow;
    uint16_t legacyCannyHigh;
} core3VisionParamsStruct;

void core3VisionParamsLoadDefaults(core3VisionParamsStruct *params);
void core3VisionParamsSanitize(core3VisionParamsStruct *params);
void core3VisionParamsSetInitial(const core3VisionParamsStruct *params);
void core3VisionParamsCommit(const core3VisionParamsStruct *params);
const core3VisionParamsStruct *core3VisionParamsGetActive(void);
uint32_t core3VisionParamsGetRevision(void);

#endif /* CORE3_VISION_PARAMS_H */
