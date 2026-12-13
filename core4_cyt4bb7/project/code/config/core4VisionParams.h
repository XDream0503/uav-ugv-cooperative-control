#ifndef CORE4_VISION_PARAMS_H
#define CORE4_VISION_PARAMS_H

#include <stdint.h>

#include "configCore4VisionParams.h"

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
} core4VisionParamsStruct;

void core4VisionParamsLoadDefaults(core4VisionParamsStruct *params);
void core4VisionParamsSanitize(core4VisionParamsStruct *params);
void core4VisionParamsSetInitial(const core4VisionParamsStruct *params);
void core4VisionParamsCommit(const core4VisionParamsStruct *params);
const core4VisionParamsStruct *core4VisionParamsGetActive(void);
uint32_t core4VisionParamsGetRevision(void);

#endif /* CORE4_VISION_PARAMS_H */
