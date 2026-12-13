#ifndef VISION_PARAMS_INTERNAL_H
#define VISION_PARAMS_INTERNAL_H

#include "visionParams.h"

/* 仅persistence与本实现可用的私有存储入口；业务模块不得包含本头。 */
visionParamsStruct *visionParamsRepositoryMutable(void);
void visionParamsClamp(void);

#define visionParams (*visionParamsRepositoryMutable())

#endif
