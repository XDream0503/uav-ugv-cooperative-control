#ifndef CORE2_PARAM_SYNC_OWNER_SERVICE_H
#define CORE2_PARAM_SYNC_OWNER_SERVICE_H

#include <stdint.h>

void core2ParamSyncOwnerServiceInit(void);
void core2ParamSyncOwnerServicePoll(void);
uint8_t core2ParamSyncOwnerServiceMutationLocked(void);
uint32_t core2ParamSyncOwnerBootGeneration(void);

#endif
