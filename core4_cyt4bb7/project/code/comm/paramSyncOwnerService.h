#ifndef CORE4_PARAM_SYNC_OWNER_SERVICE_H
#define CORE4_PARAM_SYNC_OWNER_SERVICE_H

#include <stdint.h>

void core4ParamSyncOwnerServiceInit(void);
void core4ParamSyncOwnerServicePoll(void);
uint8_t core4ParamSyncOwnerServiceMutationLocked(void);

#endif
