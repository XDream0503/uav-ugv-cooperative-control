#ifndef CORE3_PARAM_SYNC_OWNER_SERVICE_H
#define CORE3_PARAM_SYNC_OWNER_SERVICE_H

#include <stdint.h>

void core3ParamSyncOwnerServiceInit(void);
void core3ParamSyncOwnerServicePoll(void);
uint8_t core3ParamSyncOwnerServiceMutationLocked(void);

#endif
