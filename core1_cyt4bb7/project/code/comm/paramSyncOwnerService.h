#ifndef PARAM_SYNC_OWNER_SERVICE_H
#define PARAM_SYNC_OWNER_SERVICE_H

#include <stdint.h>

void paramSyncOwnerServiceInit(void);
void paramSyncOwnerServicePoll(void);
uint8_t paramSyncOwnerServiceMutationLocked(void);

#endif
