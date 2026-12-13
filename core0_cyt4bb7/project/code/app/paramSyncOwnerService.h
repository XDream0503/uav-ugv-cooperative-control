#ifndef PARAM_SYNC_OWNER_SERVICE_H
#define PARAM_SYNC_OWNER_SERVICE_H

#include <stdint.h>

/* Core0 cm7_1 foreground owner service. Never call from an ISR. */
void paramSyncOwnerServiceInit(void);
void paramSyncOwnerServicePoll(void);
uint8_t paramSyncOwnerServiceMutationLocked(void);

#endif
