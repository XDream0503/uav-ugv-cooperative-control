#ifndef PARAM_SYNC_OBSERVER_ROUTER_H
#define PARAM_SYNC_OBSERVER_ROUTER_H

#include <stdint.h>

void paramSyncObserverRouterInit(void);
void paramSyncObserverRouterPoll(uint32_t tickMs);

#endif
