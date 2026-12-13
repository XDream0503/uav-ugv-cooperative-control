#ifndef OBSERVER_LINK_CONFIG_CORE1_H
#define OBSERVER_LINK_CONFIG_CORE1_H

#include <stdint.h>

#include "observerLinkProtocol.h"

/* C3使用当前v48持久化sharedConfigRevision seed；C4按独立endpoint localSession
 * 建立本次运行revision seed。两端hash/APPLIED身份互不递增或覆盖。 */
uint8_t observerLinkConfigCore1Provide(void *providerContext,
    uint8_t sourceId,
    observerLinkSharedConfig *config);

#endif /* OBSERVER_LINK_CONFIG_CORE1_H */
