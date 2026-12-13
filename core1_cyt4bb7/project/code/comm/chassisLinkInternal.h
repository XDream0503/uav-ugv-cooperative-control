#ifndef CHASSIS_LINK_INTERNAL_H
#define CHASSIS_LINK_INTERNAL_H

#include <stdint.h>

#include "chassisLink.h"
#include "THVD1450_protocol.h"

uint8_t chassisLinkDecodeReply(const thvd1450FrameStruct* frame,
    chassisLinkReplyStruct* decoded);

#endif
