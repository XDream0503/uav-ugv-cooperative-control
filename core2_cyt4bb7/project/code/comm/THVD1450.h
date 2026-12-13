#ifndef _THVD1450_H_
#define _THVD1450_H_

#include <stdint.h>

#include "THVD1450_protocol.h"

typedef enum
{
    THVD1450_MODE_RECEIVE = 0u,
    THVD1450_MODE_TRANSMIT,
} thvd1450ModeEnum;

void thvd1450Init(void);
void thvd1450SetMode(thvd1450ModeEnum mode);

void thvd1450Poll(void);
void thvd1450RxIrqHandler(void);

thvd1450StatusEnum thvd1450ReadFrame(thvd1450FrameStruct *frame);

thvd1450StatusEnum thvd1450SendBytes(const uint8_t *payload, uint8_t length);

#endif // _THVD1450_H_
