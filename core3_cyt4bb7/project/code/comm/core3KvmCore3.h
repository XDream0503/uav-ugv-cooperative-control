#ifndef CORE3_KVM_CORE3_H
#define CORE3_KVM_CORE3_H

#include <stdint.h>

#include "observerLinkProtocol.h"

#define CORE3_KVM_MAX_LEASE_MS (600u)

typedef struct
{
    uint32_t localSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t expectedSeq;
    uint32_t leaseDeadlineMs;
    uint8_t leaseValid;
    uint8_t eventPending;
    uint8_t ackPending;
} core3KvmCore3Status;

void core3KvmCore3Init(uint32_t localSession);
void core3KvmCore3Poll(uint32_t tickMs);
void core3KvmCore3Revoke(void);
uint8_t core3KvmCore3ApplyControl(const observerLinkKvmControl *control, uint32_t tickMs);
uint8_t core3KvmCore3ApplyEvent(const observerLinkKvmEvent *event, uint32_t tickMs);
uint8_t core3KvmCore3TakeEvent(observerLinkKvmEvent *event);
uint8_t core3KvmCore3CompleteEvent(uint8_t result, uint8_t menuState,
    uint8_t homeReady, uint8_t action, uint8_t actionOk,
    uint32_t screenRevision);
uint8_t core3KvmCore3TakeAck(observerLinkKvmAck *ack);
void core3KvmCore3UpdateMenu(uint8_t menuState, uint8_t homeReady,
    uint8_t action, uint8_t actionOk, uint8_t feedbackActive,
    uint32_t screenRevision);
void core3KvmCore3GetMenuStatus(observerLinkKvmMenuStatus *status);
void core3KvmCore3GetStatus(core3KvmCore3Status *status);

#endif /* CORE3_KVM_CORE3_H */
