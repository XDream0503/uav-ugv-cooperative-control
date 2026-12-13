#ifndef CORE4_KVM_CORE4_H
#define CORE4_KVM_CORE4_H

#include <stdint.h>

#include "observerLinkProtocol.h"

#define CORE4_KVM_MAX_LEASE_MS (600u)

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
} core4KvmCore4Status;

void core4KvmCore4Init(uint32_t localSession);
void core4KvmCore4Poll(uint32_t tickMs);
void core4KvmCore4Revoke(void);
uint8_t core4KvmCore4ApplyControl(const observerLinkKvmControl *control, uint32_t tickMs);
uint8_t core4KvmCore4ApplyEvent(const observerLinkKvmEvent *event, uint32_t tickMs);
uint8_t core4KvmCore4TakeEvent(observerLinkKvmEvent *event);
uint8_t core4KvmCore4CompleteEvent(uint8_t result, uint8_t menuState,
    uint8_t homeReady, uint8_t action, uint8_t actionOk,
    uint32_t screenRevision);
uint8_t core4KvmCore4TakeAck(observerLinkKvmAck *ack);
void core4KvmCore4UpdateMenu(uint8_t menuState, uint8_t homeReady,
    uint8_t action, uint8_t actionOk, uint8_t feedbackActive,
    uint32_t screenRevision);
void core4KvmCore4GetMenuStatus(observerLinkKvmMenuStatus *status);
void core4KvmCore4GetStatus(core4KvmCore4Status *status);

#endif /* CORE4_KVM_CORE4_H */
