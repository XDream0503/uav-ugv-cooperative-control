#ifndef CORE3_LINK_CORE1_H
#define CORE3_LINK_CORE1_H

#include "observerLinkCore1Endpoint.h"

typedef observerLinkCore1EndpointStatus core3LinkCore1Status;

void core3LinkCore1Init(uint32_t tickMs);
void core3LinkCore1Poll(uint32_t tickMs);
void core3LinkCore1DrainRx(uint32_t tickMs);
void core3LinkCore1FlushControl(uint32_t tickMs);
void core3LinkCore1FlushTx(uint32_t tickMs);
void core3LinkCore1RxIsr(void);
void core3LinkCore1GetStatus(core3LinkCore1Status *status);
void core3LinkCore1FencePlanningFacts(void);
void core3LinkCore1SyncDesiredIdentity(void);
void core3LinkCore1PublishControlStatus(
    const observerLinkControlStatus *status, uint32_t tickMs);
uint8_t core3LinkCore1QueueViewOverlay(
    const observerLinkViewOverlay *overlay, uint32_t tickMs);
uint8_t core3LinkCore1QueueKvmControl(const observerLinkKvmControl *control);
uint8_t core3LinkCore1QueueKvmEvent(const observerLinkKvmEvent *event);
uint8_t core3LinkCore1TakeKvmAck(observerLinkKvmAck *ack);
uint8_t core3LinkCore1GetKvmMenuStatus(observerLinkKvmMenuStatus *status,
    uint32_t tickMs, uint32_t *ageMs);
uint8_t core3LinkCore1GetPlanningTrackSnapshot(
    observerLinkPlanningTrackSnapshot *snapshot,
    uint32_t tickMs, uint32_t timeoutMs, uint32_t *ageMs);
uint8_t core3LinkCore1QueueParamRequest(const uint8_t *payload, uint16_t length);
uint8_t core3LinkCore1TakeParamResponse(uint8_t *payload,
    uint16_t capacity, uint16_t *length);
uint8_t core3LinkCore1QueueParamGlobalState(
    const paramSyncGlobalState *state);
uint8_t core3LinkCore1TakeParamGlobalRequest(
    paramSyncGlobalRequest *request);
#endif /* CORE3_LINK_CORE1_H */
