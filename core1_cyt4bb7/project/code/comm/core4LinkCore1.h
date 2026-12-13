#ifndef CORE4_LINK_CORE1_H
#define CORE4_LINK_CORE1_H

#include "observerLinkCore1Endpoint.h"

typedef observerLinkCore1EndpointStatus core4LinkCore1Status;

void core4LinkCore1Init(uint32_t tickMs);
void core4LinkCore1Poll(uint32_t tickMs);
void core4LinkCore1DrainRx(uint32_t tickMs);
void core4LinkCore1FlushControl(uint32_t tickMs);
void core4LinkCore1FlushTx(uint32_t tickMs);
void core4LinkCore1RxIsr(void);
void core4LinkCore1GetStatus(core4LinkCore1Status *status);
void core4LinkCore1FencePlanningFacts(void);
void core4LinkCore1SyncDesiredIdentity(void);
void core4LinkCore1PublishControlStatus(
    const observerLinkControlStatus *status, uint32_t tickMs);
uint8_t core4LinkCore1QueueViewOverlay(
    const observerLinkViewOverlay *overlay, uint32_t tickMs);
uint8_t core4LinkCore1QueueKvmControl(const observerLinkKvmControl *control);
uint8_t core4LinkCore1QueueKvmEvent(const observerLinkKvmEvent *event);
uint8_t core4LinkCore1TakeKvmAck(observerLinkKvmAck *ack);
uint8_t core4LinkCore1GetKvmMenuStatus(observerLinkKvmMenuStatus *status,
    uint32_t tickMs, uint32_t *ageMs);
uint8_t core4LinkCore1GetPlanningTrackSnapshot(
    observerLinkPlanningTrackSnapshot *snapshot,
    uint32_t tickMs, uint32_t timeoutMs, uint32_t *ageMs);
uint8_t core4LinkCore1QueueParamRequest(const uint8_t *payload, uint16_t length);
uint8_t core4LinkCore1TakeParamResponse(uint8_t *payload,
    uint16_t capacity, uint16_t *length);
uint8_t core4LinkCore1QueueParamGlobalState(
    const paramSyncGlobalState *state);
uint8_t core4LinkCore1TakeParamGlobalRequest(
    paramSyncGlobalRequest *request);
#endif /* CORE4_LINK_CORE1_H */
