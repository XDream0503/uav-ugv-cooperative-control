#include "core3LinkCore1.h"

#include "cy_device_headers.h"
#include "observerLinkConfigCore1.h"
#include "zf_driver_uart.h"
#include "pinMap.h"

static observerLinkCore1EndpointContext g_core3Endpoint;

static const observerLinkCore1EndpointDescriptor g_core3Descriptor = {
    OBSERVER_CORE3_UART_NUM,
    OBSERVER_CORE3_UART_RX_PIN,
    OBSERVER_CORE3_UART_TX_PIN,
    OBSERVER_CORE3_UART_SCB,
    OBSERVER_LINK_ROLE_CORE3,
    OBSERVER_LINK_SOURCE_CORE3,
    OBSERVER_LINK_KVM_TARGET_CORE3,
    0u,
    observerLinkConfigCore1Provide,
    0};

void core3LinkCore1Init(uint32_t tickMs)
{
    (void) observerLinkCore1EndpointInit(&g_core3Endpoint, &g_core3Descriptor, tickMs);
}
void core3LinkCore1Poll(uint32_t tickMs)
{
    observerLinkCore1EndpointPoll(&g_core3Endpoint, tickMs);
}
void core3LinkCore1DrainRx(uint32_t tickMs)
{
    observerLinkCore1EndpointDrainRx(&g_core3Endpoint, tickMs);
}
void core3LinkCore1FlushControl(uint32_t tickMs)
{
    observerLinkCore1EndpointFlushControl(&g_core3Endpoint, tickMs);
}
void core3LinkCore1FlushTx(uint32_t tickMs)
{
    observerLinkCore1EndpointFlushTx(&g_core3Endpoint, tickMs);
}
void core3LinkCore1RxIsr(void)
{
    observerLinkCore1EndpointRxIsr(&g_core3Endpoint);
}
void core3LinkCore1GetStatus(core3LinkCore1Status *status)
{
    observerLinkCore1EndpointGetStatus(&g_core3Endpoint, status);
}
void core3LinkCore1FencePlanningFacts(void)
{
    observerLinkCore1EndpointFencePlanningFacts(&g_core3Endpoint);
}
void core3LinkCore1SyncDesiredIdentity(void)
{
    (void) observerLinkCore1EndpointSyncConfig(&g_core3Endpoint);
}
void core3LinkCore1PublishControlStatus(const observerLinkControlStatus *status, uint32_t tickMs)
{
    observerLinkCore1EndpointPublishControlStatus(&g_core3Endpoint, status, tickMs);
}
uint8_t core3LinkCore1QueueViewOverlay(const observerLinkViewOverlay *overlay, uint32_t tickMs)
{
    return observerLinkCore1EndpointQueueViewOverlay(&g_core3Endpoint, overlay, tickMs);
}
uint8_t core3LinkCore1QueueKvmControl(const observerLinkKvmControl *control)
{
    return observerLinkCore1EndpointQueueKvmControl(&g_core3Endpoint, control);
}
uint8_t core3LinkCore1QueueKvmEvent(const observerLinkKvmEvent *event)
{
    return observerLinkCore1EndpointQueueKvmEvent(&g_core3Endpoint, event);
}
uint8_t core3LinkCore1TakeKvmAck(observerLinkKvmAck *ack)
{
    return observerLinkCore1EndpointTakeKvmAck(&g_core3Endpoint, ack);
}
uint8_t core3LinkCore1GetKvmMenuStatus(observerLinkKvmMenuStatus *status, uint32_t tickMs, uint32_t *ageMs)
{
    return observerLinkCore1EndpointGetKvmMenuStatus(&g_core3Endpoint, status, tickMs, ageMs);
}
uint8_t core3LinkCore1GetPlanningTrackSnapshot(observerLinkPlanningTrackSnapshot *snapshot, uint32_t tickMs, uint32_t timeoutMs, uint32_t *ageMs)
{
    return observerLinkCore1EndpointGetPlanningTrackSnapshot(&g_core3Endpoint, snapshot, tickMs, timeoutMs, ageMs);
}
uint8_t core3LinkCore1QueueParamRequest(const uint8_t *payload, uint16_t length)
{
    return observerLinkCore1EndpointQueueParamRequest(&g_core3Endpoint, payload, length);
}
uint8_t core3LinkCore1TakeParamResponse(uint8_t *payload, uint16_t capacity, uint16_t *length)
{
    return observerLinkCore1EndpointTakeParamResponse(&g_core3Endpoint, payload, capacity, length);
}

uint8_t core3LinkCore1QueueParamGlobalState(
    const paramSyncGlobalState *state)
{
    return observerLinkCore1EndpointQueueParamGlobalState(
        &g_core3Endpoint, state);
}

uint8_t core3LinkCore1TakeParamGlobalRequest(
    paramSyncGlobalRequest *request)
{
    return observerLinkCore1EndpointTakeParamGlobalRequest(
        &g_core3Endpoint, request);
}
