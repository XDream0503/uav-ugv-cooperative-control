#include "core4LinkCore1.h"

#include "cy_device_headers.h"
#include "observerLinkConfigCore1.h"
#include "zf_driver_uart.h"
#include "pinMap.h"

static observerLinkCore1EndpointContext g_core4Endpoint;

static const observerLinkCore1EndpointDescriptor g_core4Descriptor = {
    OBSERVER_CORE4_UART_NUM,
    OBSERVER_CORE4_UART_RX_PIN,
    OBSERVER_CORE4_UART_TX_PIN,
    OBSERVER_CORE4_UART_SCB,
    OBSERVER_LINK_ROLE_CORE4,
    OBSERVER_LINK_SOURCE_CORE4,
    OBSERVER_LINK_KVM_TARGET_CORE4,
    0u,
    observerLinkConfigCore1Provide,
    0};

void core4LinkCore1Init(uint32_t tickMs)
{
    (void) observerLinkCore1EndpointInit(&g_core4Endpoint, &g_core4Descriptor, tickMs);
}
void core4LinkCore1Poll(uint32_t tickMs)
{
    observerLinkCore1EndpointPoll(&g_core4Endpoint, tickMs);
}
void core4LinkCore1DrainRx(uint32_t tickMs)
{
    observerLinkCore1EndpointDrainRx(&g_core4Endpoint, tickMs);
}
void core4LinkCore1FlushControl(uint32_t tickMs)
{
    observerLinkCore1EndpointFlushControl(&g_core4Endpoint, tickMs);
}
void core4LinkCore1FlushTx(uint32_t tickMs)
{
    observerLinkCore1EndpointFlushTx(&g_core4Endpoint, tickMs);
}
void core4LinkCore1RxIsr(void)
{
    observerLinkCore1EndpointRxIsr(&g_core4Endpoint);
}
void core4LinkCore1GetStatus(core4LinkCore1Status *status)
{
    observerLinkCore1EndpointGetStatus(&g_core4Endpoint, status);
}
void core4LinkCore1FencePlanningFacts(void)
{
    observerLinkCore1EndpointFencePlanningFacts(&g_core4Endpoint);
}
void core4LinkCore1SyncDesiredIdentity(void)
{
    (void) observerLinkCore1EndpointSyncConfig(&g_core4Endpoint);
}
void core4LinkCore1PublishControlStatus(const observerLinkControlStatus *status, uint32_t tickMs)
{
    observerLinkCore1EndpointPublishControlStatus(&g_core4Endpoint, status, tickMs);
}
uint8_t core4LinkCore1QueueViewOverlay(const observerLinkViewOverlay *overlay, uint32_t tickMs)
{
    return observerLinkCore1EndpointQueueViewOverlay(&g_core4Endpoint, overlay, tickMs);
}
uint8_t core4LinkCore1QueueKvmControl(const observerLinkKvmControl *control)
{
    return observerLinkCore1EndpointQueueKvmControl(&g_core4Endpoint, control);
}
uint8_t core4LinkCore1QueueKvmEvent(const observerLinkKvmEvent *event)
{
    return observerLinkCore1EndpointQueueKvmEvent(&g_core4Endpoint, event);
}
uint8_t core4LinkCore1TakeKvmAck(observerLinkKvmAck *ack)
{
    return observerLinkCore1EndpointTakeKvmAck(&g_core4Endpoint, ack);
}
uint8_t core4LinkCore1GetKvmMenuStatus(observerLinkKvmMenuStatus *status, uint32_t tickMs, uint32_t *ageMs)
{
    return observerLinkCore1EndpointGetKvmMenuStatus(&g_core4Endpoint, status, tickMs, ageMs);
}
uint8_t core4LinkCore1GetPlanningTrackSnapshot(observerLinkPlanningTrackSnapshot *snapshot, uint32_t tickMs, uint32_t timeoutMs, uint32_t *ageMs)
{
    return observerLinkCore1EndpointGetPlanningTrackSnapshot(&g_core4Endpoint, snapshot, tickMs, timeoutMs, ageMs);
}
uint8_t core4LinkCore1QueueParamRequest(const uint8_t *payload, uint16_t length)
{
    return observerLinkCore1EndpointQueueParamRequest(&g_core4Endpoint, payload, length);
}
uint8_t core4LinkCore1TakeParamResponse(uint8_t *payload, uint16_t capacity, uint16_t *length)
{
    return observerLinkCore1EndpointTakeParamResponse(&g_core4Endpoint, payload, capacity, length);
}

uint8_t core4LinkCore1QueueParamGlobalState(
    const paramSyncGlobalState *state)
{
    return observerLinkCore1EndpointQueueParamGlobalState(
        &g_core4Endpoint, state);
}

uint8_t core4LinkCore1TakeParamGlobalRequest(
    paramSyncGlobalRequest *request)
{
    return observerLinkCore1EndpointTakeParamGlobalRequest(
        &g_core4Endpoint, request);
}
