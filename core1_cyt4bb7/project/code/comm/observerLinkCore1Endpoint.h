#ifndef OBSERVER_LINK_CORE1_ENDPOINT_H
#define OBSERVER_LINK_CORE1_ENDPOINT_H

#include <stdint.h>

#include "observerLinkProtocol.h"

#define OBSERVER_LINK_CORE1_ENDPOINT_CONTEXT_BYTES (8192u)

typedef uint8_t (*observerLinkCore1ConfigProvider)(void *providerContext,
    uint8_t sourceId,
    observerLinkSharedConfig *config);

typedef struct
{
    uint32_t uart;
    uint32_t rxPin;
    uint32_t txPin;
    volatile void *scb;
    uint8_t expectedRole;
    uint8_t sourceId;
    uint8_t kvmTarget;
    uint8_t padding;
    observerLinkCore1ConfigProvider configProvider;
    void *configProviderContext;
} observerLinkCore1EndpointDescriptor;

typedef struct
{
    uint8_t sourceId;
    uint8_t online;
    uint8_t protocolCompatible;
    uint8_t planningCompatible;
    uint8_t algorithmsReady;
    uint8_t configProviderValid;
    uint8_t configCompatible;
    uint8_t configAckStatus;
    uint8_t configAckReason;
    uint8_t configAckDesiredMode;
    uint8_t desiredMode;
    uint8_t appliedMode;
    uint8_t cameraControlState;
    uint8_t healthValid;
    uint16_t padding;
    uint32_t localSession;
    uint32_t peerSession;
    uint32_t peerCapabilities;
    uint32_t desiredRevision;
    uint32_t desiredHash;
    uint32_t configAckRevision;
    uint32_t configAckHash;
    uint32_t lastValidRxTickMs;
    uint32_t rxFrames;
    uint32_t txFrames;
    uint32_t txFailures;
    uint32_t txDeferred;
    observerLinkDiagnostics localDiagnostics;
    observerLinkDiagnostics peerDiagnostics;
    uint32_t peerDiagnosticsTickMs;
    uint32_t configAckTickMs;
    uint32_t planningSnapshots;
    uint32_t planningReassemblyDrops;
    observerLinkControlStatus controlStatus;
    uint32_t controlStatusTickMs;
    observerLinkHealth health;
    uint32_t healthTickMs;
} observerLinkCore1EndpointStatus;

typedef union
{
    uint64_t align64;
    void *alignPointer;
    uint8_t bytes[OBSERVER_LINK_CORE1_ENDPOINT_CONTEXT_BYTES];
} observerLinkCore1EndpointContext;

uint8_t observerLinkCore1EndpointInit(observerLinkCore1EndpointContext *context,
    const observerLinkCore1EndpointDescriptor *descriptor,
    uint32_t tickMs);
void observerLinkCore1EndpointPoll(observerLinkCore1EndpointContext *context,
    uint32_t tickMs);
void observerLinkCore1EndpointDrainRx(observerLinkCore1EndpointContext *context,
    uint32_t tickMs);
void observerLinkCore1EndpointFlushControl(observerLinkCore1EndpointContext *context,
    uint32_t tickMs);
void observerLinkCore1EndpointFlushTx(observerLinkCore1EndpointContext *context,
    uint32_t tickMs);
void observerLinkCore1EndpointRxIsr(observerLinkCore1EndpointContext *context);
void observerLinkCore1EndpointGetStatus(
    observerLinkCore1EndpointContext *context,
    observerLinkCore1EndpointStatus *status);
void observerLinkCore1EndpointFencePlanningFacts(
    observerLinkCore1EndpointContext *context);
uint8_t observerLinkCore1EndpointSyncConfig(
    observerLinkCore1EndpointContext *context);
void observerLinkCore1EndpointPublishControlStatus(
    observerLinkCore1EndpointContext *context,
    const observerLinkControlStatus *status,
    uint32_t tickMs);
uint8_t observerLinkCore1EndpointQueueViewOverlay(
    observerLinkCore1EndpointContext *context,
    const observerLinkViewOverlay *overlay,
    uint32_t tickMs);
uint8_t observerLinkCore1EndpointQueueKvmControl(
    observerLinkCore1EndpointContext *context,
    const observerLinkKvmControl *control);
uint8_t observerLinkCore1EndpointQueueKvmEvent(
    observerLinkCore1EndpointContext *context,
    const observerLinkKvmEvent *event);
uint8_t observerLinkCore1EndpointTakeKvmAck(
    observerLinkCore1EndpointContext *context,
    observerLinkKvmAck *ack);
uint8_t observerLinkCore1EndpointGetKvmMenuStatus(
    observerLinkCore1EndpointContext *context,
    observerLinkKvmMenuStatus *status,
    uint32_t tickMs,
    uint32_t *ageMs);
uint8_t observerLinkCore1EndpointGetPlanningTrackSnapshot(
    observerLinkCore1EndpointContext *context,
    observerLinkPlanningTrackSnapshot *snapshot,
    uint32_t tickMs,
    uint32_t timeoutMs,
    uint32_t *ageMs);
uint8_t observerLinkCore1EndpointQueueParamRequest(
    observerLinkCore1EndpointContext *context, const uint8_t *payload,
    uint16_t length);
uint8_t observerLinkCore1EndpointTakeParamResponse(
    observerLinkCore1EndpointContext *context, uint8_t *payload,
    uint16_t capacity, uint16_t *length);
uint8_t observerLinkCore1EndpointQueueParamGlobalState(
    observerLinkCore1EndpointContext *context,
    const paramSyncGlobalState *state);
uint8_t observerLinkCore1EndpointTakeParamGlobalRequest(
    observerLinkCore1EndpointContext *context,
    paramSyncGlobalRequest *request);
#endif /* OBSERVER_LINK_CORE1_ENDPOINT_H */
