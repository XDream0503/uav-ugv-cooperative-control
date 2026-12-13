#ifndef OBSERVER_LINK_CORE4_H
#define OBSERVER_LINK_CORE4_H

#include <stdint.h>

#include "observerLinkProtocol.h"

#define CORE4_LINK_PARAM_GLOBAL_STATE_LOST_MS (300u)

typedef struct
{
    uint8_t online;
    uint8_t protocolCompatible;
    uint8_t planningCompatible;
    uint8_t configStatus;
    uint8_t configReason;
    uint8_t stagedMode;
    uint8_t appliedMode;
    uint8_t cameraControlState;
    uint8_t cameraControlValid;
    uint8_t lastKnownCameraControlState;
    uint8_t controlStatusValid;
    uint32_t localSession;
    uint32_t ownerSession;
    uint32_t bindingEpoch;
    uint32_t peerCapabilities;
    uint32_t stagedRevision;
    uint32_t stagedHash;
    uint32_t appliedRevision;
    uint32_t appliedHash;
    uint32_t lastValidRxTickMs;
    uint32_t rxFrames;
    uint32_t txFrames;
    uint32_t txFailures;
    uint32_t txDeferred;
    observerLinkDiagnostics localDiagnostics;
    observerLinkDiagnostics peerDiagnostics;
    uint32_t peerDiagnosticsTickMs;
    uint32_t cameraControlTickMs;
    observerLinkControlStatus controlStatus;
    uint8_t viewOverlayValid;
    uint32_t viewOverlayTickMs;
    observerLinkViewOverlay viewOverlay;
} core4LinkCore4Status;

void core4LinkCore4Init(uint32_t tickMs);
void core4LinkCore4SetVisionReady(uint8_t ready);
void core4LinkCore4Poll(uint32_t tickMs);
void core4LinkCore4FlushControl(uint32_t tickMs);
void core4LinkCore4FlushTx(uint32_t tickMs);
void core4LinkCore4RxIsr(void);
void core4LinkCore4GetStatus(core4LinkCore4Status *status);
uint32_t core4LinkCore4GetLocalBootGeneration(void);
uint8_t core4LinkCore4GetStagedConfig(observerLinkSharedConfig *config);
uint8_t core4LinkCore4MarkConfigApplied(uint32_t ownerSession,
    uint32_t revision,
    uint32_t hash,
    uint8_t appliedMode);
uint8_t core4LinkCore4TakeKvmControl(observerLinkKvmControl *control);
uint8_t core4LinkCore4TakeKvmEvent(observerLinkKvmEvent *event);
uint8_t core4LinkCore4QueueKvmAck(const observerLinkKvmAck *ack);
uint8_t core4LinkCore4QueueKvmMenuStatus(const observerLinkKvmMenuStatus *status);
uint8_t core4LinkCore4QueuePlanningTrackSnapshot(
    const observerLinkPlanningTrackSnapshot *snapshot);
uint8_t core4LinkCore4PublishHealth(const observerLinkHealth *health);
uint8_t core4LinkCore4GetViewOverlay(observerLinkViewOverlay *overlay,
    uint32_t tickMs, uint32_t timeoutMs, uint32_t *ageMs);
uint8_t core4LinkCore4QueueParamGlobalRequest(
    const paramSyncGlobalRequest *request);
uint8_t core4LinkCore4TakeParamGlobalState(paramSyncGlobalState *state);
uint8_t core4LinkCore4IsParamGlobalStateValid(void);

#endif /* OBSERVER_LINK_CORE4_H */
