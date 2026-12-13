#include "core4Runtime.h"

#include <string.h>

#include "configCore4Runtime.h"
#include "configBeaconTrack.h"
#include "core4CameraService.h"
#include "core4Diagnostics.h"
#include "core4Menu.h"
#include "core4LinkCore4.h"
#include "core4KvmCore4.h"
#include "core4VisionParams.h"
#include "core4VisionParamsPersistence.h"
#include "core4VisionPipeline.h"
#include "observerKvmBindingGuard.h"
#include "zf_driver_pit.h"

static volatile uint32_t g_tickMs;
static volatile uint8_t g_tickDue;

static core4RuntimeStatus g_status;
static core4VisionObservation g_latestObservation;
static core4CameraSnapshot g_latestSnapshot;
static uint8_t g_cameraInitialized;
static uint8_t g_recoveryFrameStreak;
static uint32_t g_lastInitAttemptTickMs;
static uint32_t g_lastFrameTickMs;
static uint32_t g_statsWindowStartTickMs;
static uint32_t g_statsWindowFrames;
static uint32_t g_lastHudTickMs;
static uint32_t g_lastPreviewTickMs;
static uint32_t g_lastMenuRenderTickMs;
static uint32_t g_lastRenderedMenuRevision;
static uint32_t g_lastCameraConfigAttemptTickMs;
static uint32_t g_lastCameraConfigAttemptRevision;
static uint32_t g_lastAppliedCameraConfigRevision;
static observerKvmBindingGuard g_kvmBindingGuard;
static uint32_t g_lastKvmLocalSession;
static uint32_t g_lastKvmMenuTickMs;
static uint32_t g_lastKvmMenuRevision;
static observerLinkKvmEvent g_pendingKvmEvent;
static observerLinkKvmAck g_pendingKvmAck;
static observerLinkKvmMenuStatus g_pendingKvmMenu;
static uint8_t g_pendingKvmEventValid;
static uint8_t g_pendingKvmAckValid;
static uint8_t g_pendingKvmMenuValid;
static uint32_t g_linkReadyStableStartMs;
static uint32_t g_rejoinBarrierUntilMs;
static uint8_t g_localStandalone;
static uint32_t g_initSummaryUntilMs;
static uint8_t g_initSummaryLastSecond;
static uint8_t g_menuConfirmedSwitchedAway;

#define CORE4_INITIAL_LINK_WAIT_MS (2000u)
#define CORE4_REJOIN_STABLE_MS      (2000u)

static void core4RuntimePublishMenuKvmRoute(void)
{
    if (g_status.controlStatusValid != 0u)
    {
        if (g_status.kvmDesiredTarget == OBSERVER_LINK_KVM_TARGET_CORE4)
            g_menuConfirmedSwitchedAway = 0u;
        else if ((g_status.kvmDesiredTarget == OBSERVER_LINK_KVM_TARGET_CORE0) ||
            (g_status.kvmDesiredTarget == OBSERVER_LINK_KVM_TARGET_CORE1) ||
            (g_status.kvmDesiredTarget == OBSERVER_LINK_KVM_TARGET_CORE3))
            g_menuConfirmedSwitchedAway = 1u;
        core4MenuSetKvmRoute(g_status.kvmDesiredTarget,
            g_status.kvmInputOwner);
    }
    else if ((g_status.kvmControlOwned != 0u) &&
        (g_menuConfirmedSwitchedAway == 0u))
    {
        g_status.kvmDesiredTarget = OBSERVER_LINK_KVM_TARGET_CORE4;
        g_status.kvmInputOwner = OBSERVER_LINK_KVM_TARGET_CORE4;
        core4MenuSetKvmRoute(g_status.kvmDesiredTarget,
            g_status.kvmInputOwner);
    }
}

static void core4RuntimeClearKvmPending(void)
{
    memset(&g_pendingKvmEvent, 0, sizeof(g_pendingKvmEvent));
    memset(&g_pendingKvmAck, 0, sizeof(g_pendingKvmAck));
    memset(&g_pendingKvmMenu, 0, sizeof(g_pendingKvmMenu));
    g_pendingKvmEventValid = 0u;
    g_pendingKvmAckValid = 0u;
    g_pendingKvmMenuValid = 0u;
}

static uint8_t core4RuntimeFlashLoadFailed(core4VisionParamsLoadStatus status)
{
    switch (status)
    {
        case CORE4_VISION_PARAMS_LOAD_VALID:
        case CORE4_VISION_PARAMS_LOAD_BLANK_INITIALIZED:
        case CORE4_VISION_PARAMS_LOAD_DEFAULTS_REWRITTEN:
            return 0u;
        default:
            return 1u;
    }
}

static uint8_t core4RuntimeInitSummaryActive(uint32_t tickMs)
{
    return (uint8_t) ((g_initSummaryUntilMs != 0u) &&
        ((int32_t) (g_initSummaryUntilMs - tickMs) > 0));
}

static void core4RuntimeUpdateLocalPhase(uint32_t tickMs)
{
    if (g_status.core1LinkReady == 0u)
    {
        g_linkReadyStableStartMs = 0u;
        if ((g_localStandalone != 0u) || (tickMs >= CORE4_INITIAL_LINK_WAIT_MS))
        {
            g_localStandalone = 1u;
            g_status.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_STANDALONE;
            g_status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_STANDALONE;
            g_status.primaryReason = OBSERVER_LINK_REASON_CORE1_LINK;
        }
        else
        {
            g_status.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_LINK_WAIT;
            g_status.primaryReason = OBSERVER_LINK_REASON_CORE1_LINK;
        }
        return;
    }
    if (g_localStandalone != 0u)
    {
        if (g_linkReadyStableStartMs == 0u) g_linkReadyStableStartMs = tickMs;
        g_status.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_REJOIN;
        g_status.systemFlags |= OBSERVER_LINK_SYSTEM_FLAG_REJOIN;
        g_status.primaryReason = OBSERVER_LINK_REASON_CORE1_LINK;
        if ((uint32_t) (tickMs - g_linkReadyStableStartMs) >= CORE4_REJOIN_STABLE_MS)
        {
            /* 规划重入只建立规划屏障，不得撤销正交的KVM租约或在途ACK。 */
            g_localStandalone = 0u;
            g_linkReadyStableStartMs = 0u;
            g_rejoinBarrierUntilMs = tickMs + CORE4_RUNTIME_PIT_MS;
        }
        return;
    }
    if ((g_rejoinBarrierUntilMs != 0u) &&
        ((int32_t) (g_rejoinBarrierUntilMs - tickMs) > 0))
    {
        g_status.controlFlags |= OBSERVER_LINK_CONTROL_FLAG_BARRIER_REQUIRED;
        g_status.primaryReason = OBSERVER_LINK_REASON_BARRIER;
    }
    else
    {
        g_rejoinBarrierUntilMs = 0u;
    }
}

static void core4RuntimeBuildStandaloneConfig(observerLinkSharedConfig *config)
{
    memset(config, 0, sizeof(*config));
    config->revision = 1u;
    config->detectMode = 1u;
    config->maxBeacons = 8u;
    config->edgePredictionHoldMs = VISION_TRACK_EDGE_PREDICTION_HOLD_MS_DEFAULT;
    config->sourceId = OBSERVER_LINK_SOURCE_CORE4;
    config->profileVersion = 1u;
    config->c1BorderEnterLeft = VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT;
    config->c1BorderEnterRight = VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT;
    config->c1BorderEnterTop = VISION_TRACK_BORDER_ENTER_TOP_DEFAULT;
    config->c1BorderEnterBottom = VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT;
    config->c1BorderExitLeft = VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT;
    config->c1BorderExitRight = VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT;
    config->c1BorderExitTop = VISION_TRACK_BORDER_EXIT_TOP_DEFAULT;
    config->c1BorderExitBottom = VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT;
    config->observerBorderEnterLeft = VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT;
    config->observerBorderEnterRight = VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT;
    config->observerBorderEnterTop = VISION_TRACK_BORDER_ENTER_TOP_DEFAULT;
    config->observerBorderEnterBottom = VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT;
    config->observerBorderExitLeft = VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT;
    config->observerBorderExitRight = VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT;
    config->observerBorderExitTop = VISION_TRACK_BORDER_EXIT_TOP_DEFAULT;
    config->observerBorderExitBottom = VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT;
    config->c1EdgeBandLeft = VISION_TRACK_EDGE_BAND_C1_LEFT_DEFAULT;
    config->c1EdgeBandRight = VISION_TRACK_EDGE_BAND_C1_RIGHT_DEFAULT;
    config->c1EdgeBandTop = VISION_TRACK_EDGE_BAND_C1_TOP_DEFAULT;
    config->c1EdgeBandBottom = VISION_TRACK_EDGE_BAND_C1_BOTTOM_DEFAULT;
    config->observerEdgeBandLeft = VISION_TRACK_EDGE_BAND_OBSERVER_LEFT_DEFAULT;
    config->observerEdgeBandRight = VISION_TRACK_EDGE_BAND_OBSERVER_RIGHT_DEFAULT;
    config->observerEdgeBandTop = VISION_TRACK_EDGE_BAND_OBSERVER_TOP_DEFAULT;
    config->observerEdgeBandBottom = VISION_TRACK_EDGE_BAND_OBSERVER_BOTTOM_DEFAULT;
    config->beaconSizeMin = 1u;
    config->beaconSizeMax = 5000u;
    config->beaconEccMax = 8.0f;
    config->beaconBrightnessMin = 40u;
    config->beaconMaxEndpoints = 20u;
    config->beaconFillMin = 0.05f;
    config->beaconHuMax = 60.0f;
    config->beaconHuAreaMin = 1u;
    config->trackMaxAssocDist = 6.0f;
    config->trackSizeRatioMax = 2.0f;
    config->trackConfirmHits = 3u;
    config->trackDropMisses = 4u;
    config->trackCoastMisses = 2u;
    config->trackPositionAlpha = 1.0f;
    config->trackSizeAlpha = 1.0f;
    config->trackAreaVelAlpha = 0.35f;
    config->trackAssocScoreMax = 1.75f;
    config->trackAssocAreaWeight = 0.45f;
    config->trackAssocAreaVelWeight = 0.35f;
    config->beaconHuTemplate[0] = 0.180488205803f;
    config->beaconHuTemplate[1] = 0.0079012345679f;
    config->beaconHuTemplate[2] = 0.000123277089059f;
    config->beaconHuTemplate[3] = 0.00000801787369286f;
    config->hash = observerLinkSharedConfigHash(config);
}

static void core4RuntimeProcessKvm(uint32_t tickMs)
{
    core4LinkCore4Status linkStatus;
    observerLinkKvmControl control;
    observerLinkKvmEvent event;
    core4KvmCore4Status kvmStatus;
    core4MenuView view;
    observerKvmBindingAction bindingAction;
    uint8_t handled;

    core4LinkCore4GetStatus(&linkStatus);
    bindingAction = observerKvmBindingGuardObserve(&g_kvmBindingGuard,
        linkStatus.ownerSession, linkStatus.bindingEpoch);
    if (bindingAction != OBSERVER_KVM_BINDING_UNCHANGED)
    {
        if (bindingAction == OBSERVER_KVM_BINDING_REBOUND)
            core4KvmCore4Revoke();
        core4RuntimeClearKvmPending();
    }
    if (g_status.kvmLinkReady == 0u)
    {
        core4KvmCore4Revoke();
        core4RuntimeClearKvmPending();
    }
    core4KvmCore4Poll(tickMs);
    while (core4LinkCore4TakeKvmControl(&control) != 0u)
    {
        if (g_status.kvmLinkReady != 0u)
        {
            (void) core4KvmCore4ApplyControl(&control, tickMs);
        }
    }
    if (g_pendingKvmEventValid == 0u)
    {
        g_pendingKvmEventValid = core4LinkCore4TakeKvmEvent(
            &g_pendingKvmEvent);
    }
    if ((g_pendingKvmEventValid != 0u) &&
        (core4KvmCore4ApplyEvent(&g_pendingKvmEvent, tickMs) != 0u))
    {
        g_pendingKvmEventValid = 0u;
    }
    if (core4KvmCore4TakeEvent(&event) != 0u)
    {
        handled = core4MenuSubmitKey((core4MenuKey) event.keyId,
            (core4MenuPress) event.keyState);
        core4MenuGetView(&view);
        (void) core4KvmCore4CompleteEvent(
            handled ? OBSERVER_LINK_KVM_RESULT_EXECUTED : OBSERVER_LINK_KVM_RESULT_UNHANDLED,
            (uint8_t) view.state,
            (uint8_t) ((g_status.kvmLinkReady != 0u) &&
                (view.state == CORE4_MENU_HOME) &&
                (view.lastAction == CORE4_MENU_ACTION_NONE)),
            (uint8_t) view.lastAction,
            view.lastActionOk,
            view.screenRevision);
    }
    if (g_pendingKvmAckValid == 0u)
    {
        g_pendingKvmAckValid = core4KvmCore4TakeAck(&g_pendingKvmAck);
    }
    if ((g_pendingKvmAckValid != 0u) &&
        (core4LinkCore4QueueKvmAck(&g_pendingKvmAck) != 0u))
    {
        g_pendingKvmAckValid = 0u;
    }
    core4MenuGetView(&view);
    core4KvmCore4UpdateMenu((uint8_t) view.state,
        (uint8_t) ((g_status.kvmLinkReady != 0u) &&
            (view.state == CORE4_MENU_HOME) &&
            (view.lastAction == CORE4_MENU_ACTION_NONE)),
        (uint8_t) view.lastAction,
        view.lastActionOk,
        (uint8_t) (view.lastAction != CORE4_MENU_ACTION_NONE),
        view.screenRevision);
    if ((view.screenRevision != g_lastKvmMenuRevision) ||
        ((uint32_t) (tickMs - g_lastKvmMenuTickMs) >= 50u))
    {
        core4KvmCore4GetMenuStatus(&g_pendingKvmMenu);
        g_pendingKvmMenuValid = 1u;
    }
    if ((g_pendingKvmMenuValid != 0u) &&
        (core4LinkCore4QueueKvmMenuStatus(&g_pendingKvmMenu) != 0u))
    {
        g_lastKvmMenuRevision = g_pendingKvmMenu.screenRevision;
        g_lastKvmMenuTickMs = tickMs;
        g_pendingKvmMenuValid = 0u;
    }
    core4KvmCore4GetStatus(&kvmStatus);
    g_status.kvmControlOwned = (uint8_t) ((g_status.kvmLinkReady != 0u) &&
        (kvmStatus.leaseValid != 0u));
    /* KVM租约与规划控制状态正交。CONTROL_STATUS暂时过期时，仍以直接租约
     * 作为本机按键owner事实，避免有效操控期间框线被误判为黄色。 */
    core4RuntimePublishMenuKvmRoute();
}

static void core4RuntimeApplyCameraConfig(uint32_t tickMs)
{
    uint32_t revision;

    if (g_cameraInitialized == 0u)
    {
        return;
    }
    revision = core4VisionParamsGetRevision();
    if (revision == g_lastAppliedCameraConfigRevision)
    {
        return;
    }
    if ((revision == g_lastCameraConfigAttemptRevision) &&
        ((uint32_t) (tickMs - g_lastCameraConfigAttemptTickMs) <
            CORE4_CAMERA_CONFIG_RETRY_MS))
    {
        return;
    }
    g_lastCameraConfigAttemptRevision = revision;
    g_lastCameraConfigAttemptTickMs = tickMs;
    if (core4CameraServiceSetExposure(
            core4VisionParamsGetActive()->exposure) != 0u)
    {
        if (g_status.configApplyFailures < UINT32_MAX)
        {
            g_status.configApplyFailures++;
        }
    }
    else
    {
        g_lastAppliedCameraConfigRevision = revision;
    }
}

static void core4RuntimeRecordMaxUs(uint32_t elapsedUs, uint32_t *maximumUs)
{
    if ((elapsedUs != CORE4_TIMING_INVALID_US) && (elapsedUs > *maximumUs))
    {
        *maximumUs = elapsedUs;
    }
}

static void core4RuntimeAttemptCameraInit(uint32_t tickMs)
{
    uint8_t result;

    g_lastInitAttemptTickMs = tickMs;
    g_status.cameraInitAttempts++;
    result = core4CameraServiceInit();
    if (result == 0u)
    {
        g_cameraInitialized = 1u;
        g_status.initFailedMask &= (uint8_t) ~CORE4_INIT_FAIL_CAMERA;
        g_status.state = CORE4_RUNTIME_CAMERA_STARTING;
        g_lastFrameTickMs = tickMs;
        g_recoveryFrameStreak = 0u;
        core4RuntimeApplyCameraConfig(tickMs);
    }
    else
    {
        g_cameraInitialized = 0u;
        g_status.initFailedMask |= CORE4_INIT_FAIL_CAMERA;
        g_status.cameraInitFailures++;
        g_status.state = CORE4_RUNTIME_CAMERA_FAULT;
    }
}

static void core4RuntimeConsumeFrame(const core4CameraSnapshot *snapshot)
{
    uint32_t frameIntervalMs = 0u;

    if (g_status.frameValid != 0u)
    {
        uint32_t expectedFrames;

        frameIntervalMs = snapshot->tickMs - g_lastFrameTickMs;
        expectedFrames =
            (frameIntervalMs + (CORE4_CAMERA_EXPECTED_FRAME_MS / 2u)) /
            CORE4_CAMERA_EXPECTED_FRAME_MS;
        if (expectedFrames > 1u)
        {
            g_status.estimatedMissedFrames += expectedFrames - 1u;
        }
    }

    g_latestSnapshot = *snapshot;
    g_lastFrameTickMs = snapshot->tickMs;
    g_status.frameValid = 1u;
    g_status.appFrameSeq = snapshot->appFrameSeq;
    g_statsWindowFrames++;

    if (g_status.state == CORE4_RUNTIME_CAMERA_STARTING)
    {
        g_status.state = CORE4_RUNTIME_RUNNING;
        g_recoveryFrameStreak = 0u;
    }
    else if (g_status.state == CORE4_RUNTIME_CAMERA_FAULT)
    {
        if ((g_recoveryFrameStreak == 0u) ||
            (frameIntervalMs < CORE4_CAMERA_FRAME_TIMEOUT_MS))
        {
            g_recoveryFrameStreak++;
        }
        else
        {
            g_recoveryFrameStreak = 1u;
        }

        if (g_recoveryFrameStreak >= CORE4_CAMERA_RECOVERY_FRAMES)
        {
            g_status.state = CORE4_RUNTIME_RUNNING;
            g_recoveryFrameStreak = 0u;
        }
    }
}

static void core4RuntimeUpdateStats(uint32_t tickMs)
{
    uint32_t windowMs = tickMs - g_statsWindowStartTickMs;

    if (windowMs >= core4VisionParamsGetActive()->statsPeriodMs)
    {
        g_status.appFps = (g_statsWindowFrames * 1000u) / windowMs;
        g_statsWindowFrames = 0u;
        g_statsWindowStartTickMs = tickMs;
    }

    if (g_status.frameValid != 0u)
    {
        g_status.frameAgeMs = tickMs - g_lastFrameTickMs;
    }
}

static void core4RuntimeUpdateParamStatus(void)
{
    core4VisionParamsPersistenceStatus persistenceStatus;

    core4VisionParamsPersistenceGetStatus(&persistenceStatus);
    g_status.paramsLoadStatus = (uint8_t) persistenceStatus.lastLoad;
    g_status.flashWriteFailures = persistenceStatus.writeVerifyFailures;
    g_status.configRevision = core4VisionParamsGetRevision();
}
static void core4RuntimeUpdateLinkStatus(void)
{
    core4LinkCore4Status linkStatus;
    observerLinkViewOverlay overlay;
    uint32_t overlayAge = UINT32_MAX;
    uint8_t statusValid;

    core4LinkCore4GetStatus(&linkStatus);
    g_status.core1LinkOnline = linkStatus.online;
    g_status.core1ProtocolCompatible = linkStatus.protocolCompatible;
    g_status.sharedConfigStatus = linkStatus.configStatus;
    g_status.sharedConfigMode = linkStatus.stagedMode;
    g_status.core1LinkReady = (uint8_t) (
        (linkStatus.online != 0u) && (linkStatus.protocolCompatible != 0u) &&
        (linkStatus.planningCompatible != 0u) &&
        (linkStatus.configStatus == OBSERVER_LINK_CONFIG_APPLIED));
    g_status.kvmLinkReady = (uint8_t) ((linkStatus.online != 0u) &&
        (linkStatus.protocolCompatible != 0u) &&
        ((linkStatus.peerCapabilities &
            (OBSERVER_LINK_CAP_KVM | OBSERVER_LINK_CAP_MENU_STATUS)) ==
            (OBSERVER_LINK_CAP_KVM | OBSERVER_LINK_CAP_MENU_STATUS)));
    statusValid = (uint8_t) ((g_status.core1LinkReady != 0u) &&
        (linkStatus.controlStatusValid != 0u) &&
        (linkStatus.cameraControlValid != 0u));
    g_status.controlStatusValid = linkStatus.controlStatusValid;
    g_status.lastCameraControlState = linkStatus.lastKnownCameraControlState;
    g_status.cameraControlState = statusValid ?
        linkStatus.cameraControlState : OBSERVER_LINK_CAMERA_CONTROL_SAFE;
    g_status.cameraControlReady = statusValid;
    g_status.cameraControlLocked = 1u;
    g_status.activeSource = OBSERVER_LINK_SOURCE_NONE;
    g_status.controlClass = OBSERVER_LINK_CONTROL_CLASS_NONE;
    g_status.controlFlags = 0u;
    g_status.navState = 0u;
    g_status.systemPhase = OBSERVER_LINK_SYSTEM_PHASE_LINK_WAIT;
    g_status.systemFlags = 0u;
    g_status.primaryReason = OBSERVER_LINK_REASON_CORE1_LINK;
    g_status.kvmDesiredTarget = OBSERVER_LINK_KVM_TARGET_CORE0;
    g_status.kvmInputOwner = OBSERVER_LINK_KVM_TARGET_NONE;
    g_status.controlBeaconCount = 0u;
    g_status.core0LinkUp = 0u;
    g_status.core2LinkUp = 0u;
    g_status.targetX = 0u;
    g_status.targetY = 0u;
    g_status.targetSize = 0u;
    g_status.errXQ4 = 0;
    g_status.errYQ4 = 0;
    g_status.viewOverlayValid = 0u;
    g_status.viewOverlayAgeMs = UINT32_MAX;
    memset(&g_status.viewOverlay, 0, sizeof(g_status.viewOverlay));
    if (g_status.controlStatusValid != 0u)
    {
        const observerLinkControlStatus *control = &linkStatus.controlStatus;

        g_status.kvmDesiredTarget = control->desiredTarget;
        g_status.kvmInputOwner = control->ownerTarget;
        g_status.core0LinkUp = (uint8_t) ((control->flags &
            OBSERVER_LINK_CONTROL_FLAG_CORE0_LINK_UP) != 0u);
        g_status.core2LinkUp = (uint8_t) ((control->flags &
            OBSERVER_LINK_CONTROL_FLAG_CORE2_LINK_UP) != 0u);
    }
    if (statusValid != 0u)
    {
        const observerLinkControlStatus *control = &linkStatus.controlStatus;

        g_status.activeSource = control->activeSource;
        g_status.controlClass = control->controlClass;
        g_status.controlFlags = control->flags;
        g_status.navState = control->navState;
        g_status.systemPhase = control->systemPhase;
        g_status.systemFlags = control->systemFlags;
        g_status.primaryReason = control->primaryReason;
        g_status.controlBeaconCount = control->beaconCount;
        g_status.cameraControlLocked = (uint8_t) ((control->flags &
            OBSERVER_LINK_CONTROL_FLAG_REMOTE_ELIGIBLE) == 0u);
        g_status.targetX = control->targetX;
        g_status.targetY = control->targetY;
        g_status.targetSize = control->targetSize;
        g_status.errXQ4 = control->errXQ4;
        g_status.errYQ4 = control->errYQ4;
    }
    if (core4LinkCore4GetViewOverlay(&overlay, g_status.tickMs,
            200u, &overlayAge) != 0u)
    {
        g_status.viewOverlay = overlay;
        g_status.viewOverlayValid = 1u;
        g_status.viewOverlayAgeMs = overlayAge;
    }
    g_status.core1Session = linkStatus.ownerSession;
    g_status.sharedConfigRevision = linkStatus.stagedRevision;
    g_status.sharedConfigHash = linkStatus.stagedHash;
    g_status.linkCrcErrors = linkStatus.localDiagnostics.crcErrors;
    g_status.linkLengthErrors = linkStatus.localDiagnostics.lengthErrors;
    g_status.linkRxOverflowErrors = linkStatus.localDiagnostics.rxOverflowErrors;
    g_status.peerRxOverflowErrors = linkStatus.peerDiagnostics.rxOverflowErrors;
    g_status.linkTxDeferred = linkStatus.txDeferred;
}

static void core4RuntimeUpdateVisionStatus(void)
{
    core4VisionPipelineStatus pipelineStatus;
    core4VisionObservation observation;

    core4VisionPipelineGetStatus(&pipelineStatus);
    core4VisionPipelineGetObservation(&observation);
    g_status.visionApplied = pipelineStatus.applied;
    g_status.visionDetectMode = pipelineStatus.detectMode;
    if (observation.valid != 0u)
    {
        uint16_t i;
        uint16_t ordinaryRetained = 0u;
        g_latestObservation = observation;
        g_status.visionOverflow = observation.truncated;
        g_status.visionMaxBeacons = observation.maxBeacons;
        g_status.confirmedBeacons = observation.confirmedTotal;
        g_status.freshBeacons = observation.freshTotal;
        for (i = 0u; i < observation.retainedCount; i++)
        {
            if ((observation.tracks[i].flags &
                    BEACON_CONFIRMED_FLAG_BORDER_REJECTED) == 0u)
                ordinaryRetained++;
        }
        g_status.retainedBeacons = ordinaryRetained;
    }
    else
    {
        memset(&g_latestObservation, 0, sizeof(g_latestObservation));
        g_status.visionOverflow = 0u;
        g_status.visionMaxBeacons = 0u;
        g_status.confirmedBeacons = 0u;
        g_status.freshBeacons = 0u;
        g_status.retainedBeacons = 0u;
    }
}

static void core4RuntimePublishHealth(uint32_t tickMs)
{
    core4LinkCore4Status linkStatus;
    observerLinkHealth health;
    uint32_t frameAge = (g_status.appFrameSeq != 0u) ?
        (tickMs - g_lastFrameTickMs) : UINT32_MAX;

    core4LinkCore4GetStatus(&linkStatus);
    memset(&health, 0, sizeof(health));
    health.ownerSession = linkStatus.ownerSession;
    health.appFrameSeq = g_status.appFrameSeq;
    health.captureTickMs = g_lastFrameTickMs;
    health.frameAgeMs = (frameAge > UINT16_MAX) ? UINT16_MAX : (uint16_t) frameAge;
    health.bridgeAgeMs = UINT16_MAX;
    health.sourceId = OBSERVER_LINK_SOURCE_CORE4;
    health.configState = linkStatus.configStatus;
    if ((g_cameraInitialized != 0u) &&
        (g_status.state == CORE4_RUNTIME_RUNNING))
    {
        health.cameraState = OBSERVER_LINK_CAMERA_RUNNING;
    }
    else if ((g_status.state == CORE4_RUNTIME_CAMERA_FAULT) ||
        (g_status.cameraInitFailures != 0u))
    {
        health.cameraState = OBSERVER_LINK_CAMERA_FAULT;
    }
    else
    {
        health.cameraState = OBSERVER_LINK_CAMERA_UNKNOWN;
    }
    if (frameAge < CORE4_CAMERA_FRAME_TIMEOUT_MS)
    {
        health.flags |= OBSERVER_LINK_HEALTH_FLAG_FRAME_FRESH;
    }
    (void) core4LinkCore4PublishHealth(&health);
}

static uint8_t core4RuntimeBuildPlanningSnapshot(
    const core4VisionObservation *observation,
    observerLinkPlanningTrackSnapshot *snapshot)
{
    uint16_t i;
    uint16_t ordinaryRetained = 0u;

    if ((observation == NULL) || (snapshot == NULL) ||
        (observation->valid == 0u) ||
        (observation->sourceId != OBSERVER_LINK_SOURCE_CORE4) ||
        (observation->detectMode > 1u) ||
        (observation->ownerSession == 0u) ||
        (observation->retainedCount > OBSERVER_LINK_MAX_TRACKS) ||
        (observation->confirmedTotal > UINT8_MAX) ||
        (observation->freshTotal > UINT8_MAX) ||
        (observation->freshLeft > UINT8_MAX) ||
        (observation->freshRight > UINT8_MAX) ||
        (observation->freshTotal > observation->confirmedTotal) ||
        ((uint32_t) observation->freshLeft + observation->freshRight !=
            observation->freshTotal))
    {
        return 0u;
    }

    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->valid = 1u;
    snapshot->sourceId = observation->sourceId;
    snapshot->detectMode = observation->detectMode;
    snapshot->truncated = observation->truncated;
    snapshot->ownerSession = observation->ownerSession;
    snapshot->revision = observation->configRevision;
    snapshot->hash = observation->configHash;
    snapshot->appFrameSeq = observation->appFrameSeq;
    snapshot->captureTickMs = observation->tickMs;
    snapshot->trackerFrameSeq = observation->trackerFrameSeq;
    snapshot->confirmedTotal = (uint8_t) observation->confirmedTotal;
    snapshot->freshTotal = (uint8_t) observation->freshTotal;
    snapshot->freshLeft = (uint8_t) observation->freshLeft;
    snapshot->freshRight = (uint8_t) observation->freshRight;
    snapshot->retainedCount = (uint8_t) observation->retainedCount;

    for (i = 0u; i < observation->retainedCount; i++)
    {
        const core4VisionTrack *source = &observation->tracks[i];
        observerLinkPlanningTrack *destination = &snapshot->tracks[i];
        uint8_t rejected = (uint8_t) ((source->flags &
            OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED) != 0u);
        uint16_t j;

        if ((source->centerX >= 188u) || (source->centerY >= 120u) ||
            (source->predX >= 188u) || (source->predY >= 120u) ||
            (source->size > 22560u) || (source->predSize > 22560u) ||
            (source->trackId == 0u) ||
            (source->misses > OBSERVER_LINK_PLANNING_TRACK_MISSES_MAX) ||
            ((source->flags & (uint8_t) ~(OBSERVER_LINK_TRACK_FLAG_FRESH |
                                          OBSERVER_LINK_TRACK_FLAG_COAST |
                                          OBSERVER_LINK_TRACK_FLAG_EDGE_GRACE |
                                          OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED)) != 0u) ||
            (((source->flags & OBSERVER_LINK_TRACK_FLAG_FRESH) != 0u) !=
                (source->fresh != 0u)))
        {
            return 0u;
        }
        for (j = 0u; j < i; j++)
        {
            if (observation->tracks[j].trackId == source->trackId)
            {
                return 0u;
            }
        }
        if (rejected != 0u)
        {
            if ((source->flags != OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED) ||
                (source->centerX != 0u) || (source->centerY != 0u) ||
                (source->predX != 0u) || (source->predY != 0u) ||
                (source->size != 0u) || (source->predSize != 0u) ||
                (source->misses != 0u) || (source->fresh != 0u) ||
                (source->velX != 0.0f) || (source->velY != 0.0f) ||
                (source->areaVel != 0.0f)) return 0u;
        }
        else
        {
            ordinaryRetained++;
        }
        destination->centerX = (uint8_t) source->centerX;
        destination->centerY = (uint8_t) source->centerY;
        destination->predX = (uint8_t) source->predX;
        destination->predY = (uint8_t) source->predY;
        destination->size = source->size;
        destination->predSize = source->predSize;
        destination->trackId = source->trackId;
        destination->misses = source->misses;
        destination->flags = source->flags;
        if ((observerLinkQuantizeSigned(source->velX, 128.0f,
                -256.0f, 255.9921875f, &destination->velXQ7) == 0u) ||
            (observerLinkQuantizeSigned(source->velY, 128.0f,
                -256.0f, 255.9921875f, &destination->velYQ7) == 0u) ||
            (observerLinkQuantizeSigned(source->areaVel, 1.0f,
                -32768.0f, 32767.0f, &destination->areaVelQ0) == 0u))
        {
            return 0u;
        }
    }
    return (uint8_t) (ordinaryRetained <= observation->confirmedTotal);
}

static void core4RuntimeProcessVisionFrame(const core4CameraSnapshot *snapshot)
{
    core4LinkCore4Status linkStatus;
    observerLinkSharedConfig staged;
    core4VisionObservation observation;
    observerLinkPlanningTrackSnapshot wireSnapshot;
    core4VisionPipelineStatus pipelineStatus;
    uint8_t remoteQualified;

    core4LinkCore4GetStatus(&linkStatus);
    remoteQualified = (uint8_t) ((linkStatus.online != 0u) &&
        (linkStatus.protocolCompatible != 0u) &&
        (linkStatus.ownerSession != 0u) &&
        (core4LinkCore4GetStagedConfig(&staged) != 0u));
    core4VisionPipelineGetStatus(&pipelineStatus);
    if ((remoteQualified == 0u) && (pipelineStatus.applied == 0u))
    {
        core4LinkCore4GetStatus(&linkStatus);
        core4RuntimeBuildStandaloneConfig(&staged);
        if (core4VisionPipelineApplyAtFrameBoundary(
                core4VisionParamsGetActive(),
                core4VisionParamsGetRevision(),
                &staged,
                linkStatus.localSession,
                linkStatus.localSession) == 0u)
        {
            core4RuntimeUpdateVisionStatus();
            return;
        }
    }
    if ((remoteQualified != 0u) &&
        (core4VisionPipelineApplyAtFrameBoundary(
            core4VisionParamsGetActive(),
            core4VisionParamsGetRevision(),
            &staged,
            linkStatus.localSession,
            linkStatus.ownerSession) == 0u))
    {
        if (g_status.configApplyFailures < UINT32_MAX)
        {
            g_status.configApplyFailures++;
        }
        core4VisionPipelineInvalidate();
        core4RuntimeUpdateVisionStatus();
        return;
    }
    if ((remoteQualified != 0u) &&
        ((linkStatus.configStatus != OBSERVER_LINK_CONFIG_APPLIED) ||
            (linkStatus.appliedRevision != staged.revision) ||
            (linkStatus.appliedHash != staged.hash) ||
            (linkStatus.appliedMode != staged.detectMode)) &&
        (core4LinkCore4MarkConfigApplied(linkStatus.ownerSession,
             staged.revision,
             staged.hash,
             staged.detectMode) == 0u))
    {
        if (g_status.configApplyFailures < UINT32_MAX)
        {
            g_status.configApplyFailures++;
        }
        core4RuntimeUpdateVisionStatus();
        return;
    }
    core4VisionPipelineSetSelectedTrackId(
        ((g_status.viewOverlayValid != 0u) &&
         (g_status.activeSource == OBSERVER_LINK_SOURCE_CORE4) &&
         ((g_status.viewOverlay.flags &
            OBSERVER_LINK_OVERLAY_FLAG_SELECTED) != 0u)) ?
            g_status.viewOverlay.selectedTrackId : 0u);
    if (core4VisionPipelineProcess(snapshot) == 0u)
    {
        if (g_status.configApplyFailures < UINT32_MAX)
        {
            g_status.configApplyFailures++;
        }
        core4VisionPipelineInvalidate();
    }
    else
    {
        core4VisionPipelineGetObservation(&observation);
        if ((remoteQualified != 0u) &&
            (observation.ownerSession == linkStatus.ownerSession) &&
            (core4RuntimeBuildPlanningSnapshot(&observation,
                &wireSnapshot) != 0u)
            )
        {
            (void) core4LinkCore4QueuePlanningTrackSnapshot(&wireSnapshot);
        }
    }
    core4RuntimeUpdateVisionStatus();
}

static void core4RuntimeRenderView(const core4MenuView *view, uint32_t tickMs,
    uint8_t updateThresholdImages)
{
    uint32_t displayUs;

    if (view == NULL)
    {
        return;
    }
    if ((view->state != CORE4_MENU_HOME) ||
        (view->lastAction != CORE4_MENU_ACTION_NONE))
    {
        g_lastMenuRenderTickMs = tickMs;
        if (view->state == CORE4_MENU_THRESHOLD_EDIT)
        {
            displayUs = core4DiagnosticsRenderThresholdEditor(view,
                ((g_status.frameValid != 0u) &&
                 (g_status.state != CORE4_RUNTIME_CAMERA_FAULT)) ?
                    &g_latestSnapshot : NULL,
                ((g_status.frameValid != 0u) &&
                 (g_status.state != CORE4_RUNTIME_CAMERA_FAULT)) ?
                    core4VisionPipelineGetPreview() : NULL,
                updateThresholdImages);
        }
        else
        {
            displayUs = core4DiagnosticsRenderMenu(view);
        }
    }
    else
    {
        g_lastHudTickMs = tickMs;
        displayUs = core4DiagnosticsRenderHud(&g_status);
    }
    g_lastRenderedMenuRevision = view->screenRevision;
    if (g_status.timingInvalid == 0u)
    {
        core4RuntimeRecordMaxUs(displayUs, &g_status.displayMaxUs);
    }
}

void core4RuntimeInit(void)
{
    core4VisionParamsStruct initialParams;
    core4VisionParamsLoadStatus loadStatus;
    uint32_t displayUs;

    g_tickMs = 0u;
    g_tickDue = 0u;
    g_cameraInitialized = 0u;
    g_recoveryFrameStreak = 0u;
    g_lastInitAttemptTickMs = 0u;
    g_lastFrameTickMs = 0u;
    g_statsWindowStartTickMs = 0u;
    g_statsWindowFrames = 0u;
    g_lastHudTickMs = 0u;
    g_lastPreviewTickMs = 0u;
    g_lastMenuRenderTickMs = 0u;
    g_lastRenderedMenuRevision = 0u;
    g_lastCameraConfigAttemptTickMs = 0u;
    g_lastCameraConfigAttemptRevision = 0u;
    g_lastAppliedCameraConfigRevision = 0u;
    observerKvmBindingGuardInit(&g_kvmBindingGuard);
    g_lastKvmLocalSession = 0u;
    g_lastKvmMenuTickMs = 0u;
    g_lastKvmMenuRevision = 0u;
    core4RuntimeClearKvmPending();
    g_linkReadyStableStartMs = 0u;
    g_rejoinBarrierUntilMs = 0u;
    g_localStandalone = 0u;
    g_initSummaryUntilMs = 0u;
    g_initSummaryLastSecond = 0xFFu;
    memset(&g_status, 0, sizeof(g_status));
    g_menuConfirmedSwitchedAway = 0u;
    memset(&g_latestSnapshot, 0, sizeof(g_latestSnapshot));

    g_status.state = CORE4_RUNTIME_BOOT;
    core4DiagnosticsDisplayInitEarly();
    core4VisionParamsLoadDefaults(&initialParams);
    loadStatus = core4VisionParamsFlashLoad(&initialParams);
    g_status.paramsLoadStatus = (uint8_t) loadStatus;
    if (core4RuntimeFlashLoadFailed(loadStatus) != 0u)
        g_status.initFailedMask |= CORE4_INIT_FAIL_FLASH;
    core4VisionParamsSanitize(&initialParams);
    core4VisionParamsSetInitial(&initialParams);
    core4MenuInit();
    core4DiagnosticsRuntimeInit();
    g_status.timingInvalid = (uint8_t) (core4DiagnosticsTimingValid() == 0u);
    if (g_status.timingInvalid != 0u)
    {
        g_status.snapshotMaxUs = CORE4_TIMING_INVALID_US;
        g_status.foregroundMaxUs = CORE4_TIMING_INVALID_US;
        g_status.displayMaxUs = CORE4_TIMING_INVALID_US;
    }

    if (core4VisionPipelineInit() == 0u)
        g_status.initFailedMask |= CORE4_INIT_FAIL_PIPELINE;
    core4LinkCore4Init(0u);
    {
        core4VisionPipelineStatus pipelineStatus;
        core4VisionPipelineGetStatus(&pipelineStatus);
        core4LinkCore4SetVisionReady(pipelineStatus.ready);
    }
    {
        core4LinkCore4Status linkStatus;
        core4LinkCore4GetStatus(&linkStatus);
        core4KvmCore4Init(linkStatus.localSession);
        g_lastKvmLocalSession = linkStatus.localSession;
    }
    core4RuntimeUpdateParamStatus();
    core4RuntimeUpdateLinkStatus();
    core4RuntimeUpdateLocalPhase(0u);
    core4MenuSetLinkState(g_status.kvmLinkReady,
        g_status.lastCameraControlState);
    core4RuntimePublishMenuKvmRoute();
    core4RuntimeUpdateVisionStatus();

    core4RuntimeAttemptCameraInit(0u);
    if (g_cameraInitialized == 0u)
        g_status.initFailedMask |= CORE4_INIT_FAIL_CAMERA;
    if (g_status.timingInvalid != 0u)
        g_status.initUnverifiedMask |= CORE4_INIT_CHECK_DWT;
    if ((g_status.initFailedMask | g_status.initUnverifiedMask) != 0u)
    {
        g_initSummaryUntilMs = 3000u;
        g_initSummaryLastSecond = 3u;
    }
    core4DiagnosticsUpdateRgb(&g_status, 0u);

    {
        core4MenuView menuView;

        core4MenuGetView(&menuView);
        displayUs = core4RuntimeInitSummaryActive(0u) ?
            core4DiagnosticsRenderInitFaultSummary(g_status.initFailedMask,
                g_status.initUnverifiedMask, 3u) :
            core4DiagnosticsRenderMenu(&menuView);
        g_lastRenderedMenuRevision = menuView.screenRevision;
        if (g_status.timingInvalid == 0u)
        {
            core4RuntimeRecordMaxUs(displayUs, &g_status.displayMaxUs);
        }
    }

    /* PIT 最后启动，确保 ISR 首次到来前全部 owner 状态已就绪。 */
    pit_ms_init(PIT_CH2, CORE4_RUNTIME_PIT_MS);
}

void core4RuntimeTick10msIsr(void)
{
    g_tickMs += CORE4_RUNTIME_PIT_MS;
    g_tickDue = 1u;
}

void core4RuntimeProcess(void)
{
    core4CameraSnapshot snapshot;
    uint32_t copyCycles = 0u;
    uint32_t foregroundStartCycles;
    uint32_t foregroundUs;
    uint32_t displayUs;
    uint32_t tickMs = g_tickMs;
    uint8_t captured = 0u;
    core4MenuView menuView;

    foregroundStartCycles = core4DiagnosticsCycleNow();
    /* 到期位只作观测提示，调度真相是单写者 tick 的无符号差值，因此清零竞态不会丢时间。 */
    g_tickDue = 0u;
    g_status.tickMs = tickMs;
    core4LinkCore4Poll(tickMs);
    {
        core4LinkCore4Status linkStatus;
        core4LinkCore4GetStatus(&linkStatus);
        if ((linkStatus.localSession != 0u) &&
            (linkStatus.localSession != g_lastKvmLocalSession))
        {
            core4KvmCore4Init(linkStatus.localSession);
            g_lastKvmLocalSession = linkStatus.localSession;
            core4RuntimeClearKvmPending();
        }
    }
    core4RuntimeUpdateLinkStatus();
    core4RuntimeUpdateLocalPhase(tickMs);
    core4MenuSetLinkState(g_status.kvmLinkReady,
        g_status.lastCameraControlState);
    core4RuntimePublishMenuKvmRoute();
    core4MenuSetDetectMode((g_status.sharedConfigMode <= 1u)
                               ? g_status.sharedConfigMode
                               : g_status.visionDetectMode);
    core4MenuTick(tickMs);
    core4RuntimeProcessKvm(tickMs);
    /* ACK/MENU_STATUS在逻辑提交后同拍发送，不等待相机复制或视觉算法。 */
    core4LinkCore4FlushControl(tickMs);
    core4MenuSetControlOwned(g_status.kvmControlOwned);
    core4MenuGetView(&menuView);

    if (g_cameraInitialized != 0u)
    {
        captured = core4CameraServiceTryCapture(tickMs,
            (uint8_t) (g_status.timingInvalid == 0u),
            &snapshot,
            &copyCycles);
        if (captured != 0u)
        {
            uint32_t copyUs = core4DiagnosticsCyclesToUs(copyCycles);

            core4RuntimeConsumeFrame(&snapshot);
            if (g_status.timingInvalid == 0u)
            {
                core4RuntimeRecordMaxUs(copyUs, &g_status.snapshotMaxUs);
            }
        }

        /* 快照仍严格早于显示；菜单状态变更在大块视觉算法前优先脏区绘制，
         * 不再叠加100ms周期门和一整拍算法耗时。 */
        if ((core4RuntimeInitSummaryActive(tickMs) == 0u) &&
            (menuView.screenRevision != g_lastRenderedMenuRevision))
        {
            core4RuntimeRenderView(&menuView, tickMs, 0u);
        }
        if (captured != 0u)
        {
            core4RuntimeProcessVisionFrame(&snapshot);
            /* 新规划快照产生后立即使用本epoch剩余发送预算；UART仍由前台单owner串行访问。 */
            core4LinkCore4FlushTx(tickMs);
        }

        if (((g_status.state == CORE4_RUNTIME_CAMERA_STARTING) ||
                (g_status.state == CORE4_RUNTIME_RUNNING)) &&
            ((uint32_t) (tickMs - g_lastFrameTickMs) >= CORE4_CAMERA_FRAME_TIMEOUT_MS))
        {
            g_status.state = CORE4_RUNTIME_CAMERA_FAULT;
            g_recoveryFrameStreak = 0u;
        }
    }
    else if ((uint32_t) (tickMs - g_lastInitAttemptTickMs) >= CORE4_CAMERA_INIT_RETRY_MS)
    {
        core4RuntimeAttemptCameraInit(tickMs);
    }

    core4RuntimeUpdateStats(tickMs);
    core4RuntimeUpdateParamStatus();
    core4RuntimeApplyCameraConfig(tickMs);
    core4RuntimePublishHealth(tickMs);
    core4DiagnosticsUpdateRgb(&g_status, tickMs);

    foregroundUs = core4DiagnosticsCyclesToUs(core4DiagnosticsCycleNow() - foregroundStartCycles);
    if (g_status.timingInvalid == 0u)
    {
        core4RuntimeRecordMaxUs(foregroundUs, &g_status.foregroundMaxUs);
    }

    if (core4RuntimeInitSummaryActive(tickMs) != 0u)
    {
        uint8_t second = (uint8_t) ((g_initSummaryUntilMs - tickMs + 999u) / 1000u);
        if (second != g_initSummaryLastSecond)
        {
            g_initSummaryLastSecond = second;
            displayUs = core4DiagnosticsRenderInitFaultSummary(g_status.initFailedMask,
                g_status.initUnverifiedMask, second);
            if (g_status.timingInvalid == 0u)
                core4RuntimeRecordMaxUs(displayUs, &g_status.displayMaxUs);
        }
        return;
    }
    g_initSummaryUntilMs = 0u;
    g_initSummaryLastSecond = 0xFFu;

    if ((menuView.state == CORE4_MENU_HOME) &&
        (menuView.lastAction == CORE4_MENU_ACTION_NONE) &&
        (g_status.frameValid != 0u) &&
        ((uint32_t) (tickMs - g_lastPreviewTickMs) >=
            core4VisionParamsGetActive()->previewPeriodMs))
    {
        g_lastPreviewTickMs = tickMs;
        displayUs = core4DiagnosticsRenderPreview(&g_latestSnapshot, &g_status,
            &g_latestObservation);
        if (g_status.timingInvalid == 0u)
        {
            core4RuntimeRecordMaxUs(displayUs, &g_status.displayMaxUs);
        }
    }

    if ((menuView.state != CORE4_MENU_HOME) ||
        (menuView.lastAction != CORE4_MENU_ACTION_NONE))
    {
        if (!((menuView.state == CORE4_MENU_THRESHOLD_EDIT) &&
              (menuView.screenRevision != g_lastRenderedMenuRevision) &&
              (captured == 0u) &&
              (g_cameraInitialized != 0u) &&
              (g_status.state == CORE4_RUNTIME_RUNNING) &&
              (g_status.frameValid != 0u)) &&
            ((menuView.screenRevision != g_lastRenderedMenuRevision) ||
            ((uint32_t) (tickMs - g_lastMenuRenderTickMs) >=
                CORE4_MENU_RENDER_PERIOD_MS)))
        {
            uint8_t updateThresholdImages = 0u;
            if ((menuView.state == CORE4_MENU_THRESHOLD_EDIT) &&
                ((uint32_t) (tickMs - g_lastPreviewTickMs) >=
                    core4VisionParamsGetActive()->previewPeriodMs))
            {
                g_lastPreviewTickMs = tickMs;
                updateThresholdImages = 1u;
            }
            core4RuntimeRenderView(&menuView, tickMs, updateThresholdImages);
        }
    }
    else if ((g_lastRenderedMenuRevision != menuView.screenRevision) ||
             ((uint32_t) (tickMs - g_lastHudTickMs) >=
                 core4VisionParamsGetActive()->hudPeriodMs))
    {
        core4RuntimeRenderView(&menuView, tickMs, 0u);
    }
}
