#ifndef CORE3_RUNTIME_H
#define CORE3_RUNTIME_H

#include <stdint.h>

#include "observerLinkProtocol.h"

typedef enum
{
    CORE3_RUNTIME_BOOT = 0,
    CORE3_RUNTIME_CAMERA_STARTING,
    CORE3_RUNTIME_RUNNING,
    CORE3_RUNTIME_CAMERA_FAULT
} core3RuntimeState;

#define CORE3_INIT_FAIL_FLASH    (0x01u)
#define CORE3_INIT_FAIL_CAMERA   (0x02u)
#define CORE3_INIT_FAIL_PIPELINE (0x04u)
#define CORE3_INIT_CHECK_DWT     (0x01u)

typedef struct
{
    core3RuntimeState state;
    uint8_t frameValid;
    uint8_t timingInvalid;
    uint8_t initFailedMask;
    uint8_t initUnverifiedMask;
    uint32_t tickMs;
    uint32_t appFrameSeq;
    uint32_t appFps;
    uint32_t frameAgeMs;
    uint32_t estimatedMissedFrames;
    uint32_t snapshotMaxUs;
    uint32_t foregroundMaxUs;
    uint32_t displayMaxUs;
    uint32_t cameraInitAttempts;
    uint32_t cameraInitFailures;
    uint32_t configRevision;
    uint32_t configApplyFailures;
    uint32_t flashWriteFailures;
    uint8_t paramsLoadStatus;
    uint8_t core1LinkOnline;
    uint8_t core1LinkReady;
    uint8_t kvmLinkReady;
    uint8_t core1ProtocolCompatible;
    uint8_t sharedConfigStatus;
    uint8_t sharedConfigMode;
    uint8_t cameraControlState;
    uint8_t lastCameraControlState;
    uint8_t cameraControlReady;
    uint8_t cameraControlLocked;
    uint8_t kvmControlOwned;
    uint8_t controlStatusValid;
    uint8_t activeSource;
    uint8_t controlClass;
    uint8_t controlFlags;
    uint8_t navState;
    uint8_t systemPhase;
    uint8_t systemFlags;
    uint8_t primaryReason;
    uint8_t kvmDesiredTarget;
    uint8_t kvmInputOwner;
    uint8_t controlBeaconCount;
    uint8_t core0LinkUp;
    uint8_t core2LinkUp;
    uint16_t targetX;
    uint16_t targetY;
    uint16_t targetSize;
    int16_t errXQ4;
    int16_t errYQ4;
    uint8_t viewOverlayValid;
    uint32_t viewOverlayAgeMs;
    observerLinkViewOverlay viewOverlay;
    uint32_t core1Session;
    uint32_t sharedConfigRevision;
    uint32_t sharedConfigHash;
    uint32_t linkCrcErrors;
    uint32_t linkLengthErrors;
    uint32_t linkRxOverflowErrors;
    uint32_t peerRxOverflowErrors;
    uint32_t linkTxDeferred;
    uint8_t visionApplied;
    uint8_t visionDetectMode;
    uint8_t visionOverflow;
    uint8_t visionMaxBeacons;
    uint16_t confirmedBeacons;
    uint16_t freshBeacons;
    uint16_t retainedBeacons;
} core3RuntimeStatus;

void core3RuntimeInit(void);
void core3RuntimeTick10msIsr(void);
void core3RuntimeProcess(void);

#endif /* CORE3_RUNTIME_H */
