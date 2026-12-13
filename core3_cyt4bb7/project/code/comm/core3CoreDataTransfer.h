#ifndef CORE3_CORE_DATA_TRANSFER_H
#define CORE3_CORE_DATA_TRANSFER_H

#include <stdint.h>

#include "core3LinkCore3.h"
#include "paramSyncMailbox.h"

#define CORE3_CORE_LINK_REGION_ADDR   (0x28001000u)
#define CORE3_CORE_INGRESS_QUEUE_ADDR (0x28001400u)
#define CORE3_CORE_EGRESS_QUEUE_ADDR  (0x28001800u)
#define CORE3_CORE_VISION_REGION_ADDR (0x28002000u)
#define CORE3_CORE_LINK_LIMIT_BYTES   (0x0400u)
#define CORE3_CORE_QUEUE_LIMIT_BYTES  (0x0400u)
#define CORE3_CORE_VISION_LIMIT_BYTES (0x1000u)
#define CORE3_CORE_LINK_MAGIC         (0x43334C4Bu) /* C3LK */
#define CORE3_CORE_VISION_MAGIC       (0x43335649u) /* C3VI */
#define CORE3_CORE_ABI_VERSION        (7u)

typedef struct
{
    uint32_t beginGeneration;
    uint32_t magic;
    uint32_t abiVersion;
    uint32_t payloadBytes;
    uint32_t bootGeneration;
    uint32_t publishSeq;
    core3LinkCore3Status status;
    observerLinkSharedConfig stagedConfig;
    uint32_t stagedConfigSeq;
    uint32_t appliedConsumedSeq;
    uint32_t paramGlobalStateSeq;
    paramSyncGlobalState paramGlobalState;
    uint32_t endGeneration;
} core3CoreLinkSnapshot;

typedef struct
{
    uint32_t beginGeneration;
    uint32_t magic;
    uint32_t abiVersion;
    uint32_t payloadBytes;
    uint32_t bootGeneration;
    uint32_t publishSeq;
    uint32_t visionReadySeq;
    uint8_t visionReady;
    uint8_t padding0[3];
    uint32_t appliedSeq;
    uint32_t appliedOwnerSession;
    uint32_t appliedRevision;
    uint32_t appliedHash;
    uint8_t appliedMode;
    uint8_t padding1[3];
    uint32_t planningSeq;
    observerLinkPlanningTrackSnapshot planningSnapshot;
    uint32_t healthSeq;
    observerLinkHealth health;
    uint32_t paramGlobalRequestSeq;
    paramSyncGlobalRequest paramGlobalRequest;
    uint32_t paramGlobalStateConsumedSeq;
    uint32_t endGeneration;
} core3CoreVisionSnapshot;

typedef enum
{
    CORE3_CORE_INGRESS_KVM_CONTROL = 1,
    CORE3_CORE_INGRESS_KVM_EVENT = 2
} core3CoreIngressKind;

typedef struct
{
    uint32_t kind;
    union
    {
        observerLinkKvmControl control;
        observerLinkKvmEvent event;
    } payload;
} core3CoreIngressEvent;

typedef enum
{
    CORE3_CORE_EGRESS_KVM_ACK = 1,
    CORE3_CORE_EGRESS_KVM_MENU = 2,
    CORE3_CORE_EGRESS_BORDER_REJECTION = 3
} core3CoreEgressKind;

#define CORE3_CORE_REJECTION_TRACK_MAX (44u)

typedef struct
{
    uint32_t ownerSession;
    uint32_t revision;
    uint32_t hash;
    uint32_t trackerFrameSeq;
    uint8_t rejectedCount;
    uint8_t padding[3];
    uint16_t rejectedTrackIds[CORE3_CORE_REJECTION_TRACK_MAX];
} core3CoreBorderRejection;

typedef struct
{
    uint32_t kind;
    union
    {
        observerLinkKvmAck ack;
        observerLinkKvmMenuStatus menuStatus;
        core3CoreBorderRejection borderRejection;
    } payload;
} core3CoreEgressEvent;

typedef struct
{
    uint8_t timingInitialized;
    uint8_t timingValid;
    uint8_t timingPadding[2];
    uint32_t timingSampleCount;
    uint32_t timingInvalidSampleCount;
    uint64_t timingTotalCycles;
    uint32_t timingMaxCycles;
    uint32_t linkProbeCount;
    uint32_t visionProbeCount;
    uint32_t linkReadAttempts;
    uint32_t linkReadRetries;
    uint32_t linkReadFailures;
    uint32_t visionReadAttempts;
    uint32_t visionReadRetries;
    uint32_t visionReadFailures;
    uint32_t linkPublishCount;
    uint32_t linkPublishBytes;
    uint32_t visionPublishCount;
    uint32_t visionPublishBytes;
    uint32_t ingressQueueFull;
    uint32_t ingressQueueHighWater;
    uint32_t egressQueueFull;
    uint32_t egressQueueHighWater;
    uint32_t sharedStaleCount;
    uint32_t sessionResetCount;
} core3CoreDataDiagnostics;

typedef char core3Core_link_region_size_assert[
    (sizeof(core3CoreLinkSnapshot) <= CORE3_CORE_LINK_LIMIT_BYTES) ? 1 : -1];
typedef char core3Core_vision_region_size_assert[
    (sizeof(core3CoreVisionSnapshot) <= CORE3_CORE_VISION_LIMIT_BYTES) ? 1 : -1];
typedef char core3Core_link_region_align_assert[
    ((CORE3_CORE_LINK_REGION_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core3Core_ingress_region_align_assert[
    ((CORE3_CORE_INGRESS_QUEUE_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core3Core_egress_region_align_assert[
    ((CORE3_CORE_EGRESS_QUEUE_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core3Core_vision_region_align_assert[
    ((CORE3_CORE_VISION_REGION_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core3Core_link_before_ingress_assert[
    ((CORE3_CORE_LINK_REGION_ADDR + CORE3_CORE_LINK_LIMIT_BYTES) <=
        CORE3_CORE_INGRESS_QUEUE_ADDR) ? 1 : -1];
typedef char core3Core_ingress_before_egress_assert[
    ((CORE3_CORE_INGRESS_QUEUE_ADDR + CORE3_CORE_QUEUE_LIMIT_BYTES) <=
        CORE3_CORE_EGRESS_QUEUE_ADDR) ? 1 : -1];
typedef char core3Core_egress_before_param_sync_assert[
    ((CORE3_CORE_EGRESS_QUEUE_ADDR + CORE3_CORE_QUEUE_LIMIT_BYTES) <=
        PARAM_SYNC_MAILBOX_REGION_ADDR) ? 1 : -1];
typedef char core3Core_param_sync_before_vision_assert[
    ((PARAM_SYNC_MAILBOX_REGION_ADDR + PARAM_SYNC_MAILBOX_REGION_BYTES) <=
        CORE3_CORE_VISION_REGION_ADDR) ? 1 : -1];
typedef char core3Core_vision_region_end_assert[
    ((CORE3_CORE_VISION_REGION_ADDR + CORE3_CORE_VISION_LIMIT_BYTES) <=
        0x28003000u) ? 1 : -1];

void core3CoreDataTimingInit(void);
uint32_t core3CoreDataMakeBootGeneration(uint32_t salt);
uint8_t core3CoreDataProbeLink(uint32_t *bootGeneration, uint32_t *publishSeq);
uint8_t core3CoreDataProbeVision(uint32_t *bootGeneration, uint32_t *publishSeq);
void core3CoreDataWriteLink(const core3CoreLinkSnapshot *snapshot);
uint8_t core3CoreDataTryReadLink(core3CoreLinkSnapshot *snapshot);
void core3CoreDataWriteVision(const core3CoreVisionSnapshot *snapshot);
uint8_t core3CoreDataTryReadVision(core3CoreVisionSnapshot *snapshot);
void core3CoreDataResetIngress(uint32_t producerBootGeneration);
void core3CoreDataResetEgress(uint32_t producerBootGeneration);
void core3CoreDataSyncIngressConsumer(uint32_t producerBootGeneration);
void core3CoreDataSyncEgressConsumer(uint32_t producerBootGeneration);
uint8_t core3CoreDataPushIngress(const core3CoreIngressEvent *event);
uint8_t core3CoreDataPopIngress(core3CoreIngressEvent *event,
    uint32_t producerBootGeneration);
uint8_t core3CoreDataPushEgress(const core3CoreEgressEvent *event);
uint8_t core3CoreDataPopEgress(core3CoreEgressEvent *event,
    uint32_t producerBootGeneration);
uint8_t core3CoreBorderRejectionMerge(
    const core3CoreBorderRejection *pending,
    observerLinkPlanningTrackSnapshot *snapshot);
uint8_t core3CoreBorderRejectionAppend(core3CoreBorderRejection *pending,
    uint8_t *pendingValid, const core3CoreBorderRejection *event);
uint8_t core3CorePlanningPreserveRejections(
    observerLinkPlanningTrackSnapshot *destination,
    const observerLinkPlanningTrackSnapshot *pending);
void core3CoreDataNoteSharedStale(void);
void core3CoreDataNoteSessionReset(void);
#endif /* CORE3_CORE_DATA_TRANSFER_H */
