#ifndef CORE4_CORE_DATA_TRANSFER_H
#define CORE4_CORE_DATA_TRANSFER_H

#include <stdint.h>

#include "core4LinkCore4.h"
#include "paramSyncMailbox.h"

#define CORE4_CORE_LINK_REGION_ADDR   (0x28001000u)
#define CORE4_CORE_INGRESS_QUEUE_ADDR (0x28001400u)
#define CORE4_CORE_EGRESS_QUEUE_ADDR  (0x28001800u)
#define CORE4_CORE_VISION_REGION_ADDR (0x28002000u)
#define CORE4_CORE_LINK_LIMIT_BYTES   (0x0400u)
#define CORE4_CORE_QUEUE_LIMIT_BYTES  (0x0400u)
#define CORE4_CORE_VISION_LIMIT_BYTES (0x1000u)
#define CORE4_CORE_LINK_MAGIC         (0x43344C4Bu) /* C4LK */
#define CORE4_CORE_VISION_MAGIC       (0x43345649u) /* C4VI */
#define CORE4_CORE_ABI_VERSION        (7u)

typedef struct
{
    uint32_t beginGeneration;
    uint32_t magic;
    uint32_t abiVersion;
    uint32_t payloadBytes;
    uint32_t bootGeneration;
    uint32_t publishSeq;
    core4LinkCore4Status status;
    observerLinkSharedConfig stagedConfig;
    uint32_t stagedConfigSeq;
    uint32_t appliedConsumedSeq;
    uint32_t paramGlobalStateSeq;
    paramSyncGlobalState paramGlobalState;
    uint32_t endGeneration;
} core4CoreLinkSnapshot;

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
} core4CoreVisionSnapshot;

typedef enum
{
    CORE4_CORE_INGRESS_KVM_CONTROL = 1,
    CORE4_CORE_INGRESS_KVM_EVENT = 2
} core4CoreIngressKind;

typedef struct
{
    uint32_t kind;
    union
    {
        observerLinkKvmControl control;
        observerLinkKvmEvent event;
    } payload;
} core4CoreIngressEvent;

typedef enum
{
    CORE4_CORE_EGRESS_KVM_ACK = 1,
    CORE4_CORE_EGRESS_KVM_MENU = 2,
    CORE4_CORE_EGRESS_BORDER_REJECTION = 3
} core4CoreEgressKind;

#define CORE4_CORE_REJECTION_TRACK_MAX (44u)

typedef struct
{
    uint32_t ownerSession;
    uint32_t revision;
    uint32_t hash;
    uint32_t trackerFrameSeq;
    uint8_t rejectedCount;
    uint8_t padding[3];
    uint16_t rejectedTrackIds[CORE4_CORE_REJECTION_TRACK_MAX];
} core4CoreBorderRejection;

typedef struct
{
    uint32_t kind;
    union
    {
        observerLinkKvmAck ack;
        observerLinkKvmMenuStatus menuStatus;
        core4CoreBorderRejection borderRejection;
    } payload;
} core4CoreEgressEvent;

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
} core4CoreDataDiagnostics;

typedef char core4Core_link_region_size_assert[
    (sizeof(core4CoreLinkSnapshot) <= CORE4_CORE_LINK_LIMIT_BYTES) ? 1 : -1];
typedef char core4Core_vision_region_size_assert[
    (sizeof(core4CoreVisionSnapshot) <= CORE4_CORE_VISION_LIMIT_BYTES) ? 1 : -1];
typedef char core4Core_link_region_align_assert[
    ((CORE4_CORE_LINK_REGION_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core4Core_ingress_region_align_assert[
    ((CORE4_CORE_INGRESS_QUEUE_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core4Core_egress_region_align_assert[
    ((CORE4_CORE_EGRESS_QUEUE_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core4Core_vision_region_align_assert[
    ((CORE4_CORE_VISION_REGION_ADDR & 31u) == 0u) ? 1 : -1];
typedef char core4Core_link_before_ingress_assert[
    ((CORE4_CORE_LINK_REGION_ADDR + CORE4_CORE_LINK_LIMIT_BYTES) <=
        CORE4_CORE_INGRESS_QUEUE_ADDR) ? 1 : -1];
typedef char core4Core_ingress_before_egress_assert[
    ((CORE4_CORE_INGRESS_QUEUE_ADDR + CORE4_CORE_QUEUE_LIMIT_BYTES) <=
        CORE4_CORE_EGRESS_QUEUE_ADDR) ? 1 : -1];
typedef char core4Core_egress_before_param_sync_assert[
    ((CORE4_CORE_EGRESS_QUEUE_ADDR + CORE4_CORE_QUEUE_LIMIT_BYTES) <=
        PARAM_SYNC_MAILBOX_REGION_ADDR) ? 1 : -1];
typedef char core4Core_param_sync_before_vision_assert[
    ((PARAM_SYNC_MAILBOX_REGION_ADDR + PARAM_SYNC_MAILBOX_REGION_BYTES) <=
        CORE4_CORE_VISION_REGION_ADDR) ? 1 : -1];
typedef char core4Core_vision_region_end_assert[
    ((CORE4_CORE_VISION_REGION_ADDR + CORE4_CORE_VISION_LIMIT_BYTES) <=
        0x28003000u) ? 1 : -1];

void core4CoreDataTimingInit(void);
uint32_t core4CoreDataMakeBootGeneration(uint32_t salt);
uint8_t core4CoreDataProbeLink(uint32_t *bootGeneration, uint32_t *publishSeq);
uint8_t core4CoreDataProbeVision(uint32_t *bootGeneration, uint32_t *publishSeq);
void core4CoreDataWriteLink(const core4CoreLinkSnapshot *snapshot);
uint8_t core4CoreDataTryReadLink(core4CoreLinkSnapshot *snapshot);
void core4CoreDataWriteVision(const core4CoreVisionSnapshot *snapshot);
uint8_t core4CoreDataTryReadVision(core4CoreVisionSnapshot *snapshot);
void core4CoreDataResetIngress(uint32_t producerBootGeneration);
void core4CoreDataResetEgress(uint32_t producerBootGeneration);
void core4CoreDataSyncIngressConsumer(uint32_t producerBootGeneration);
void core4CoreDataSyncEgressConsumer(uint32_t producerBootGeneration);
uint8_t core4CoreDataPushIngress(const core4CoreIngressEvent *event);
uint8_t core4CoreDataPopIngress(core4CoreIngressEvent *event,
    uint32_t producerBootGeneration);
uint8_t core4CoreDataPushEgress(const core4CoreEgressEvent *event);
uint8_t core4CoreDataPopEgress(core4CoreEgressEvent *event,
    uint32_t producerBootGeneration);
uint8_t core4CoreBorderRejectionMerge(
    const core4CoreBorderRejection *pending,
    observerLinkPlanningTrackSnapshot *snapshot);
uint8_t core4CoreBorderRejectionAppend(core4CoreBorderRejection *pending,
    uint8_t *pendingValid, const core4CoreBorderRejection *event);
uint8_t core4CorePlanningPreserveRejections(
    observerLinkPlanningTrackSnapshot *destination,
    const observerLinkPlanningTrackSnapshot *pending);
void core4CoreDataNoteSharedStale(void);
void core4CoreDataNoteSessionReset(void);
#endif /* CORE4_CORE_DATA_TRANSFER_H */
