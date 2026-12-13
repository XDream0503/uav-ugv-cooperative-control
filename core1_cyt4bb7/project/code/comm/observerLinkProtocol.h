#ifndef OBSERVER_LINK_PROTOCOL_H
#define OBSERVER_LINK_PROTOCOL_H

#include <stdint.h>
#include <string.h>
#include "paramSyncGlobal.h"

#define OBSERVER_LINK_SOF0                                 (0xA5u)
#define OBSERVER_LINK_SOF1                                 (0x5Au)
#define OBSERVER_LINK_PROTOCOL_MAJOR                       (3u)
#define OBSERVER_LINK_PROTOCOL_MINOR                       (2u)
#define OBSERVER_LINK_UART_BAUDRATE                        (4000000u)
#define OBSERVER_LINK_TX_EPOCH_MS                          (10u)
#define OBSERVER_LINK_TX_FRAMES_PER_EPOCH                  (4u)
#define OBSERVER_LINK_TX_CONTROL_FRAMES_PER_EPOCH          (2u)
#define OBSERVER_LINK_TX_DATA_CREDIT_CAP                   (8u)
#define OBSERVER_LINK_TX_CONTROL_CREDIT_CAP                (4u)
#define OBSERVER_LINK_RX_BYTE_BUDGET                       (1536u)
#define OBSERVER_LINK_MAX_PAYLOAD_BYTES                    (128u)
#define OBSERVER_LINK_HEADER_BYTES                         (20u)
#define OBSERVER_LINK_CRC_BYTES                            (4u)
#define OBSERVER_LINK_MAX_FRAME_BYTES                      (OBSERVER_LINK_HEADER_BYTES + OBSERVER_LINK_MAX_PAYLOAD_BYTES + OBSERVER_LINK_CRC_BYTES)
#define OBSERVER_LINK_SHARED_CONFIG_BYTES                  (128u)
#define OBSERVER_LINK_EDGE_PREDICTION_HOLD_MS_MAX          (10000u)
#define OBSERVER_LINK_EDGE_PREDICTION_BAND_X_MAX           (93u)
#define OBSERVER_LINK_EDGE_PREDICTION_BAND_Y_MAX           (59u)
#define OBSERVER_LINK_CONFIG_ACK_BYTES                     (16u)
#define OBSERVER_LINK_DIAGNOSTICS_BYTES                    (32u)
#define OBSERVER_LINK_KVM_CONTROL_BYTES                    (17u)
#define OBSERVER_LINK_KVM_EVENT_BYTES                      (20u)
#define OBSERVER_LINK_KVM_ACK_BYTES                        (24u)
#define OBSERVER_LINK_KVM_MENU_STATUS_BYTES                (24u)
#define OBSERVER_LINK_VIEW_OVERLAY_BYTES                   (47u)
#define OBSERVER_LINK_MAX_TRACKS                           (32u)
#define OBSERVER_LINK_PLANNING_TRACK_FRAGMENT_HEADER_BYTES (36u)
#define OBSERVER_LINK_PLANNING_TRACK_BYTES                 (18u)
#define OBSERVER_LINK_PLANNING_TRACKS_PER_FRAGMENT         (5u)
#define OBSERVER_LINK_PLANNING_TRACK_FRAGMENT_MAX_BYTES    (OBSERVER_LINK_PLANNING_TRACK_FRAGMENT_HEADER_BYTES + OBSERVER_LINK_PLANNING_TRACK_BYTES * OBSERVER_LINK_PLANNING_TRACKS_PER_FRAGMENT)
#define OBSERVER_LINK_PLANNING_TRACK_MISSES_MAX            (500u)

/* RFC1982式32位序号比较：0保留给未初始化态，跨UINT32_MAX时仍保持半窗单调。 */
static inline uint8_t observerLinkSequenceIsNewer(
    uint32_t value, uint32_t reference)
{
    uint32_t delta = value - reference;
    return (uint8_t) ((value != 0u) && (delta != 0u) &&
                      (delta < 0x80000000u));
}

#define OBSERVER_LINK_RX_SESSION_REJECT (0u)
#define OBSERVER_LINK_RX_SESSION_ACCEPT (1u)
#define OBSERVER_LINK_RX_SESSION_REBIND (2u)

/* 在线时身份不可被其它session抢占；只有接收端已进入离线栅栏后，合格HELLO
 * 才能用任意非零session（含冷启动回退/同值）重建packet序号基线。 */
static inline uint8_t observerLinkRxSessionClassify(uint8_t online,
    uint32_t currentSession, uint32_t currentPacketSeq,
    uint8_t packetSeqPrimed, uint32_t incomingSession,
    uint32_t incomingPacketSeq, uint8_t qualifiedHello)
{
    if ((incomingSession == 0u) || (incomingPacketSeq == 0u))
        return OBSERVER_LINK_RX_SESSION_REJECT;
    if (online == 0u)
        return (qualifiedHello != 0u) ? OBSERVER_LINK_RX_SESSION_REBIND : OBSERVER_LINK_RX_SESSION_REJECT;
    if (incomingSession != currentSession)
        return OBSERVER_LINK_RX_SESSION_REJECT;
    if ((packetSeqPrimed != 0u) &&
        (observerLinkSequenceIsNewer(incomingPacketSeq,
             currentPacketSeq) == 0u))
        return OBSERVER_LINK_RX_SESSION_REJECT;
    return OBSERVER_LINK_RX_SESSION_ACCEPT;
}

#define OBSERVER_LINK_CAP_BINARY_CC       (1u << 0)
#define OBSERVER_LINK_CAP_LEGACY_CANNY    (1u << 1)
#define OBSERVER_LINK_CAP_CONFIG_STAGING  (1u << 2)
#define OBSERVER_LINK_CAP_CONFIG_APPLY    (1u << 3)
#define OBSERVER_LINK_CAP_KVM             (1u << 4)
#define OBSERVER_LINK_CAP_MENU_STATUS     (1u << 5)
#define OBSERVER_LINK_CAP_PLANNING_TRACKS (1u << 6)
#define OBSERVER_LINK_CAP_CAMERA_CONTROL  (1u << 7)
#define OBSERVER_LINK_CAP_CONTROL_STATUS  (1u << 8)
#define OBSERVER_LINK_CAP_VIEW_OVERLAY    (1u << 9)
#define OBSERVER_LINK_CAP_PARAM_SYNC      (1u << 10)
#define OBSERVER_PARAM_HEADER_BYTES       (17u)
#define OBSERVER_PARAM_DATA_BYTES         (OBSERVER_LINK_MAX_PAYLOAD_BYTES - OBSERVER_PARAM_HEADER_BYTES)
#define OBSERVER_PARAM_TRANSPORT_BEGIN    (0x80u)
#define OBSERVER_PARAM_TRANSPORT_MORE     (0x40u)
#define OBSERVER_PARAM_STATUS_MASK        (0x3Fu)
#define OBSERVER_PARAM_OP_POLL            (0x7Fu)

typedef struct
{
    uint32_t transactionId;
    uint32_t payloadCrc32;
    uint16_t offset;
    uint16_t totalLength;
    uint8_t op;
    uint8_t slot;
    uint8_t target;
    uint8_t status;
    uint8_t length;
    uint8_t data[OBSERVER_PARAM_DATA_BYTES];
} observerParamFrame;

static inline uint8_t observerParamEncode(const observerParamFrame *frame,
    uint8_t *payload, uint16_t *length)
{
    if (frame == NULL || payload == NULL || length == NULL ||
        frame->length > OBSERVER_PARAM_DATA_BYTES) return 0u;
    payload[0] = frame->op;
    payload[1] = frame->slot;
    payload[2] = frame->target;
    payload[3] = frame->status;
    payload[4] = (uint8_t) frame->transactionId;
    payload[5] = (uint8_t) (frame->transactionId >> 8);
    payload[6] = (uint8_t) (frame->transactionId >> 16);
    payload[7] = (uint8_t) (frame->transactionId >> 24);
    payload[8] = (uint8_t) frame->offset;
    payload[9] = (uint8_t) (frame->offset >> 8);
    payload[10] = (uint8_t) frame->totalLength;
    payload[11] = (uint8_t) (frame->totalLength >> 8);
    payload[12] = (uint8_t) frame->payloadCrc32;
    payload[13] = (uint8_t) (frame->payloadCrc32 >> 8);
    payload[14] = (uint8_t) (frame->payloadCrc32 >> 16);
    payload[15] = (uint8_t) (frame->payloadCrc32 >> 24);
    payload[16] = frame->length;
    if (frame->length != 0u) memcpy(&payload[17], frame->data, frame->length);
    *length = (uint16_t) (OBSERVER_PARAM_HEADER_BYTES + frame->length);
    return 1u;
}

static inline uint8_t observerParamDecode(const uint8_t *payload,
    uint16_t length, observerParamFrame *frame)
{
    observerParamFrame candidate;
    if (payload == NULL || frame == NULL || length < OBSERVER_PARAM_HEADER_BYTES ||
        payload[16] > OBSERVER_PARAM_DATA_BYTES ||
        length != (uint16_t) (OBSERVER_PARAM_HEADER_BYTES + payload[16])) return 0u;
    memset(&candidate, 0, sizeof(candidate));
    candidate.op = payload[0];
    candidate.slot = payload[1];
    candidate.target = payload[2];
    candidate.status = payload[3];
    candidate.transactionId = (uint32_t) payload[4] | ((uint32_t) payload[5] << 8) |
                              ((uint32_t) payload[6] << 16) | ((uint32_t) payload[7] << 24);
    candidate.offset = (uint16_t) (payload[8] | ((uint16_t) payload[9] << 8));
    candidate.totalLength = (uint16_t) (payload[10] | ((uint16_t) payload[11] << 8));
    candidate.payloadCrc32 = (uint32_t) payload[12] |
        ((uint32_t) payload[13] << 8) | ((uint32_t) payload[14] << 16) |
        ((uint32_t) payload[15] << 24);
    candidate.length = payload[16];
    if (candidate.length != 0u) memcpy(candidate.data, &payload[17], candidate.length);
    *frame = candidate;
    return 1u;
}

#define OBSERVER_PARAM_GLOBAL_REQUEST_BYTES (12u)
#define OBSERVER_PARAM_GLOBAL_STATE_BYTES   (28u)
typedef char observerParamGlobalRequestSizeAssert[
    (sizeof(paramSyncGlobalRequest) == OBSERVER_PARAM_GLOBAL_REQUEST_BYTES) ? 1 : -1];
typedef char observerParamGlobalStateSizeAssert[
    (sizeof(paramSyncGlobalState) == OBSERVER_PARAM_GLOBAL_STATE_BYTES) ? 1 : -1];
static inline void observerParamGlobalPutU32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t) value; p[1] = (uint8_t) (value >> 8);
    p[2] = (uint8_t) (value >> 16); p[3] = (uint8_t) (value >> 24);
}
static inline uint32_t observerParamGlobalGetU32(const uint8_t *p)
{
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) |
        ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}
static inline uint8_t observerParamGlobalRequestEncode(
    const paramSyncGlobalRequest *value, uint8_t *payload, uint16_t *length)
{
    if ((value == NULL) || (payload == NULL) || (length == NULL) ||
        (paramSyncGlobalRequestIsValid(value) == 0u)) return 0u;
    observerParamGlobalPutU32(&payload[0], value->producerBootGeneration);
    observerParamGlobalPutU32(&payload[4], value->sequence);
    payload[8] = value->origin; payload[9] = value->action;
    payload[10] = value->slot; payload[11] = 0u;
    *length = OBSERVER_PARAM_GLOBAL_REQUEST_BYTES;
    return 1u;
}
static inline uint8_t observerParamGlobalRequestDecode(const uint8_t *payload,
    uint16_t length, paramSyncGlobalRequest *value)
{
    paramSyncGlobalRequest candidate;
    if ((payload == NULL) || (value == NULL) ||
        (length != OBSERVER_PARAM_GLOBAL_REQUEST_BYTES)) return 0u;
    candidate.producerBootGeneration = observerParamGlobalGetU32(&payload[0]);
    candidate.sequence = observerParamGlobalGetU32(&payload[4]);
    candidate.origin = payload[8]; candidate.action = payload[9];
    candidate.slot = payload[10]; candidate.reserved = payload[11];
    if (paramSyncGlobalRequestIsValid(&candidate) == 0u) return 0u;
    *value = candidate;
    return 1u;
}
static inline uint8_t observerParamGlobalStateEncode(
    const paramSyncGlobalState *value, uint8_t *payload, uint16_t *length)
{
    if ((value == NULL) || (payload == NULL) || (length == NULL) ||
        paramSyncGlobalStateIsValid(value) == 0u) return 0u;
    observerParamGlobalPutU32(&payload[0], value->coordinatorBootGeneration);
    observerParamGlobalPutU32(&payload[4], value->sequence);
    observerParamGlobalPutU32(&payload[8], value->requestBootGeneration);
    observerParamGlobalPutU32(&payload[12], value->requestSequence);
    observerParamGlobalPutU32(&payload[16], value->transactionId);
    payload[20] = value->origin; payload[21] = value->action;
    payload[22] = value->slot; payload[23] = value->phase;
    payload[24] = value->target; payload[25] = value->error;
    payload[26] = value->readyMask; payload[27] = value->flags;
    *length = OBSERVER_PARAM_GLOBAL_STATE_BYTES;
    return paramSyncGlobalStateIsValid(value);
}
static inline uint8_t observerParamGlobalStateDecode(const uint8_t *payload,
    uint16_t length, paramSyncGlobalState *value)
{
    paramSyncGlobalState candidate;
    if ((payload == NULL) || (value == NULL) ||
        (length != OBSERVER_PARAM_GLOBAL_STATE_BYTES)) return 0u;
    memset(&candidate, 0, sizeof(candidate));
    candidate.coordinatorBootGeneration = observerParamGlobalGetU32(&payload[0]);
    candidate.sequence = observerParamGlobalGetU32(&payload[4]);
    candidate.requestBootGeneration = observerParamGlobalGetU32(&payload[8]);
    candidate.requestSequence = observerParamGlobalGetU32(&payload[12]);
    candidate.transactionId = observerParamGlobalGetU32(&payload[16]);
    candidate.origin = payload[20]; candidate.action = payload[21];
    candidate.slot = payload[22]; candidate.phase = payload[23];
    candidate.target = payload[24]; candidate.error = payload[25];
    candidate.readyMask = payload[26]; candidate.flags = payload[27];
    if (paramSyncGlobalStateIsValid(&candidate) == 0u) return 0u;
    *value = candidate;
    return 1u;
}

#define OBSERVER_LINK_CAMERA_CONTROL_SAFE      (0u)
#define OBSERVER_LINK_CAMERA_CONTROL_RUN       (1u)
#define OBSERVER_LINK_CORE1_HEARTBEAT_BYTES    (25u)
#define OBSERVER_LINK_HEALTH_BYTES             (24u)
#define OBSERVER_LINK_CAMERA_UNKNOWN           (0u)
#define OBSERVER_LINK_CAMERA_RUNNING           (1u)
#define OBSERVER_LINK_CAMERA_FAULT             (2u)
#define OBSERVER_LINK_HEALTH_FLAG_FRAME_FRESH  (1u << 0)
#define OBSERVER_LINK_HEALTH_FLAG_BRIDGE_FRESH (1u << 1)

#define OBSERVER_LINK_SYSTEM_PHASE_INIT       (0u)
#define OBSERVER_LINK_SYSTEM_PHASE_INIT_FAULT (1u)
#define OBSERVER_LINK_SYSTEM_PHASE_LINK_WAIT  (2u)
#define OBSERVER_LINK_SYSTEM_PHASE_HOME       (3u)
#define OBSERVER_LINK_SYSTEM_PHASE_REJOIN     (4u)
#define OBSERVER_LINK_SYSTEM_PHASE_STANDALONE (5u)
#define OBSERVER_LINK_SYSTEM_PHASE_RUNNING    (6u)

#define OBSERVER_LINK_SYSTEM_FLAG_LAUNCHED        (1u << 0)
#define OBSERVER_LINK_SYSTEM_FLAG_LANDING         (1u << 1)
#define OBSERVER_LINK_SYSTEM_FLAG_VEL_VALID       (1u << 2)
#define OBSERVER_LINK_SYSTEM_FLAG_TARGET_VALID    (1u << 3)
#define OBSERVER_LINK_SYSTEM_FLAG_STANDALONE      (1u << 4)
#define OBSERVER_LINK_SYSTEM_FLAG_REJOIN          (1u << 5)
#define OBSERVER_LINK_SYSTEM_FLAG_LAUNCH_ELIGIBLE (1u << 6)

#define OBSERVER_LINK_REASON_NONE          (0u)
#define OBSERVER_LINK_REASON_LOCAL_INIT    (1u)
#define OBSERVER_LINK_REASON_CORE0_LINK    (2u)
#define OBSERVER_LINK_REASON_CORE1_LINK    (3u)
#define OBSERVER_LINK_REASON_CORE2_LINK    (4u)
#define OBSERVER_LINK_REASON_OBSERVER_LINK (5u)
#define OBSERVER_LINK_REASON_PROTOCOL      (6u)
#define OBSERVER_LINK_REASON_CONFIG        (7u)
#define OBSERVER_LINK_REASON_CAMERA        (8u)
#define OBSERVER_LINK_REASON_TARGET        (9u)
#define OBSERVER_LINK_REASON_BARRIER       (10u)
#define OBSERVER_LINK_REASON_DISPATCH      (11u)
#define OBSERVER_LINK_REASON_SAFETY        (12u)
#define OBSERVER_LINK_REASON_LANDING       (13u)

#define OBSERVER_LINK_OVERLAY_FLAG_VALID         (1u << 0)
#define OBSERVER_LINK_OVERLAY_FLAG_CENTER        (1u << 1)
#define OBSERVER_LINK_OVERLAY_FLAG_DEADZONE      (1u << 2)
#define OBSERVER_LINK_OVERLAY_FLAG_SELECTED      (1u << 3)
#define OBSERVER_LINK_OVERLAY_FLAG_POSE          (1u << 4)
#define OBSERVER_LINK_OVERLAY_SELECTED_FRESH     (1u << 0)
#define OBSERVER_LINK_OVERLAY_SELECTED_COAST     (1u << 1)
#define OBSERVER_LINK_OVERLAY_POSE_FRESH         (1u << 0)
#define OBSERVER_LINK_OVERLAY_POSE_HOLD          (1u << 1)
#define OBSERVER_LINK_OVERLAY_POSE_HEADING_VALID (1u << 2)

#define OBSERVER_LINK_CONTROL_FLAG_STATUS_VALID     (1u << 0)
#define OBSERVER_LINK_CONTROL_FLAG_DECISION_VALID   (1u << 1)
#define OBSERVER_LINK_CONTROL_FLAG_BARRIER_REQUIRED (1u << 2)
#define OBSERVER_LINK_CONTROL_FLAG_DISPATCH_ENABLED (1u << 3)
#define OBSERVER_LINK_CONTROL_FLAG_REMOTE_ELIGIBLE  (1u << 4)
#define OBSERVER_LINK_CONTROL_FLAG_CORE0_LINK_UP    (1u << 5)
#define OBSERVER_LINK_CONTROL_FLAG_CORE2_LINK_UP    (1u << 6)
#define OBSERVER_LINK_CONTROL_FLAG_REQUIRED_VISION  (1u << 7)

#define OBSERVER_LINK_SOURCE_NONE  (0u)
#define OBSERVER_LINK_SOURCE_CORE1 (1u)
#define OBSERVER_LINK_SOURCE_CORE3 (3u)
#define OBSERVER_LINK_SOURCE_CORE4 (4u)

#define OBSERVER_LINK_CONTROL_CLASS_NONE           (0u)
#define OBSERVER_LINK_CONTROL_CLASS_CORE1_TRACK    (1u)
#define OBSERVER_LINK_CONTROL_CLASS_OBSERVER_TRACK (2u)
#define OBSERVER_LINK_CONTROL_CLASS_SEARCH         (3u)

#define OBSERVER_LINK_TRACK_FLAG_FRESH           (1u << 0)
#define OBSERVER_LINK_TRACK_FLAG_COAST           (1u << 1)
#define OBSERVER_LINK_TRACK_FLAG_EDGE_GRACE      (1u << 2)
#define OBSERVER_LINK_TRACK_FLAG_BORDER_REJECTED (1u << 3)
#define OBSERVER_LINK_TRACK_SNAPSHOT_VALID       (1u << 0)
#define OBSERVER_LINK_TRACK_SNAPSHOT_TRUNCATED   (1u << 1)

#define OBSERVER_LINK_KVM_TARGET_CORE0 (0u)
#define OBSERVER_LINK_KVM_TARGET_CORE1 (1u)
#define OBSERVER_LINK_KVM_TARGET_CORE3 (3u)
#define OBSERVER_LINK_KVM_TARGET_CORE4 (4u)
#define OBSERVER_LINK_KVM_TARGET_NONE  (0xFFu)

#define OBSERVER_LINK_KVM_ACK_FLAG_HOME_READY  (1u << 0)
#define OBSERVER_LINK_KVM_ACK_FLAG_ACTION_OK   (1u << 1)
#define OBSERVER_LINK_KVM_ACK_FLAG_ACTION_SAVE (1u << 2)
#define OBSERVER_LINK_KVM_ACK_FLAG_DUPLICATE   (1u << 3)

#define OBSERVER_LINK_KVM_MENU_FLAG_HOME_READY      (1u << 0)
#define OBSERVER_LINK_KVM_MENU_FLAG_FEEDBACK_ACTIVE (1u << 1)
#define OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID     (1u << 2)
#define OBSERVER_LINK_KVM_MENU_FLAG_ACTION_OK       (1u << 3)
#define OBSERVER_LINK_KVM_MENU_FLAG_ACTION_SAVE     (1u << 4)

typedef enum
{
    OBSERVER_LINK_ROLE_CORE1 = 1,
    OBSERVER_LINK_ROLE_CORE3 = 3,
    OBSERVER_LINK_ROLE_CORE4 = 4
} observerLinkRole;

typedef enum
{
    OBSERVER_LINK_MSG_HELLO = 1,
    OBSERVER_LINK_MSG_HEARTBEAT = 2,
    OBSERVER_LINK_MSG_DIAGNOSTICS = 3,
    OBSERVER_LINK_MSG_CONFIG_SNAPSHOT = 4,
    OBSERVER_LINK_MSG_CONFIG_ACK = 5,
    OBSERVER_LINK_MSG_KVM_CONTROL = 6,
    OBSERVER_LINK_MSG_KVM_EVENT = 7,
    OBSERVER_LINK_MSG_KVM_ACK = 8,
    OBSERVER_LINK_MSG_KVM_MENU_STATUS = 9,
    OBSERVER_LINK_MSG_PLANNING_TRACK_FRAGMENT = 10,
    OBSERVER_LINK_MSG_VIEW_OVERLAY = 11,
    OBSERVER_LINK_MSG_HEALTH = 12,
    OBSERVER_LINK_MSG_PARAM_REQUEST = 13,
    OBSERVER_LINK_MSG_PARAM_RESPONSE = 14,
    OBSERVER_LINK_MSG_PARAM_GLOBAL_STATE = 15,
    OBSERVER_LINK_MSG_PARAM_GLOBAL_REQUEST = 16
} observerLinkMessageType;

typedef enum
{
    OBSERVER_LINK_KVM_RESULT_NONE = 0,
    OBSERVER_LINK_KVM_RESULT_EXECUTED = 1,
    OBSERVER_LINK_KVM_RESULT_UNHANDLED = 2,
    OBSERVER_LINK_KVM_RESULT_NO_LEASE = 3,
    OBSERVER_LINK_KVM_RESULT_BAD_PAYLOAD = 4,
    OBSERVER_LINK_KVM_RESULT_WRONG_TARGET = 5,
    OBSERVER_LINK_KVM_RESULT_STALE_EPOCH = 6,
    OBSERVER_LINK_KVM_RESULT_GLOBAL_EVENT_REJECTED = 7,
    OBSERVER_LINK_KVM_RESULT_GAP = 8,
    OBSERVER_LINK_KVM_RESULT_OLD_SEQ = 9
} observerLinkKvmResult;

typedef enum
{
    OBSERVER_LINK_CONFIG_NONE = 0,
    OBSERVER_LINK_CONFIG_RECEIVED = 1,
    OBSERVER_LINK_CONFIG_STAGED = 2,
    OBSERVER_LINK_CONFIG_APPLIED = 3,
    OBSERVER_LINK_CONFIG_REJECTED = 4
} observerLinkConfigStatus;

typedef enum
{
    OBSERVER_LINK_REJECT_NONE = 0,
    OBSERVER_LINK_REJECT_BAD_PAYLOAD = 1,
    OBSERVER_LINK_REJECT_BAD_HASH = 2,
    OBSERVER_LINK_REJECT_OLD_REVISION = 3,
    OBSERVER_LINK_REJECT_REVISION_CONFLICT = 4,
    OBSERVER_LINK_REJECT_UNSUPPORTED = 5
} observerLinkRejectReason;

typedef struct
{
    uint8_t major;
    uint8_t minor;
    uint8_t type;
    uint8_t flags;
    uint16_t payloadLength;
    uint32_t bootSession;
    uint32_t packetSeq;
    uint32_t tickMs;
    uint8_t payload[OBSERVER_LINK_MAX_PAYLOAD_BYTES];
} observerLinkFrame;

typedef struct
{
    uint8_t bytes[OBSERVER_LINK_MAX_FRAME_BYTES];
    uint16_t used;
    uint16_t expected;
    uint32_t validFrames;
    uint32_t crcErrors;
    uint32_t lengthErrors;
    uint32_t versionErrors;
} observerLinkParser;

typedef struct
{
    uint32_t revision;
    uint32_t hash;
    uint8_t detectMode;
    uint8_t maxBeacons;
    uint16_t edgePredictionHoldMs;
    uint8_t sourceId;
    uint8_t profileVersion;
    uint16_t beaconSizeMin;
    uint16_t beaconSizeMax;
    float beaconEccMax;
    uint8_t beaconBrightnessMin;
    uint16_t beaconMaxEndpoints;
    float beaconFillMin;
    float beaconHuMax;
    uint16_t beaconHuAreaMin;
    float trackMaxAssocDist;
    float trackSizeRatioMax;
    uint16_t trackConfirmHits;
    uint16_t trackDropMisses;
    uint16_t trackCoastMisses;
    float trackPositionAlpha;
    float trackSizeAlpha;
    float trackAreaVelAlpha;
    float trackAssocScoreMax;
    float trackAssocAreaWeight;
    float trackAssocAreaVelWeight;
    float beaconHuTemplate[7];
    uint8_t c1BorderEnterLeft;
    uint8_t c1BorderEnterRight;
    uint8_t c1BorderEnterTop;
    uint8_t c1BorderEnterBottom;
    uint8_t c1BorderExitLeft;
    uint8_t c1BorderExitRight;
    uint8_t c1BorderExitTop;
    uint8_t c1BorderExitBottom;
    uint8_t observerBorderEnterLeft;
    uint8_t observerBorderEnterRight;
    uint8_t observerBorderEnterTop;
    uint8_t observerBorderEnterBottom;
    uint8_t observerBorderExitLeft;
    uint8_t observerBorderExitRight;
    uint8_t observerBorderExitTop;
    uint8_t observerBorderExitBottom;
    uint8_t c1EdgeBandLeft;
    uint8_t c1EdgeBandRight;
    uint8_t c1EdgeBandTop;
    uint8_t c1EdgeBandBottom;
    uint8_t observerEdgeBandLeft;
    uint8_t observerEdgeBandRight;
    uint8_t observerEdgeBandTop;
    uint8_t observerEdgeBandBottom;
} observerLinkSharedConfig;

typedef struct
{
    uint32_t ownerSession;
    uint32_t revision;
    uint32_t hash;
    uint8_t desiredMode;
    uint8_t appliedMode;
    uint8_t status;
    uint8_t reason;
} observerLinkConfigAck;

typedef struct
{
    uint32_t validFrames;
    uint32_t crcErrors;
    uint32_t lengthErrors;
    uint32_t versionErrors;
    uint32_t rxOverflowErrors;
    uint32_t rxFrameErrors;
    uint32_t rxParityErrors;
    uint32_t txDeferred;
} observerLinkDiagnostics;

typedef struct
{
    uint32_t targetSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t leaseMs;
    uint8_t target;
} observerLinkKvmControl;

typedef struct
{
    uint32_t targetSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t eventSeq;
    uint8_t target;
    uint8_t keyId;
    uint8_t keyState;
    uint8_t flags;
} observerLinkKvmEvent;

typedef struct
{
    uint32_t targetSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t eventSeq;
    uint32_t expectedSeq;
    uint8_t target;
    uint8_t result;
    uint8_t menuState;
    uint8_t flags;
} observerLinkKvmAck;

typedef struct
{
    uint32_t targetSession;
    uint32_t routeSession;
    uint32_t routeEpoch;
    uint32_t lastEventSeq;
    uint32_t screenRevision;
    uint8_t target;
    uint8_t menuState;
    uint8_t flags;
    uint8_t lastAckResult;
} observerLinkKvmMenuStatus;

typedef struct
{
    uint8_t detectMode;
    uint8_t protocolCompatible;
    uint8_t algorithmsReady;
    uint8_t configCompatible;
    uint8_t cameraControlState;
    uint8_t activeSource;
    uint8_t controlClass;
    uint8_t flags;
    uint8_t navState;
    uint8_t beaconCount;
    uint16_t targetX;
    uint16_t targetY;
    uint16_t targetSize;
    int16_t errXQ4;
    int16_t errYQ4;
    uint8_t systemPhase;
    uint8_t systemFlags;
    uint8_t primaryReason;
    uint8_t desiredTarget;
    uint8_t ownerTarget;
} observerLinkControlStatus;

typedef struct
{
    uint32_t ownerSession;
    uint32_t appFrameSeq;
    uint32_t captureTickMs;
    uint32_t bridgeSeq;
    uint16_t frameAgeMs;
    uint16_t bridgeAgeMs;
    uint8_t sourceId;
    uint8_t cameraState;
    uint8_t configState;
    uint8_t flags;
} observerLinkHealth;

/* ownerSession是发送端Core1 boot session；接收端只接受与当前peer session一致的DTO。 */
typedef struct
{
    uint32_t overlaySeq;
    uint32_t sourceFrameSeq;
    uint32_t ownerSession;
    uint32_t configRevision;
    uint32_t configHash;
    uint16_t flags;
    uint16_t selectedTrackId;
    uint16_t activeCenterX;
    uint16_t activeCenterY;
    uint16_t deadzoneEnterRadius;
    uint16_t deadzoneExitRadius;
    uint16_t selectedX;
    uint16_t selectedY;
    uint16_t selectedSize;
    uint16_t poseX;
    uint16_t poseY;
    int16_t poseHeadingQ8;
    uint8_t selectedFlags;
    uint8_t poseFlags;
    uint8_t detectMode;
} observerLinkViewOverlay;

typedef struct
{
    uint8_t centerX;
    uint8_t centerY;
    uint8_t predX;
    uint8_t predY;
    uint16_t size;
    uint16_t predSize;
    uint16_t trackId;
    uint16_t misses;
    uint8_t flags;
    int16_t velXQ7;
    int16_t velYQ7;
    int16_t areaVelQ0;
} observerLinkPlanningTrack;

typedef struct
{
    uint8_t valid;
    uint8_t sourceId;
    uint8_t detectMode;
    uint8_t truncated;
    uint32_t ownerSession;
    uint32_t revision;
    uint32_t hash;
    uint32_t appFrameSeq;
    uint32_t captureTickMs;
    uint32_t trackerFrameSeq;
    uint8_t confirmedTotal;
    uint8_t freshTotal;
    uint8_t freshLeft;
    uint8_t freshRight;
    uint8_t retainedCount;
    observerLinkPlanningTrack tracks[OBSERVER_LINK_MAX_TRACKS];
} observerLinkPlanningTrackSnapshot;

typedef struct
{
    uint8_t sourceId;
    uint8_t detectMode;
    uint8_t truncated;
    uint8_t fragmentIndex;
    uint8_t fragmentCount;
    uint8_t firstTrack;
    uint8_t trackCount;
    uint8_t retainedCount;
    uint32_t ownerSession;
    uint32_t revision;
    uint32_t hash;
    uint32_t appFrameSeq;
    uint32_t captureTickMs;
    uint32_t trackerFrameSeq;
    uint8_t confirmedTotal;
    uint8_t freshTotal;
    uint8_t freshLeft;
    uint8_t freshRight;
    observerLinkPlanningTrack tracks[OBSERVER_LINK_PLANNING_TRACKS_PER_FRAGMENT];
} observerLinkPlanningTrackFragment;

void observerLinkParserInit(observerLinkParser *parser);
uint8_t observerLinkParserFeed(observerLinkParser *parser, uint8_t byte, observerLinkFrame *frame);
uint16_t observerLinkEncodeFrame(const observerLinkFrame *frame, uint8_t *output, uint16_t capacity);
uint8_t observerLinkEncodeHello(uint8_t role, uint32_t capabilities, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeHello(const uint8_t *payload, uint16_t length, uint8_t *role, uint32_t *capabilities);
uint8_t observerLinkEncodeSharedConfig(const observerLinkSharedConfig *config, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeSharedConfig(const uint8_t *payload, uint16_t length, observerLinkSharedConfig *config);
uint32_t observerLinkSharedConfigHash(const observerLinkSharedConfig *config);
uint8_t observerLinkSharedConfigIsValid(const observerLinkSharedConfig *config);
uint8_t observerLinkEncodeConfigAck(const observerLinkConfigAck *ack, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeConfigAck(const uint8_t *payload, uint16_t length, observerLinkConfigAck *ack);
uint8_t observerLinkEncodeDiagnostics(const observerLinkDiagnostics *diagnostics, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeDiagnostics(const uint8_t *payload, uint16_t length, observerLinkDiagnostics *diagnostics);
uint8_t observerLinkEncodeKvmControl(const observerLinkKvmControl *control, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeKvmControl(const uint8_t *payload, uint16_t length, observerLinkKvmControl *control);
uint8_t observerLinkEncodeKvmEvent(const observerLinkKvmEvent *event, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeKvmEvent(const uint8_t *payload, uint16_t length, observerLinkKvmEvent *event);
uint8_t observerLinkEncodeKvmAck(const observerLinkKvmAck *ack, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeKvmAck(const uint8_t *payload, uint16_t length, observerLinkKvmAck *ack);
uint8_t observerLinkEncodeKvmMenuStatus(const observerLinkKvmMenuStatus *status, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeKvmMenuStatus(const uint8_t *payload, uint16_t length, observerLinkKvmMenuStatus *status);
uint8_t observerLinkEncodeControlStatus(const observerLinkControlStatus *status,
    uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeControlStatus(const uint8_t *payload, uint16_t length,
    observerLinkControlStatus *status);
uint8_t observerLinkEncodeHealth(const observerLinkHealth *health,
    uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeHealth(const uint8_t *payload, uint16_t length,
    observerLinkHealth *health);
uint8_t observerLinkEncodeViewOverlay(const observerLinkViewOverlay *overlay,
    uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodeViewOverlay(const uint8_t *payload, uint16_t length,
    observerLinkViewOverlay *overlay);
uint8_t observerLinkPlanningTrackFragmentCount(uint8_t retainedCount);
uint8_t observerLinkEncodePlanningTrackFragment(
    const observerLinkPlanningTrackSnapshot *snapshot,
    uint8_t fragmentIndex, uint8_t *payload, uint16_t *length);
uint8_t observerLinkDecodePlanningTrackFragment(const uint8_t *payload,
    uint16_t length, observerLinkPlanningTrackFragment *fragment);
uint8_t observerLinkQuantizeSigned(float value, float scale,
    float minimum, float maximum, int16_t *quantized);

#endif /* OBSERVER_LINK_PROTOCOL_H */
