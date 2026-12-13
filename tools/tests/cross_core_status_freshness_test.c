#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../../core0_cyt4bb7/project/code/comm/crossCoreLink.c"

static uartLinkProtoStatusEnum g_inputStatus = UART_LINK_PROTO_STATUS_OK;
static uartLinkFrameStruct g_inputFrame;
static uartLinkFrameStruct g_encodedFrame;
static paramSyncMailboxRequest g_mailboxRequest;
static paramSyncMailboxResponse g_mailboxResponse;
static uint8_t g_mailboxResponseReady;
static paramSyncGlobalState g_writtenParamGlobalState;
static paramSyncGlobalRequest g_sharedParamGlobalRequest;
static uint32_t g_paramGlobalEncodeCount;
static uint8_t g_sharedParamGlobalRequestReady;
static uint32_t g_paramGlobalClearCount;

void uartLinkProtoInit(uartLinkParserStruct *parser) { memset(parser, 0, sizeof(*parser)); }
uartLinkProtoStatusEnum uartLinkProtoEncode(const uartLinkFrameStruct *frame,
    uint8_t *buffer, uint8_t bufferSize)
{
    g_encodedFrame = *frame;
    if (frame->type == UART_LINK_TYPE_PARAM_GLOBAL_REQUEST)
        g_paramGlobalEncodeCount++;
    (void) buffer;
    (void) bufferSize;
    return UART_LINK_PROTO_STATUS_OK;
}
uartLinkProtoStatusEnum uartLinkProtoInputByte(uartLinkParserStruct *parser,
    uint8_t data, uartLinkFrameStruct *frame)
{
    (void) parser;
    (void) data;
    if (g_inputStatus == UART_LINK_PROTO_STATUS_FRAME_READY) *frame = g_inputFrame;
    return g_inputStatus;
}
uint8_t paramSyncMailboxPublishRequest(const paramSyncMailboxRequest *request)
{ g_mailboxRequest = *request; return 1u; }
uint8_t paramSyncMailboxTryReadResponse(paramSyncMailboxResponse *response)
{
    if (g_mailboxResponseReady == 0u) return 0u;
    *response = g_mailboxResponse;
    return 1u;
}
void coreDataWriteKvmStatusToMenu(const kvmStatusToMenuStruct *src) { (void) src; }
uint8_t coreDataTryReadVisionDebugToFlight(visionDebugToFlightStruct *dst)
{ (void) dst; return 0u; }
void coreDataWriteParamGlobalState(const paramSyncGlobalState *src)
{ g_writtenParamGlobalState = *src; }
void coreDataClearParamGlobalState(void) { g_paramGlobalClearCount++; }
uint8_t coreDataTryReadParamGlobalRequest(paramSyncGlobalRequest *dst)
{
    if (g_sharedParamGlobalRequestReady == 0u) return 0u;
    *dst = g_sharedParamGlobalRequest;
    return 1u;
}

static uartLinkFrameStruct statusFrame(uint8_t seq, uint16_t count, uint8_t flags)
{
    uartLinkFrameStruct frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = UART_LINK_TYPE_STATUS;
    frame.sequence = seq;
    frame.beaconCount = count;
    frame.linkFlags = (uint8_t) (flags | UART_LINK_STATUS_FLAG_LINK_OK);
    return frame;
}

static void pollFrame(const uartLinkFrameStruct *frame)
{
    cclState.rxQueue[cclState.rxTail] = *frame;
    cclState.rxTail = cclNextIndex(cclState.rxTail);
    cclState.rxCount++;
    cclState.initReadyFlag = 1u;
    crossCoreLinkPoll();
}

static void testParamBridgeTransport(void)
{
    uartLinkFrameStruct frame;
    uint8_t i;

    memset(&cclState, 0, sizeof(cclState));
    cclState.core1QuietMs = 123u;
    memset(&g_inputFrame, 0, sizeof(g_inputFrame));
    g_inputFrame.type = UART_LINK_TYPE_PARAM_REQUEST;
    g_inputStatus = UART_LINK_PROTO_STATUS_FRAME_READY;
    cclHandleByte(0u);
    assert(cclState.paramRxCount == 1u && cclState.rxCount == 0u);
    assert(cclState.core1QuietMs == 123u);
    g_inputFrame.type = UART_LINK_TYPE_HEARTBEAT;
    cclHandleByte(0u);
    assert(cclState.rxCount == 1u && cclState.core1QuietMs == 0u);
    g_inputStatus = UART_LINK_PROTO_STATUS_OK;

    memset(&cclState, 0, sizeof(cclState));
    memset(&g_mailboxRequest, 0, sizeof(g_mailboxRequest));
    cclParamBridgeBootRetained = 7u;
    cclParamMailboxRequestRetained = 20u;
    memset(&frame, 0, sizeof(frame));
    frame.type = UART_LINK_TYPE_PARAM_REQUEST;
    frame.paramOp = PARAM_SYNC_OP_PREPARE_CHUNK;
    frame.paramReserved = 0u;
    frame.paramTarget = 0u;
    frame.paramRequestId = 123u;
    frame.paramOffset = 15u;
    frame.paramStatus = UART_LINK_PARAM_TRANSPORT_BEGIN;
    cclHandleParamRequest(&frame);
    assert(cclState.paramAssemblyActive == 1u);

    frame.paramStatus = 0u;
    frame.paramOffset = 0u;
    frame.paramLength = UART_LINK_PARAM_DATA_BYTES;
    for (i = 0u; i < frame.paramLength; i++) frame.paramData[i] = (uint8_t)(i + 1u);
    cclHandleParamRequest(&frame);
    assert(cclState.paramReceivedBytes == UART_LINK_PARAM_DATA_BYTES);
    cclHandleParamRequest(&frame); /* 相同分片幂等。 */
    assert(cclState.paramReceivedBytes == UART_LINK_PARAM_DATA_BYTES);

    frame.paramOffset = UART_LINK_PARAM_DATA_BYTES;
    frame.paramLength = 3u;
    frame.paramData[0] = 13u;
    frame.paramData[1] = 14u;
    frame.paramData[2] = 15u;
    cclHandleParamRequest(&frame);
    assert(cclState.paramRequestPublished == 1u);
    assert(g_mailboxRequest.producerBootGeneration == 7u);
    assert(g_mailboxRequest.transactionId == 21u);
    assert(g_mailboxRequest.transactionId != frame.paramRequestId);
    assert(g_mailboxRequest.slot == 1u);
    assert(g_mailboxRequest.dataLength == 15u);
    for (i = 0u; i < 15u; i++) assert(g_mailboxRequest.data[i] == (uint8_t)(i + 1u));

    memset(&g_mailboxResponse, 0, sizeof(g_mailboxResponse));
    g_mailboxResponseReady = 1u;
    g_mailboxResponse.transactionId = frame.paramRequestId; /* 线层requestId不得命中邮箱事务。 */
    g_mailboxResponse.offset = g_mailboxRequest.offset;
    g_mailboxResponse.op = PARAM_SYNC_OP_PREPARE_CHUNK;
    g_mailboxResponse.slot = 1u;
    g_mailboxResponse.target = 0u;
    frame.paramOp = UART_LINK_PARAM_OP_POLL;
    frame.paramOffset = 0u;
    frame.paramLength = 0u;
    cclHandleParamRequest(&frame);
    assert(cclState.paramResponseValid == 0u);
    g_mailboxResponse.transactionId = g_mailboxRequest.transactionId;
    g_mailboxResponse.producerBootGeneration = 7u;
    g_mailboxResponse.status = PARAM_SYNC_STATUS_OK;
    g_mailboxResponse.dataLength = 2u;
    g_mailboxResponse.data[0] = 0xA5u;
    g_mailboxResponse.data[1] = 0x5Au;
    cclHandleParamRequest(&frame);
    assert(cclState.paramResponseValid == 1u);

    cclState.paramQuietMs = CCL_PARAM_TRANSPORT_TIMEOUT_MS;
    cclState.initReadyFlag = 1u;
    cclState.rxCount = 0u;
    cclState.paramRxCount = 0u;
    crossCoreLinkPoll();
    assert(cclState.paramRequestPublished == 0u);
    assert(cclState.paramResponseValid == 0u);

    /* cm7_1 owner在同一桥接核存活期间重启：旧in-flight必须显式失效，
       不能把新boot的应答当成原owner连续执行的成功。 */
    frame.paramOp = PARAM_SYNC_OP_FINISH;
    frame.paramRequestId = 124u;
    frame.paramStatus = UART_LINK_PARAM_TRANSPORT_BEGIN;
    frame.paramOffset = 0u;
    frame.paramLength = 0u;
    cclHandleParamRequest(&frame);
    assert(cclState.paramRequestPublished == 1u);
    memset(&g_mailboxResponse, 0, sizeof(g_mailboxResponse));
    g_mailboxResponseReady = 1u;
    g_mailboxResponse.producerBootGeneration = 8u;
    g_mailboxResponse.transactionId = g_mailboxRequest.transactionId;
    g_mailboxResponse.offset = g_mailboxRequest.offset;
    g_mailboxResponse.op = PARAM_SYNC_OP_FINISH;
    g_mailboxResponse.slot = 0u;
    g_mailboxResponse.target = 0u;
    g_mailboxResponse.status = PARAM_SYNC_STATUS_OK;
    frame.paramOp = UART_LINK_PARAM_OP_POLL;
    frame.paramStatus = 0u;
    cclHandleParamRequest(&frame);
    assert(g_encodedFrame.paramStatus == UART_LINK_PARAM_OWNER_RESTART);
    assert(cclState.paramRequestPublished == 0u);
    assert(cclState.paramResponseValid == 0u);
    assert(cclState.paramOwnerBootGeneration == 8u);

    /* 同一外层请求重放后以新boot建立连续性。 */
    frame.paramOp = PARAM_SYNC_OP_FINISH;
    frame.paramStatus = UART_LINK_PARAM_TRANSPORT_BEGIN;
    cclHandleParamRequest(&frame);
    g_mailboxResponse.transactionId = g_mailboxRequest.transactionId;
    g_mailboxResponse.offset = g_mailboxRequest.offset;
    frame.paramOp = UART_LINK_PARAM_OP_POLL;
    frame.paramStatus = 0u;
    cclHandleParamRequest(&frame);
    assert(cclState.paramResponseValid == 1u);
    assert(g_encodedFrame.paramOp == PARAM_SYNC_OP_FINISH);
    assert(g_encodedFrame.paramStatus == PARAM_SYNC_STATUS_OK);

    memset(&cclState, 0, sizeof(cclState));
    frame.paramOp = PARAM_SYNC_OP_PREPARE_CHUNK;
    frame.paramStatus = UART_LINK_PARAM_TRANSPORT_BEGIN;
    frame.paramOffset = 12u;
    frame.paramLength = 0u;
    cclHandleParamRequest(&frame);
    frame.paramStatus = 0u;
    frame.paramOffset = 1u; /* 首片乱序，fail-closed撤销本次聚合。 */
    frame.paramLength = 1u;
    cclHandleParamRequest(&frame);
    assert(cclState.paramAssemblyActive == 0u);
    assert(cclState.paramRequestPublished == 0u);

    cclState.paramRequestPublished = 1u;
    cclState.paramResponseValid = 1u;
    cclState.paramWireRequestId = 0x1234u;
    cclResetProducerSession(0x99u);
    assert(cclState.paramRequestPublished == 0u);
    assert(cclState.paramResponseValid == 0u);
    assert(cclState.paramWireRequestId == 0u);
    g_mailboxResponseReady = 0u;
}

static paramSyncGlobalState readyParamGlobalState(uint32_t boot,
    uint32_t sequence)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = boot;
    state.sequence = sequence;
    state.origin = 0xFFu;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_READY;
    state.target = 0xFFu;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_READY |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static paramSyncGlobalState progressParamGlobalState(
    const paramSyncGlobalRequest *request, uint32_t boot, uint32_t sequence)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = boot;
    state.sequence = sequence;
    state.requestBootGeneration = request->producerBootGeneration;
    state.requestSequence = request->sequence;
    state.transactionId = 0x1234u;
    state.origin = request->origin;
    state.action = request->action;
    state.slot = request->slot;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_REQUESTED;
    state.target = 0u;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_BUSY;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static void testParamGlobalBridgeWithoutReadyGate(void)
{
    paramSyncGlobalState state;
    uint32_t sendsBeforeReconnect;

    memset(&cclState, 0, sizeof(cclState));
    memset(&g_writtenParamGlobalState, 0,
        sizeof(g_writtenParamGlobalState));
    memset(&g_sharedParamGlobalRequest, 0,
        sizeof(g_sharedParamGlobalRequest));
    g_sharedParamGlobalRequest.producerBootGeneration = 0x101u;
    g_sharedParamGlobalRequest.sequence = 7u;
    g_sharedParamGlobalRequest.origin = 0u;
    g_sharedParamGlobalRequest.action =
        PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME;
    g_sharedParamGlobalRequest.slot = 2u;
    g_sharedParamGlobalRequestReady = 1u;
    g_paramGlobalEncodeCount = 0u;
    g_paramGlobalClearCount = 0u;
    cclState.initReadyFlag = 1u;
    cclState.paramGlobalStateQuietMs = CCL_PARAM_GLOBAL_STATE_LOST_MS;
    cclState.paramGlobalRequestTxMs = CCL_PARAM_GLOBAL_REQUEST_TX_MS;

    /* 无全局状态、未READY时也直接转发，不在Core0本地拒绝。 */
    crossCoreLinkPoll();
    assert(g_paramGlobalEncodeCount == 1u);
    assert(cclState.paramGlobalRequestAcked == 0u);

    state = readyParamGlobalState(0xC001u, 1u);
    state.phase = PARAM_SYNC_GLOBAL_PHASE_UNINITIALIZED;
    state.flags = 0u;
    state.readyMask = 0u;
    cclAcceptParamGlobalState(&state);
    assert(cclState.paramGlobalRequestAcked == 0u);
    cclState.paramGlobalRequestTxMs = CCL_PARAM_GLOBAL_REQUEST_TX_MS;
    crossCoreLinkPoll();
    assert(g_paramGlobalEncodeCount == 2u);

    /* Core1回显同一请求身份后停止重发。 */
    state = progressParamGlobalState(&g_sharedParamGlobalRequest, 0xC001u, 2u);
    cclAcceptParamGlobalState(&state);
    assert(cclState.paramGlobalRequestAcked != 0u);
    cclState.paramGlobalRequestTxMs = CCL_PARAM_GLOBAL_REQUEST_TX_MS;
    crossCoreLinkPoll();
    assert(g_paramGlobalEncodeCount == 2u);

    /* 新请求即使当前状态仍BUSY/非READY也必须转发。 */
    g_sharedParamGlobalRequest.sequence++;
    cclState.paramGlobalRequestTxMs = CCL_PARAM_GLOBAL_REQUEST_TX_MS;
    crossCoreLinkPoll();
    assert(g_paramGlobalEncodeCount == 3u);
    assert(cclState.paramGlobalRequestAcked == 0u);

    /* 已发请求跨状态链路丢失时取消，避免恢复后重放旧写事务。 */
    cclState.paramGlobalStateQuietMs = CCL_PARAM_GLOBAL_STATE_LOST_MS;
    crossCoreLinkPoll();
    assert(cclState.paramGlobalRequestAcked != 0u);
    assert(g_paramGlobalClearCount == 1u);
    sendsBeforeReconnect = g_paramGlobalEncodeCount;

    state = readyParamGlobalState(0xC002u, 1u);
    cclAcceptParamGlobalState(&state);
    cclState.paramGlobalRequestTxMs = CCL_PARAM_GLOBAL_REQUEST_TX_MS;
    crossCoreLinkPoll();
    assert(g_paramGlobalEncodeCount == sendsBeforeReconnect);
    g_sharedParamGlobalRequestReady = 0u;
}

static void testCore0PoseQualification(void)
{
    visionDebugToFlightStruct dbg;
    uartLinkFrameStruct frame;
    const uint8_t positionFlags = UART_LINK_POSE_FLAG_TRACK_LOCKED |
        UART_LINK_POSE_FLAG_POSITION_NUMERIC_VALID |
        UART_LINK_POSE_FLAG_POSITION_FRESH;

    memset(&dbg, 0, sizeof(dbg));
    dbg.trackingState = CCL_OM_TRACK_LOCKED;
    dbg.contourCount = 1u;
    dbg.filteredCenterX = 80.0f;
    dbg.filteredCenterY = 60.0f;
    dbg.orientationFresh = 1u;
    dbg.orientation = 0.25f;
    dbg.orientationConfidence = 0.8f;
    dbg.orientProtectState = CCL_OM_ORIENT_NORMAL;
    cclBuildCore0PoseFrame(&dbg, 7u, 9u, &frame);
    assert(frame.type == UART_LINK_TYPE_CORE0_POSE);
    assert(frame.sequence == 7u && frame.poseEpoch == 9u);
    assert(frame.poseFlags == (uint8_t) (positionFlags |
        UART_LINK_POSE_FLAG_HEADING_FRESH));
    assert(frame.poseXQ8 == 80u * 256u && frame.poseYQ8 == 60u * 256u);
    assert(frame.poseOrientationRad == 0.25f && frame.poseConfidenceQ8 != 0u);

    /* 朝向拒绝或非法不得拖累同拍位置。 */
    dbg.orientationFresh = 0u;
    dbg.orientation = NAN;
    cclBuildCore0PoseFrame(&dbg, 8u, 9u, &frame);
    assert(frame.poseFlags == positionFlags);
    assert(frame.poseXQ8 != 0u && frame.poseYQ8 != 0u);
    assert(frame.poseOrientationRad == 0.0f && frame.poseConfidenceQ8 == 0u);
    dbg.orientationFresh = 1u;
    dbg.orientation = 0.25f;
    dbg.orientProtectState = 1u;
    cclBuildCore0PoseFrame(&dbg, 9u, 9u, &frame);
    assert(frame.poseFlags == positionFlags);

    /* 位置非法只清位置，真实新鲜航向仍可独立更新。 */
    dbg.orientProtectState = CCL_OM_ORIENT_NORMAL;
    dbg.filteredCenterX = NAN;
    cclBuildCore0PoseFrame(&dbg, 10u, 9u, &frame);
    assert(frame.poseFlags == (UART_LINK_POSE_FLAG_TRACK_LOCKED |
        UART_LINK_POSE_FLAG_HEADING_FRESH));
    assert(frame.poseXQ8 == 0u && frame.poseYQ8 == 0u);
    assert(frame.poseOrientationRad == 0.25f && frame.poseConfidenceQ8 != 0u);

    dbg.filteredCenterX = CCL_CORE0_POSE_MAX_X + 1.0f;
    dbg.orientationConfidence = 1.1f;
    cclBuildCore0PoseFrame(&dbg, 11u, 9u, &frame);
    assert(frame.poseFlags == UART_LINK_POSE_FLAG_TRACK_LOCKED);
    assert(frame.poseXQ8 == 0u && frame.poseYQ8 == 0u);
    assert(frame.poseOrientationRad == 0.0f && frame.poseConfidenceQ8 == 0u);

    dbg.filteredCenterX = 80.0f;
    dbg.orientationConfidence = 0.8f;
    dbg.targetLost = 1u;
    cclBuildCore0PoseFrame(&dbg, 12u, 9u, &frame);
    assert(frame.poseFlags == (UART_LINK_POSE_FLAG_TRACK_LOCKED |
        UART_LINK_POSE_FLAG_TARGET_LOST |
        UART_LINK_POSE_FLAG_HEADING_FRESH));
    assert(frame.poseXQ8 == 0u && frame.poseYQ8 == 0u);
    assert(frame.poseOrientationRad == 0.25f && frame.poseConfidenceQ8 != 0u);

    /* 航向资格只由朝向侧事实决定，不依赖位置跟踪状态。 */
    dbg.trackingState = 0u;
    dbg.contourCount = 0u;
    dbg.targetLost = 0u;
    cclBuildCore0PoseFrame(&dbg, 13u, 9u, &frame);
    assert(frame.poseFlags == UART_LINK_POSE_FLAG_HEADING_FRESH);
    assert(frame.poseXQ8 == 0u && frame.poseYQ8 == 0u);
    assert(frame.poseOrientationRad == 0.25f && frame.poseConfidenceQ8 != 0u);
}

int main(void)
{
    uartLinkFrameStruct frame;
    uint32_t statusSeq;
    uint32_t beaconSeq;
    crossCoreFlightFactsSnapshotStruct facts;

    testCore0PoseQualification();
    testParamBridgeTransport();
    testParamGlobalBridgeWithoutReadyGate();

    memset(&cclState, 0, sizeof(cclState));
    /* 只有STATUS离线栅栏可绑定producer；在线时其它session不能抢占。 */
    memset(&cclState, 0, sizeof(cclState));
    cclState.statusQuietMs = CCL_STATUS_LOST_MS;
    /* 缺LINK_OK的STATUS不得绑定、续鲜或清除fail-closed事实。 */
    frame = statusFrame(9u, 0u, 0u);
    frame.linkFlags = 0u;
    frame.producerBootSession = 0x99u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0u);
    assert(cclState.statusQuietMs == CCL_STATUS_LOST_MS);
    assert(cclState.core1ReportedCore2Lost == 1u);
    assert(cclState.core1ReportedRequiredVisionFault == 1u);
    assert(cclState.core1ReportedFaultSource == 2u);
    assert(cclState.core1ReportedFaultClass == 4u);

    frame = statusFrame(9u, 0u, 0u);
    frame.linkFlags |= UART_LINK_STATUS_FLAG_CORE2_ATTITUDE_FAULT;
    frame.producerBootSession = 0x98u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0x98u);
    assert(cclState.core1ReportedCore2AttitudeFault == 1u);
    crossCoreLinkGetFlightFactsSnapshot(&facts);
    assert(facts.core2AttitudeFault == 1u);
    cclState.statusQuietMs = CCL_STATUS_LOST_MS;
    crossCoreLinkGetFlightFactsSnapshot(&facts);
    assert(facts.statusValid == 0u);
    assert(facts.core2AttitudeFault == 0u);
    frame = statusFrame(10u, 0u, 0u);
    frame.producerBootSession = 0x98u;
    pollFrame(&frame);
    assert(cclState.core1ReportedCore2AttitudeFault == 0u);
    crossCoreLinkGetFlightFactsSnapshot(&facts);
    assert(facts.statusValid == 1u);
    assert(facts.core2AttitudeFault == 0u);
    memset(&cclState, 0, sizeof(cclState));
    cclState.statusQuietMs = CCL_STATUS_LOST_MS;
    cclState.core1ReportedCore2Lost = 1u;
    cclState.core1ReportedRequiredVisionFault = 1u;
    frame = statusFrame(9u, 0u, 0u);
    frame.faultSource = 3u;
    frame.producerBootSession = 0x97u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0u);
    frame = statusFrame(9u, 1u, UART_LINK_STATUS_FLAG_BEACON_SEARCHING);
    frame.producerBootSession = 0x96u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0u);

    frame = statusFrame(10u, 0u, 0u);
    frame.producerBootSession = 0x22u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0x22u);
    assert(cclState.statusQuietMs == 0u);
    assert(cclState.motionSessionFenced == 0u);
    frame.sequence = 11u;
    frame.producerBootSession = 0x11u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0x22u);
    assert(cclState.statusWireSeq == 10u);

    /* 在线语义非法帧立即进入fail-closed，但不能抢占producer身份。 */
    frame = statusFrame(12u, 0u, 0u);
    frame.linkFlags = 0u;
    frame.producerBootSession = 0x44u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0x22u);
    assert(cclState.statusWireSeq == 10u);
    assert(cclState.statusQuietMs == CCL_STATUS_LOST_MS);
    assert(cclState.core1ReportedRequiredVisionFault == 1u);

    /* fail-closed后只由完整合法STATUS重绑。 */
    frame = statusFrame(13u, 0u, UART_LINK_STATUS_FLAG_CORE2_LOST |
        UART_LINK_STATUS_FLAG_REQUIRED_VISION_FAULT);
    frame.faultSource = 2u;
    frame.faultClass = 2u;
    frame.producerBootSession = 0x22u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 0x22u);
    assert(cclState.statusQuietMs == 0u);
    assert(cclState.core1ReportedRequiredVisionFault == 1u);

    /* 当前session首个非零MOTION拒绝，前进零帧建立fence后才允许非零。 */
    memset(&frame, 0, sizeof(frame));
    frame.type = UART_LINK_TYPE_MOTION;
    frame.producerBootSession = 0x22u;
    frame.sequence = 1u;
    frame.motionVx = 1.0f;
    pollFrame(&frame);
    assert(cclState.motionRxSeq == 0u && cclState.motionVx == 0.0f);
    frame.sequence = 2u;
    frame.motionVx = 0.0f;
    pollFrame(&frame);
    assert(cclState.motionSessionFenced == 1u && cclState.motionRxSeq == 1u);
    frame.sequence = 3u;
    frame.motionVx = 1.0f;
    pollFrame(&frame);
    assert(cclState.motionVx == 1.0f && cclState.motionRxSeq == 2u);

    /* STATUS超时先关闭绑定；单板冷启动回到低session仍可重绑并重新要求零fence。 */
    cclState.statusQuietMs = CCL_STATUS_LOST_MS;
    crossCoreLinkPoll();
    assert(cclState.motionSessionFenced == 0u);
    assert(cclState.motionVx == 0.0f);
    assert(cclState.motionQuietMs == CCL_MOTION_LOST_MS);
    frame.sequence = 4u;
    frame.motionVx = 0.0f;
    pollFrame(&frame);
    assert(cclState.motionSessionFenced == 0u && cclState.motionRxSeq == 2u);
    frame = statusFrame(1u, 0u, 0u);
    frame.producerBootSession = 1u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 1u);
    assert(cclState.statusQuietMs == 0u);
    assert(cclState.motionSessionFenced == 0u);
    assert(cclState.motionVx == 0.0f);
    frame.sequence = 2u;
    frame.producerBootSession = 0x22u;
    pollFrame(&frame);
    assert(cclState.producerBootSession == 1u && cclState.statusWireSeq == 1u);

    /* 同session旧zero不得重锚序号，否则其后的旧nonzero会恢复历史运动。 */
    memset(&cclState, 0, sizeof(cclState));
    memset(&frame, 0, sizeof(frame));
    frame.type = UART_LINK_TYPE_MOTION;
    frame.producerBootSession = 7u;
    frame.sequence = 10u;
    cclState.producerBootSession = 7u;
    cclState.statusQuietMs = 0u;
    pollFrame(&frame);
    assert(cclState.motionSessionFenced == 1u);
    assert(cclState.motionRxSeq == 1u);
    frame.sequence = 11u;
    frame.motionVx = 1.0f;
    pollFrame(&frame);
    assert(cclState.motionVx == 1.0f);
    assert(cclState.motionRxSeq == 2u);
    frame.sequence = 10u;
    frame.motionVx = 0.0f;
    pollFrame(&frame);
    assert(cclState.motionVx == 1.0f);
    assert(cclState.motionWireSeq == 11u);
    assert(cclState.motionRxSeq == 2u);
    frame.sequence = 11u;
    frame.motionVx = 2.0f;
    pollFrame(&frame);
    assert(cclState.motionVx == 1.0f);
    assert(cclState.motionRxSeq == 2u);

    memset(&cclState, 0, sizeof(cclState));
    cclState.core1QuietMs = 0u;
    cclState.statusQuietMs = CCL_STATUS_LOST_MS;
    cclState.core1ReportedCore2Lost = 1u;
    cclState.core1ReportedRequiredVisionFault = 1u;
    cclState.core1ReportedFaultSource = 4u;
    cclState.core1ReportedFaultClass = 2u;

    frame = statusFrame(10u, 2u,
        UART_LINK_STATUS_FLAG_BEACON_VALID |
        UART_LINK_STATUS_FLAG_BEACON_SEARCH_TIMEOUT |
        UART_LINK_STATUS_FLAG_REQUIRED_VISION_FAULT);
    frame.faultSource = 4u;
    frame.faultClass = 2u;
    cclHandleStatusFrame(&frame);
    assert(cclState.statusQuietMs == 0u);
    assert(cclState.statusRxSeq == 1u);
    assert(cclState.beaconStateSeq == 1u);
    assert(cclState.core1ReportedBeaconSearchTimedOut == 1u);

    /* 周期STATUS只刷新观测新鲜度，不制造新的信标语义事件。 */
    frame.sequence = 11u;
    cclHandleStatusFrame(&frame);
    assert(cclState.statusRxSeq == 2u);
    assert(cclState.beaconStateSeq == 1u);
    statusSeq = cclState.statusRxSeq;
    beaconSeq = cclState.beaconStateSeq;

    /* stale后的非前进低帧仅重锚wire，不得提交旧timeout或恢复链路事实。 */
    cclState.statusQuietMs = CCL_STATUS_LOST_MS;
    frame.sequence = 3u;
    cclHandleStatusFrame(&frame);
    assert(cclState.statusWireSeq == 3u);
    assert(cclState.statusQuietMs == CCL_STATUS_LOST_MS);
    assert(cclState.statusRxSeq == statusSeq);
    assert(cclState.beaconStateSeq == beaconSeq);
    assert(crossCoreLinkGetCore2LinkLost() == 1u);
    {
        uint8_t source;
        uint8_t faultClass;
        assert(crossCoreLinkGetRequiredVisionFault(&source, &faultClass) == 1u);
        assert(source == 2u && faultClass == 3u); /* STATUS stale合成为Core1 bridge fault。 */
    }

    /* 下一前进低帧才恢复业务；旧信标元组identity仍保持不变。 */
    frame.sequence = 4u;
    cclHandleStatusFrame(&frame);
    assert(cclState.statusQuietMs == 0u);
    assert(cclState.statusRxSeq != statusSeq);
    assert(cclState.beaconStateSeq == beaconSeq);

    /* stale非前进高帧始终拒绝。 */
    cclState.statusQuietMs = CCL_STATUS_LOST_MS;
    statusSeq = cclState.statusRxSeq;
    frame.linkFlags |= UART_LINK_STATUS_FLAG_MODE2_LORA_LAND_REQ;
    cclHandleStatusFrame(&frame);
    assert(cclState.statusQuietMs == CCL_STATUS_LOST_MS);
    assert(cclState.statusRxSeq == statusSeq);
    assert(cclState.core1ReportedMode2LoraLandReq == 0u);

    /* 隔离低只重锚；后续真实高即使持续前进，也不能伪造低基线。 */
    frame.sequence = 5u;
    cclHandleStatusFrame(&frame);
    crossCoreLinkGetFlightFactsSnapshot(&facts);
    assert(facts.statusValid == 1u);
    assert(facts.mode2RequestValid == 0u);
    assert(facts.beaconStateValid == 1u);
    frame.sequence = 6u;
    cclHandleStatusFrame(&frame);
    crossCoreLinkGetFlightFactsSnapshot(&facts);
    assert(facts.mode2RequestValid == 0u);

    /* 只有前进的真实低帧建立基线；它不与信标/链路事实valid耦合。 */
    frame.sequence = 7u;
    frame.linkFlags &= (uint8_t) ~UART_LINK_STATUS_FLAG_MODE2_LORA_LAND_REQ;
    cclHandleStatusFrame(&frame);
    crossCoreLinkGetFlightFactsSnapshot(&facts);
    assert(facts.mode2RequestValid == 1u);
    assert(facts.mode2RequestLevel == 0u);
    assert(facts.statusValid == 1u);

    /* 信标元组变化形成唯一新identity；wire 255->0按前进处理。 */
    cclState.statusQuietMs = 0u;
    cclState.statusWirePrimed = 1u;
    cclState.statusWireSeq = 255u;
    frame = statusFrame(0u, 3u, UART_LINK_STATUS_FLAG_BEACON_VALID);
    cclHandleStatusFrame(&frame);
    assert(cclState.statusWireSeq == 0u);
    assert(cclState.beaconStateSeq == beaconSeq + 1u);

    cclState.statusRxSeq = 0xFFFFFFFFu;
    frame.sequence = 1u;
    cclHandleStatusFrame(&frame);
    assert(cclState.statusRxSeq == 1u);

    puts("cross_core_status_freshness_test: PASS");
    return 0;
}
