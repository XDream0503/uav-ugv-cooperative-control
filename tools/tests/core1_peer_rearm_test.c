#include <assert.h>
#include <stdio.h>
#include <string.h>

#define __no_init
#include "../../core1_cyt4bb7/project/code/comm/crossCoreLink.c"

static keyEventToMenuStruct keySnapshot;
static uartLinkProtoStatusEnum inputStatus;
static uartLinkFrameStruct inputFrame;
static uartLinkFrameStruct encodedFrame;
static uint32_t encodeCount;

void coreDataWriteKeyEvent(const keyEventToMenuStruct *src)
{ keySnapshot = *src; }
void coreDataReadKeyEvent(keyEventToMenuStruct *dst)
{ *dst = keySnapshot; }
uint8_t coreDataTryReadKeyEvent(keyEventToMenuStruct *dst)
{ *dst = keySnapshot; return 1u; }
void coreDataWriteKvmIngress(const core1KvmIngressStruct *src) { (void) src; }
void coreDataReadKvmIngress(core1KvmIngressStruct *dst) { memset(dst, 0, sizeof(*dst)); }
uint8_t coreDataTryReadKvmStatus(core1KvmStatusStruct *dst)
{ (void) dst; return 0u; }
void coreDataWriteCore0Pose(const core0PoseToVisionStruct *src) { (void) src; }
void coreDataReadCore0Pose(core0PoseToVisionStruct *dst) { memset(dst, 0, sizeof(*dst)); }

void uartLinkProtoInit(uartLinkParserStruct *parser) { memset(parser, 0, sizeof(*parser)); }
uartLinkProtoStatusEnum uartLinkProtoEncode(const uartLinkFrameStruct *frame,
    uint8_t *buffer, uint8_t bufferSize)
{
    encodedFrame = *frame;
    encodeCount++;
    (void) buffer;
    (void) bufferSize;
    return UART_LINK_PROTO_STATUS_OK;
}
uartLinkProtoStatusEnum uartLinkProtoInputByte(uartLinkParserStruct *parser,
    uint8_t data, uartLinkFrameStruct *frame)
{
    (void) parser;
    (void) data;
    if (inputStatus == UART_LINK_PROTO_STATUS_FRAME_READY) *frame = inputFrame;
    return inputStatus;
}

static uartLinkFrameStruct safeStatus(uint8_t sequence)
{
    uartLinkFrameStruct frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = UART_LINK_TYPE_CORE0_STATUS;
    frame.sequence = sequence;
    frame.safetyState = CCL_CORE0_SAFETY_DISARMED;
    return frame;
}

int main(void)
{
    uartLinkFrameStruct frame = safeStatus(10u);
    paramSyncGlobalRequest request;
    paramSyncGlobalState state;
    memset(&cclState, 0, sizeof(cclState));
    memset(&keySnapshot, 0, sizeof(keySnapshot));
    keySnapshot.ready = CORE1_DATA_READY_MAGIC;
    cclState.core0StatusRearmRequired = 1u;

    cclHandleFrame(&frame);
    assert(cclState.core0StatusValid == 1u);
    assert(crossCoreLinkTakeCore0PeerRearm() == 1u);
    assert(crossCoreLinkTakeCore0PeerRearm() == 0u);

    /* 在线duplicate不能制造新的发送端zero-fence事件。 */
    cclHandleFrame(&frame);
    assert(crossCoreLinkTakeCore0PeerRearm() == 0u);

    /* 状态超时后的前进恢复也必须撤销MOTION发送priming。 */
    cclInvalidateCore0Status(1u);
    frame.sequence = 11u;
    cclHandleFrame(&frame);
    assert(crossCoreLinkTakeCore0PeerRearm() == 1u);

    /* 对端快速重启回退序号：离线安全帧重建后同样只发布一次事件。 */
    cclInvalidateCore0Status(1u);
    frame.sequence = 1u;
    cclHandleFrame(&frame);
    assert(crossCoreLinkTakeCore0PeerRearm() == 1u);
    assert(crossCoreLinkTakeCore0PeerRearm() == 0u);

    /* 参数域请求被单独缓存，不得给控制链续鲜。 */
    memset(&inputFrame, 0, sizeof(inputFrame));
    inputFrame.type = UART_LINK_TYPE_PARAM_GLOBAL_REQUEST;
    inputFrame.paramGlobalRequest.producerBootGeneration = 3u;
    inputFrame.paramGlobalRequest.sequence = 4u;
    inputFrame.paramGlobalRequest.origin = 0u;
    inputFrame.paramGlobalRequest.action = PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY;
    inputFrame.paramGlobalRequest.slot = 2u;
    inputStatus = UART_LINK_PROTO_STATUS_FRAME_READY;
    cclState.lastRxTickMs = 77u;
    cclState.linkPrimed = 0u;
    cclHandleByte(0u);
    assert(cclState.lastRxTickMs == 77u && cclState.linkPrimed == 0u);
    assert(crossCoreLinkTakeParamGlobalRequest(&request) != 0u);
    assert(request.sequence == 4u && request.slot == 2u);
    assert(crossCoreLinkTakeParamGlobalRequest(&request) == 0u);

    /* 有效协调状态按 mailbox transactionId/slot 原样进入状态帧。 */
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 5u;
    state.sequence = 6u;
    state.requestBootGeneration = 3u;
    state.requestSequence = 4u;
    state.transactionId = 0x1234u;
    state.origin = 0u;
    state.action = PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY;
    state.slot = 2u;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_REQUESTED;
    state.target = 0u;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_BUSY;
    encodeCount = 0u;
    crossCoreLinkPublishParamGlobalState(&state);
    cclSendParamGlobalState();
    assert(encodeCount == 1u);
    assert(encodedFrame.type == UART_LINK_TYPE_PARAM_GLOBAL_STATE);
    assert(encodedFrame.paramGlobalState.transactionId == state.transactionId);
    assert(encodedFrame.paramGlobalState.slot == state.slot);

    puts("core1_peer_rearm_test: PASS");
    return 0;
}
