#include "chassisLink.h"
#include "chassisLinkInternal.h"
#include "chassisLinkWireInternal.h"

#include <string.h>

#include "THVD1450.h"
#include "chassisParamProtocol.h"

/*
 * core1 端 RS-485 命令发送（core1→core2）。core1 作总线主，周期发 MSG_COMMAND。
 * 帧布局与 core2 chassisLink.c 解析侧逐字节对齐（SYNC）：
 *   payload[0]=0x02，[1:4]=vx，[5:8]=vy，[9:12]=wz（float32 小端），[13]=cmd 位，[14]=sysByte。
 */

#define CHASSIS_LINK_MOTION_ABS_MAX (200.0f)

static chassisParamFrame paramResponse;
static uint8_t paramResponsePending;
static uint8_t paramGlobalStateBytes[CHASSIS_PARAM_GLOBAL_STATE_BYTES];
static uint8_t paramGlobalRequestBytes[CHASSIS_PARAM_GLOBAL_REQUEST_BYTES];
static paramSyncGlobalRequest paramGlobalRequest;
static uint32_t paramGlobalStateSequence;
static uint8_t paramGlobalStateStreamSequence;
static uint8_t paramGlobalStateFragmentIndex;
static uint8_t paramGlobalStateCyclePending;
static uint8_t paramGlobalRequestStreamSequence;
static uint8_t paramGlobalRequestMask;
static uint8_t paramGlobalRequestPending;

uint8_t chassisLinkMotionValid(float vx, float vy, float wz)
{
    return (vx > -CHASSIS_LINK_MOTION_ABS_MAX && vx < CHASSIS_LINK_MOTION_ABS_MAX && vy > -CHASSIS_LINK_MOTION_ABS_MAX && vy < CHASSIS_LINK_MOTION_ABS_MAX && wz > -CHASSIS_LINK_MOTION_ABS_MAX && wz < CHASSIS_LINK_MOTION_ABS_MAX) ? 1u : 0u;
}

uint8_t chassisLinkDecodeReply(const thvd1450FrameStruct *frame,
    chassisLinkReplyStruct *decoded)
{
    uint8_t type;
    chassisLinkReplyStruct candidate;
    if ((frame == NULL) || (decoded == NULL)) return 0u;
    memset(decoded, 0, sizeof(*decoded));
    memset(&candidate, 0, sizeof(candidate));
    if (frame->length == 0u) return 0u;
    type = frame->payload[CHASSIS_LINK_TYPE_OFFSET];

    if (frame->length >= CHASSIS_LINK_LORA_BASE_LENGTH && type == CHASSIS_LINK_MSG_LORA_MOTION)
    {
        chassisLinkWireDecodeVector(frame->payload,
            &candidate.vx, &candidate.vy, &candidate.wz);
        candidate.motionValid = chassisLinkMotionValid(candidate.vx, candidate.vy, candidate.wz);
        if (candidate.motionValid == 0u) return 0u;
        if (frame->length >= CHASSIS_LINK_LORA_LENGTH)
        {
            uint8_t flags = frame->payload[CHASSIS_LINK_CONTROL_OFFSET];
            const uint8_t allowedFlags = CHASSIS_LINK_LORA_FLAG_TAKEOFF_REQ |
                                         CHASSIS_LINK_LORA_FLAG_ATTITUDE_FAULT;
            if ((flags & (uint8_t) ~allowedFlags) != 0u) return 0u;
            candidate.remoteTakeoffReq = (flags & CHASSIS_LINK_LORA_FLAG_TAKEOFF_REQ) ? 1u : 0u;
            candidate.attitudeFault =
                (flags & CHASSIS_LINK_LORA_FLAG_ATTITUDE_FAULT) ? 1u : 0u;
        }
        candidate.replyType = CHASSIS_LINK_MSG_LORA_MOTION;
        *decoded = candidate;
        return 1u;
    }
    else if (frame->length >= CHASSIS_LINK_TELEMETRY_LENGTH && type == CHASSIS_LINK_MSG_TELEMETRY)
    {
        uint8_t status = frame->payload[CHASSIS_LINK_CONTROL_OFFSET];
        chassisLinkWireDecodeVector(frame->payload,
            &candidate.vx, &candidate.vy, &candidate.wz);
        if (chassisLinkMotionValid(candidate.vx, candidate.vy, candidate.wz) == 0u) return 0u;
        if ((status & (uint8_t) ~(CHASSIS_LINK_STATUS_ENABLED |
                                  CHASSIS_LINK_STATUS_LINK_OK | CHASSIS_LINK_STATUS_ESTOP |
                                  CHASSIS_LINK_STATUS_LAUNCHED |
                                  CHASSIS_LINK_STATUS_MODE2_LORA_LAND_REQ |
                                  CHASSIS_LINK_STATUS_ATTITUDE_FAULT)) != 0u) return 0u;
        candidate.mode2LoraLandReqPresent = 1u;
        candidate.mode2LoraLandReqLevel =
            (status & CHASSIS_LINK_STATUS_MODE2_LORA_LAND_REQ) ? 1u : 0u;
        candidate.attitudeFault =
            (status & CHASSIS_LINK_STATUS_ATTITUDE_FAULT) ? 1u : 0u;
        candidate.replyType = CHASSIS_LINK_MSG_TELEMETRY;
        candidate.status = status;
        *decoded = candidate;
        return 1u;
    }
    return 0u;
}

void chassisLinkInit(void)
{
    thvd1450Init();
    paramResponsePending = 0u;
    memset(paramGlobalStateBytes, 0, sizeof(paramGlobalStateBytes));
    memset(paramGlobalRequestBytes, 0, sizeof(paramGlobalRequestBytes));
    memset(&paramGlobalRequest, 0, sizeof(paramGlobalRequest));
    paramGlobalStateSequence = 0u;
    paramGlobalStateStreamSequence = 0u;
    paramGlobalStateFragmentIndex = 0u;
    paramGlobalStateCyclePending = 0u;
    paramGlobalRequestStreamSequence = 0u;
    paramGlobalRequestMask = 0u;
    paramGlobalRequestPending = 0u;
}

uint8_t chassisLinkPollReply(chassisLinkReplyStruct *out)
{
    thvd1450FrameStruct frame;
    if (out == NULL) return 0u;
    thvd1450Poll();
    while (thvd1450ReadFrame(&frame) == THVD1450_STATUS_OK)
    {
        chassisParamFrame decodedParam;
        chassisParamGlobalFragment globalFragment;
        if (chassisParamDecode(frame.payload, frame.length,
                CHASSIS_LINK_MSG_PARAM_RESPONSE, &decodedParam) != 0u)
        {
            paramResponse = decodedParam;
            paramResponsePending = 1u;
            continue;
        }
        if (chassisParamGlobalFragmentDecode(frame.payload, frame.length,
                CHASSIS_LINK_MSG_PARAM_GLOBAL_REQUEST,
                &globalFragment) != 0u)
        {
            uint8_t expectedCount = (uint8_t)
                ((CHASSIS_PARAM_GLOBAL_REQUEST_BYTES +
                  CHASSIS_PARAM_GLOBAL_DATA_BYTES - 1u) /
                 CHASSIS_PARAM_GLOBAL_DATA_BYTES);
            uint8_t offset = (uint8_t) (globalFragment.fragmentIndex *
                CHASSIS_PARAM_GLOBAL_DATA_BYTES);
            if ((globalFragment.fragmentCount != expectedCount) ||
                ((uint16_t) offset + globalFragment.length >
                    CHASSIS_PARAM_GLOBAL_REQUEST_BYTES))
            {
                paramGlobalRequestMask = 0u;
                continue;
            }
            if (globalFragment.streamSequence !=
                paramGlobalRequestStreamSequence)
            {
                paramGlobalRequestStreamSequence =
                    globalFragment.streamSequence;
                paramGlobalRequestMask = 0u;
            }
            memcpy(&paramGlobalRequestBytes[offset], globalFragment.data,
                globalFragment.length);
            paramGlobalRequestMask |= (uint8_t)
                (1u << globalFragment.fragmentIndex);
            if (paramGlobalRequestMask ==
                (uint8_t) ((1u << expectedCount) - 1u))
            {
                if (paramSyncGlobalDecodeRequest(paramGlobalRequestBytes,
                        &paramGlobalRequest) != 0u)
                    paramGlobalRequestPending = 1u;
                paramGlobalRequestMask = 0u;
            }
            continue;
        }
        if (chassisLinkDecodeReply(&frame, out) != 0u) return 1u;
    }
    return 0u;
}

uint8_t chassisLinkSendParamGlobalState(const paramSyncGlobalState *state)
{
    chassisParamGlobalFragment fragment;
    uint8_t payload[CHASSIS_PARAM_GLOBAL_FRAME_BYTES];
    uint8_t count = (uint8_t) ((CHASSIS_PARAM_GLOBAL_STATE_BYTES +
        CHASSIS_PARAM_GLOBAL_DATA_BYTES - 1u) /
        CHASSIS_PARAM_GLOBAL_DATA_BYTES);
    uint8_t offset;
    uint8_t remaining;
    if ((state == 0) || (paramSyncGlobalStateIsValid(state) == 0u)) return 0u;
    if (state->sequence != paramGlobalStateSequence)
    {
        paramSyncGlobalEncodeState(state, paramGlobalStateBytes);
        paramGlobalStateSequence = state->sequence;
        paramGlobalStateFragmentIndex = 0u;
        paramGlobalStateStreamSequence++;
        if (paramGlobalStateStreamSequence == 0u)
            paramGlobalStateStreamSequence = 1u;
        paramGlobalStateCyclePending = 1u;
    }
    if (paramGlobalStateCyclePending == 0u) return 0u;
    memset(&fragment, 0, sizeof(fragment));
    fragment.streamSequence = paramGlobalStateStreamSequence;
    fragment.fragmentIndex = paramGlobalStateFragmentIndex;
    fragment.fragmentCount = count;
    offset = (uint8_t) (fragment.fragmentIndex * CHASSIS_PARAM_GLOBAL_DATA_BYTES);
    remaining = (uint8_t) (CHASSIS_PARAM_GLOBAL_STATE_BYTES - offset);
    fragment.length = (remaining > CHASSIS_PARAM_GLOBAL_DATA_BYTES) ?
        CHASSIS_PARAM_GLOBAL_DATA_BYTES : remaining;
    memcpy(fragment.data, &paramGlobalStateBytes[offset], fragment.length);
    if ((chassisParamGlobalFragmentEncode(
             CHASSIS_LINK_MSG_PARAM_GLOBAL_STATE, &fragment, payload) == 0u) ||
        (thvd1450SendBytes(payload, sizeof(payload)) != THVD1450_STATUS_OK))
        return 0u;
    paramGlobalStateFragmentIndex++;
    if (paramGlobalStateFragmentIndex >= count)
    {
        paramGlobalStateFragmentIndex = 0u;
        paramGlobalStateCyclePending = 0u;
    }
    return 1u;
}

uint8_t chassisLinkTryReadParamGlobalRequest(paramSyncGlobalRequest *request)
{
    if ((request == 0) || (paramGlobalRequestPending == 0u)) return 0u;
    if (paramSyncGlobalRequestIsValid(&paramGlobalRequest) == 0u)
    {
        paramGlobalRequestPending = 0u;
        return 0u;
    }
    *request = paramGlobalRequest;
    paramGlobalRequestPending = 0u;
    return 1u;
}

uint8_t chassisLinkSendParamRequest(const chassisParamFrame *request)
{
    uint8_t payload[CHASSIS_PARAM_FRAME_BYTES];
    if (chassisParamEncode(CHASSIS_LINK_MSG_PARAM_REQUEST, request, payload) == 0u)
        return 0u;
    return (thvd1450SendBytes(payload, CHASSIS_PARAM_FRAME_BYTES) ==
               THVD1450_STATUS_OK)
               ? 1u
               : 0u;
}

uint8_t chassisLinkTryReadParamResponse(chassisParamFrame *response)
{
    if ((response == 0) || (paramResponsePending == 0u)) return 0u;
    *response = paramResponse;
    paramResponsePending = 0u;
    return 1u;
}

void chassisLinkSendCommand(float vx, float vy, float wz, uint8_t cmd, uint8_t sysByte)
{
    uint8_t payload[CHASSIS_LINK_COMMAND_LENGTH];
    chassisLinkWireEncodeVector(payload, CHASSIS_LINK_MSG_COMMAND, vx, vy, wz);
    payload[CHASSIS_LINK_CONTROL_OFFSET] = cmd;
    payload[CHASSIS_LINK_SYSBYTE_OFFSET] = sysByte; /* bit0 控制源(0=485/1=LoRa) + bit1-3 蜂鸣模式码 */
    /* thvd1450SendBytes 内部封帧(7A|len|payload|xor|55) + 半双工 DE 自管理，阻塞至发完切回收。 */
    (void) thvd1450SendBytes(payload, CHASSIS_LINK_COMMAND_LENGTH);
}
