#ifndef PARAM_SYNC_GATEWAY_H
#define PARAM_SYNC_GATEWAY_H

#include <stdint.h>

#include "paramSyncGlobal.h"

#define PARAM_SYNC_GATEWAY_RING_BYTES  (2048u)
#define PARAM_SYNC_GATEWAY_PAYLOAD_MAX (448u)
#define PARAM_SYNC_GATEWAY_WIRE_MAX    (512u)
#define PARAM_SYNC_GATEWAY_MAJOR       (2u)
#define PARAM_SYNC_GATEWAY_MINOR       (0u)

typedef enum
{
    PARAM_GATEWAY_MSG_HELLO = 1u,
    PARAM_GATEWAY_MSG_HELLO_ACK = 2u,
    PARAM_GATEWAY_MSG_ENUM_TARGETS = 3u,
    PARAM_GATEWAY_MSG_TARGETS = 4u,
    PARAM_GATEWAY_MSG_READ_META = 5u,
    PARAM_GATEWAY_MSG_META = 6u,
    PARAM_GATEWAY_MSG_READ_CHUNK = 7u,
    PARAM_GATEWAY_MSG_CHUNK = 8u,
    PARAM_GATEWAY_MSG_ERROR = 16u,
    PARAM_GATEWAY_MSG_READ_RUNTIME_META = 17u,
    PARAM_GATEWAY_MSG_RUNTIME_META = 18u,
    PARAM_GATEWAY_MSG_READ_RUNTIME_CHUNK = 19u,
    PARAM_GATEWAY_MSG_RUNTIME_CHUNK = 20u
} paramSyncGatewayMessageType;

typedef struct
{
    uint32_t session;
    uint32_t sequence;
    uint32_t flags;
    uint16_t payloadLength;
    uint8_t messageType;
    uint8_t target;
    uint8_t payload[PARAM_SYNC_GATEWAY_PAYLOAD_MAX];
} paramSyncGatewayFrame;

void paramSyncGatewayInit(void);
void paramSyncGatewayRxIrqHandler(void);
void paramSyncGatewayPoll(uint32_t nowMs);
void paramSyncGatewayServiceExternal(uint32_t nowMs, uint8_t rs485Allowed);
/* Core2 参数请求发出后的半双工应答保护窗。窗内控制命令必须等待；
 * 超窗后控制优先，可抢占参数重试。 */
#define PARAM_SYNC_GATEWAY_RS485_REPLY_GUARD_MS (4u)
uint8_t paramSyncGatewayCore2ReplyTurnaroundActive(uint32_t nowMs);
uint8_t paramSyncGatewayIsSessionActive(void);
uint32_t paramSyncGatewayCrc32(const uint8_t *data, uint16_t length);
uint16_t paramSyncGatewayEncode(const paramSyncGatewayFrame *frame,
    uint8_t *output, uint16_t capacity);
uint8_t paramSyncGatewayDecode(const uint8_t *encoded, uint16_t length,
    paramSyncGatewayFrame *frame);
uint8_t paramSyncGatewayPlatformTargetMask(void);
void paramSyncGatewayPlatformPoll(uint32_t nowMs);
uint8_t paramSyncGatewayPlatformTakeObserverRequest(uint8_t origin,
    paramSyncGlobalRequest *request);
uint8_t paramSyncGatewayGlobalReady(void);
uint8_t paramSyncGatewayGetGlobalState(paramSyncGlobalState *state);

#endif
