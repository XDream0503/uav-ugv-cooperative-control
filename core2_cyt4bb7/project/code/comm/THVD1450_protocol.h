#ifndef _THVD1450_PROTOCOL_H_
#define _THVD1450_PROTOCOL_H_

#include <stdint.h>

#define THVD1450_FRAME_HEAD         (0x7Au)
#define THVD1450_UART_BAUDRATE      (1000000u)
#define THVD1450_FRAME_TAIL         (0x55u)
#define THVD1450_DATA_LENGTH_MAX    (16u)
#define THVD1450_PAYLOAD_LENGTH_MAX (THVD1450_DATA_LENGTH_MAX)
#define THVD1450_FRAME_OVERHEAD     (4u)
#define THVD1450_FRAME_LENGTH_MAX   (THVD1450_PAYLOAD_LENGTH_MAX + THVD1450_FRAME_OVERHEAD)

typedef enum
{
    THVD1450_STATUS_OK = 0u,
    THVD1450_STATUS_FRAME_READY,
    THVD1450_STATUS_NO_FRAME,
    THVD1450_STATUS_INVALID_PARAM,
    THVD1450_STATUS_LENGTH_ERROR,
    THVD1450_STATUS_CHECKSUM_ERROR,
    THVD1450_STATUS_TAIL_ERROR,
} thvd1450StatusEnum;

typedef struct
{
    uint8_t length;
    uint8_t payload[THVD1450_PAYLOAD_LENGTH_MAX];
} thvd1450FrameStruct;

typedef struct
{
    uint8_t state;
    uint8_t index;
    uint8_t expectedLength;
    uint8_t checksum;
    thvd1450FrameStruct frame;
} thvd1450ParserStruct;

void thvd1450ProtocolInit(thvd1450ParserStruct *parser);
void thvd1450ProtocolReset(thvd1450ParserStruct *parser);
uint8_t thvd1450ProtocolChecksum(const uint8_t *payload, uint8_t length);

thvd1450StatusEnum thvd1450ProtocolEncode(
    const uint8_t *payload,
    uint8_t length,
    uint8_t *frameBuffer,
    uint8_t frameBufferSize,
    uint8_t *frameLength);

thvd1450StatusEnum thvd1450ProtocolInputByte(
    thvd1450ParserStruct *parser,
    uint8_t byte,
    thvd1450FrameStruct *outFrame);

#endif // _THVD1450_PROTOCOL_H_
