#include "THVD1450_protocol.h"

#include <string.h>

#define THVD1450_PARSE_WAIT_HEAD     (0u)
#define THVD1450_PARSE_WAIT_LENGTH   (1u)
#define THVD1450_PARSE_WAIT_PAYLOAD  (2u)
#define THVD1450_PARSE_WAIT_CHECKSUM (3u)
#define THVD1450_PARSE_WAIT_TAIL     (4u)

static void thvd1450ProtocolRestartFromHead(thvd1450ParserStruct *parser)
{
    thvd1450ProtocolReset(parser);
    parser->state = THVD1450_PARSE_WAIT_LENGTH;
}

void thvd1450ProtocolInit(thvd1450ParserStruct *parser)
{
    thvd1450ProtocolReset(parser);
}

void thvd1450ProtocolReset(thvd1450ParserStruct *parser)
{
    if (NULL == parser)
    {
        return;
    }

    memset(parser, 0, sizeof(*parser));
    parser->state = THVD1450_PARSE_WAIT_HEAD;
}

uint8_t thvd1450ProtocolChecksum(const uint8_t *payload, uint8_t length)
{
    uint8_t checksum = length;
    uint8_t i;

    for (i = 0u; i < length; i++)
    {
        checksum ^= payload[i];
    }

    return checksum;
}

thvd1450StatusEnum thvd1450ProtocolEncode(
    const uint8_t *payload,
    uint8_t length,
    uint8_t *frameBuffer,
    uint8_t frameBufferSize,
    uint8_t *frameLength)
{
    if ((NULL == frameBuffer) || (NULL == frameLength) || ((0u != length) && (NULL == payload)))
    {
        return THVD1450_STATUS_INVALID_PARAM;
    }

    if (length > THVD1450_PAYLOAD_LENGTH_MAX)
    {
        return THVD1450_STATUS_LENGTH_ERROR;
    }

    if (frameBufferSize < (uint8_t)(length + THVD1450_FRAME_OVERHEAD))
    {
        return THVD1450_STATUS_LENGTH_ERROR;
    }

    frameBuffer[0] = THVD1450_FRAME_HEAD;
    frameBuffer[1] = length;

    if (0u != length)
    {
        memcpy(&frameBuffer[2], payload, length);
    }

    frameBuffer[2u + length] = thvd1450ProtocolChecksum(payload, length);
    frameBuffer[3u + length] = THVD1450_FRAME_TAIL;
    *frameLength = (uint8_t)(length + THVD1450_FRAME_OVERHEAD);

    return THVD1450_STATUS_OK;
}

thvd1450StatusEnum thvd1450ProtocolInputByte(
    thvd1450ParserStruct *parser,
    uint8_t byte,
    thvd1450FrameStruct *outFrame)
{
    if (NULL == parser)
    {
        return THVD1450_STATUS_INVALID_PARAM;
    }

    switch (parser->state)
    {
        case THVD1450_PARSE_WAIT_HEAD:
        {
            if (THVD1450_FRAME_HEAD == byte)
            {
                parser->state = THVD1450_PARSE_WAIT_LENGTH;
            }
            return THVD1450_STATUS_NO_FRAME;
        }

        case THVD1450_PARSE_WAIT_LENGTH:
        {
            if (byte > THVD1450_PAYLOAD_LENGTH_MAX)
            {
                thvd1450ProtocolReset(parser);
                return THVD1450_STATUS_LENGTH_ERROR;
            }

            parser->expectedLength = byte;
            parser->frame.length = byte;
            parser->checksum = byte;
            parser->index = 0u;
            parser->state = (0u == byte) ? THVD1450_PARSE_WAIT_CHECKSUM : THVD1450_PARSE_WAIT_PAYLOAD;
            return THVD1450_STATUS_NO_FRAME;
        }

        case THVD1450_PARSE_WAIT_PAYLOAD:
        {
            parser->frame.payload[parser->index] = byte;
            parser->checksum ^= byte;
            parser->index++;

            if (parser->index >= parser->expectedLength)
            {
                parser->state = THVD1450_PARSE_WAIT_CHECKSUM;
            }
            return THVD1450_STATUS_NO_FRAME;
        }

        case THVD1450_PARSE_WAIT_CHECKSUM:
        {
            if (byte != parser->checksum)
            {
                if (THVD1450_FRAME_HEAD == byte)
                {
                    thvd1450ProtocolRestartFromHead(parser);
                }
                else
                {
                    thvd1450ProtocolReset(parser);
                }
                return THVD1450_STATUS_CHECKSUM_ERROR;
            }

            parser->state = THVD1450_PARSE_WAIT_TAIL;
            return THVD1450_STATUS_NO_FRAME;
        }

        case THVD1450_PARSE_WAIT_TAIL:
        {
            if (THVD1450_FRAME_TAIL == byte)
            {
                if (NULL != outFrame)
                {
                    *outFrame = parser->frame;
                }
                thvd1450ProtocolReset(parser);
                return THVD1450_STATUS_FRAME_READY;
            }

            if (THVD1450_FRAME_HEAD == byte)
            {
                thvd1450ProtocolRestartFromHead(parser);
            }
            else
            {
                thvd1450ProtocolReset(parser);
            }
            return THVD1450_STATUS_TAIL_ERROR;
        }

        default:
        {
            thvd1450ProtocolReset(parser);
            break;
        }
    }

    return THVD1450_STATUS_NO_FRAME;
}
