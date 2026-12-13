#include "opticalFlow.h"

#include "pinMap.h"
#include "zf_driver_uart.h"

#define OPTICAL_FLOW_UART_NUM              (UART_1)
#define OPTICAL_FLOW_UART_BAUDRATE         (19200u)
#define OPTICAL_FLOW_UART_RX_TRIGGER_LEVEL (0u) /* 0 = 每收到 1 字节触发一次 RX 中断 */

#define OPTICAL_FLOW_FRAME_HEAD            (0xFEu)
#define OPTICAL_FLOW_FRAME_TAIL            (0x55u)
#define OPTICAL_FLOW_PAYLOAD_LENGTH        (0x0Au) /* 帧载荷长度字段固定值 = 10 */
#define OPTICAL_FLOW_VALID_MARKER          (0xF5u)
#define OPTICAL_FLOW_SAMPLE_PERIOD_SEC     (0.02f) /* 名义 50Hz */

/* 流式解析状态机：帧头 -> 长度 -> 10 字节载荷 -> 校验 -> 帧尾 */
#define OPTICAL_FLOW_PARSE_WAIT_HEAD       (0u)
#define OPTICAL_FLOW_PARSE_WAIT_LENGTH     (1u)
#define OPTICAL_FLOW_PARSE_PAYLOAD         (2u)
#define OPTICAL_FLOW_PARSE_CHECKSUM        (3u)
#define OPTICAL_FLOW_PARSE_TAIL            (4u)

typedef struct
{
    uint8_t state;
    uint8_t payloadIndex;
    uint8_t checksum;
    uint8_t payload[OPTICAL_FLOW_PAYLOAD_LENGTH];
} opticalFlowParserStruct;

static opticalFlowParserStruct opticalFlowParser;

/* ISR 与主循环共享：最新样本 + 发布序号声明为私有 volatile（公共 struct 不加 volatile）。 */
static volatile opticalFlowSampleStruct opticalFlowLatestSample;
static volatile uint32_t opticalFlowPublishedSequence = 0u;
static uint32_t opticalFlowConsumedSequence = 0u;

static void opticalFlowParserReset(void)
{
    opticalFlowParser.state = OPTICAL_FLOW_PARSE_WAIT_HEAD;
    opticalFlowParser.payloadIndex = 0u;
    opticalFlowParser.checksum = 0u;
}

/* 校验失败 / 帧尾错误时的重同步：若当前字节恰为帧头，直接作为下一帧头继续。 */
static void opticalFlowParserRestartFromByte(uint8_t byte)
{
    opticalFlowParser.payloadIndex = 0u;
    opticalFlowParser.checksum = 0u;
    opticalFlowParser.state = (OPTICAL_FLOW_FRAME_HEAD == byte)
                            ? OPTICAL_FLOW_PARSE_WAIT_LENGTH
                            : OPTICAL_FLOW_PARSE_WAIT_HEAD;
}

static uint16_t opticalFlowDecodeU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8u));
}

static void opticalFlowPublishSample(void)
{
    uint16_t flowXRaw = opticalFlowDecodeU16(&opticalFlowParser.payload[0]);
    uint16_t flowYRaw = opticalFlowDecodeU16(&opticalFlowParser.payload[2]);
    uint32_t nextSequence = opticalFlowPublishedSequence + 1u;

    /* 显式小端拼成 uint16 再转 int16，不用 packed struct / 指针强转 / memcpy 解释整数。 */
    opticalFlowLatestSample.flowX = (int16_t)flowXRaw;
    opticalFlowLatestSample.flowY = (int16_t)flowYRaw;
    opticalFlowLatestSample.dtUs = opticalFlowDecodeU16(&opticalFlowParser.payload[4]);
    opticalFlowLatestSample.distanceMm = opticalFlowDecodeU16(&opticalFlowParser.payload[6]);
    opticalFlowLatestSample.valid =
        (OPTICAL_FLOW_VALID_MARKER == opticalFlowParser.payload[8]) ? 1u : 0u;
    opticalFlowLatestSample.version = opticalFlowParser.payload[9];
    opticalFlowLatestSample.sequence = nextSequence;

    /* 序号最后发布：主循环据此判断整帧快照是否已完整写入。 */
    opticalFlowPublishedSequence = nextSequence;
}

static void opticalFlowParserInputByte(uint8_t byte)
{
    switch (opticalFlowParser.state)
    {
        case OPTICAL_FLOW_PARSE_WAIT_HEAD:
        {
            if (OPTICAL_FLOW_FRAME_HEAD == byte)
            {
                opticalFlowParser.state = OPTICAL_FLOW_PARSE_WAIT_LENGTH;
            }
            break;
        }

        case OPTICAL_FLOW_PARSE_WAIT_LENGTH:
        {
            if (OPTICAL_FLOW_PAYLOAD_LENGTH == byte)
            {
                opticalFlowParser.payloadIndex = 0u;
                opticalFlowParser.checksum = 0u;
                opticalFlowParser.state = OPTICAL_FLOW_PARSE_PAYLOAD;
            }
            else
            {
                opticalFlowParserRestartFromByte(byte);
            }
            break;
        }

        case OPTICAL_FLOW_PARSE_PAYLOAD:
        {
            opticalFlowParser.payload[opticalFlowParser.payloadIndex] = byte;
            opticalFlowParser.checksum ^= byte;
            opticalFlowParser.payloadIndex++;

            if (opticalFlowParser.payloadIndex >= OPTICAL_FLOW_PAYLOAD_LENGTH)
            {
                opticalFlowParser.state = OPTICAL_FLOW_PARSE_CHECKSUM;
            }
            break;
        }

        case OPTICAL_FLOW_PARSE_CHECKSUM:
        {
            if (opticalFlowParser.checksum == byte)
            {
                opticalFlowParser.state = OPTICAL_FLOW_PARSE_TAIL;
            }
            else
            {
                opticalFlowParserRestartFromByte(byte);
            }
            break;
        }

        case OPTICAL_FLOW_PARSE_TAIL:
        {
            if (OPTICAL_FLOW_FRAME_TAIL == byte)
            {
                opticalFlowPublishSample();
                opticalFlowParserReset();
            }
            else
            {
                opticalFlowParserRestartFromByte(byte);
            }
            break;
        }

        default:
        {
            opticalFlowParserRestartFromByte(byte);
            break;
        }
    }
}

uint8_t opticalFlowInit(void)
{
    opticalFlowParserReset();

    opticalFlowLatestSample.flowX = 0;
    opticalFlowLatestSample.flowY = 0;
    opticalFlowLatestSample.dtUs = 0u;
    opticalFlowLatestSample.distanceMm = 0u;
    opticalFlowLatestSample.sequence = 0u;
    opticalFlowLatestSample.valid = 0u;
    opticalFlowLatestSample.version = 0u;
    opticalFlowPublishedSequence = 0u;
    opticalFlowConsumedSequence = 0u;

    /* TX 脚仅占位（光流模块只发不收，可不接线）；RX=P04_0 收模块 TX。 */
    uart_init(
        OPTICAL_FLOW_UART_NUM,
        OPTICAL_FLOW_UART_BAUDRATE,
        OPTICAL_FLOW_UART_TX_PIN,
        OPTICAL_FLOW_UART_RX_PIN);
    uart_rx_trigger_interrupt(
        OPTICAL_FLOW_UART_NUM,
        OPTICAL_FLOW_UART_RX_TRIGGER_LEVEL);
    uart_rx_interrupt(OPTICAL_FLOW_UART_NUM, 1u);

    return 1u;
}

void opticalFlowRxIrqHandler(void)
{
    uint8_t byte;

    while (uart_query_byte(OPTICAL_FLOW_UART_NUM, &byte))
    {
        opticalFlowParserInputByte(byte);
    }
}

uint8_t opticalFlowPoll(opticalFlowSampleStruct *sample)
{
    uint8_t hasNewSample = 0u;

    if (0 == sample)
    {
        return 0u;
    }

    /* 短暂屏蔽 UART_1 RX 中断做多字段一致性快照，不关全局中断。 */
    uart_rx_interrupt(OPTICAL_FLOW_UART_NUM, 0u);
    if (opticalFlowPublishedSequence != opticalFlowConsumedSequence)
    {
        sample->flowX = opticalFlowLatestSample.flowX;
        sample->flowY = opticalFlowLatestSample.flowY;
        sample->dtUs = opticalFlowLatestSample.dtUs;
        sample->distanceMm = opticalFlowLatestSample.distanceMm;
        sample->sequence = opticalFlowLatestSample.sequence;
        sample->valid = opticalFlowLatestSample.valid;
        sample->version = opticalFlowLatestSample.version;
        opticalFlowConsumedSequence = opticalFlowPublishedSequence;
        hasNewSample = 1u;
    }
    uart_rx_interrupt(OPTICAL_FLOW_UART_NUM, 1u);

    return hasNewSample;
}
