#include "THVD1450.h"

#include <string.h>

#include "zf_device_type.h"

#include "zf_driver_gpio.h"
#include "zf_driver_uart.h"

#include "pinMap.h" /* RS-485 UART 编号/引脚/方向脚单一真相源 */

#define THVD1450_UART_NUM      (RS485_UART_NUM)
#define THVD1450_UART_TX_PIN   (RS485_UART_TX_PIN)
#define THVD1450_UART_RX_PIN   (RS485_UART_RX_PIN)

#define THVD1450_DIR_PIN             (RS485_DIR_PIN)
#define THVD1450_RX_FRAME_QUEUE_SIZE (4u)
/* 单次 Poll 排空字节预算: RS-485 未接/悬空/噪声时 RX FIFO 可能持续有字节, 无界 while drain
 * 会拖住前台(饿死 10ms RS-485 命令节拍 / 200ms 核间心跳)。限 64 字节/轮, 余下留下一轮。
 * 帧队列满仍由 thvd1450PushFrame 丢最旧策略兜底。 */
#define THVD1450_POLL_BYTE_BUDGET    (64u)
#if THVD1450_UART_BAUDRATE != 1000000u
#error "Core1-Core2 RS-485 baud contract requires 1 Mbps"
#endif

static uint8_t thvd1450TxBuffer[THVD1450_FRAME_LENGTH_MAX];

static thvd1450ParserStruct thvd1450Parser;
static thvd1450FrameStruct thvd1450RxQueue[THVD1450_RX_FRAME_QUEUE_SIZE];

static volatile uint8_t thvd1450RxHead = 0u;
static volatile uint8_t thvd1450RxTail = 0u;
static volatile uint8_t thvd1450RxCount = 0u;

static uint8_t thvd1450NextIndex(uint8_t index)
{
    index++;
    if (index >= THVD1450_RX_FRAME_QUEUE_SIZE)
    {
        index = 0u;
    }

    return index;
}

static void thvd1450PushFrame(const thvd1450FrameStruct *frame)
{
    if (NULL == frame)
    {
        return;
    }

    if (thvd1450RxCount >= THVD1450_RX_FRAME_QUEUE_SIZE)
    {
        thvd1450RxHead = thvd1450NextIndex(thvd1450RxHead);
        thvd1450RxCount--;
    }

    thvd1450RxQueue[thvd1450RxTail] = *frame;
    thvd1450RxTail = thvd1450NextIndex(thvd1450RxTail);
    thvd1450RxCount++;
}

static void thvd1450HandleByte(uint8_t data)
{
    thvd1450FrameStruct rxFrame;
    thvd1450StatusEnum status;

    status = thvd1450ProtocolInputByte(&thvd1450Parser, data, &rxFrame);
    if (THVD1450_STATUS_FRAME_READY == status)
    {
        thvd1450PushFrame(&rxFrame);
    }
}

void thvd1450Init(void)
{
    thvd1450ProtocolInit(&thvd1450Parser);
    memset(thvd1450RxQueue, 0, sizeof(thvd1450RxQueue));
    thvd1450RxHead = 0u;
    thvd1450RxTail = 0u;
    thvd1450RxCount = 0u;

    uart_init(THVD1450_UART_NUM, THVD1450_UART_BAUDRATE, THVD1450_UART_TX_PIN, THVD1450_UART_RX_PIN);
    gpio_init(THVD1450_DIR_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);

    thvd1450SetMode(THVD1450_MODE_RECEIVE);

    set_wireless_type(RECEIVER_UART, thvd1450RxIrqHandler);
    uart_rx_interrupt(THVD1450_UART_NUM, 1u);
}

void thvd1450SetMode(thvd1450ModeEnum mode)
{
    if (THVD1450_MODE_TRANSMIT == mode)
    {
        gpio_high(THVD1450_DIR_PIN);
    }
    else
    {
        gpio_low(THVD1450_DIR_PIN);
    }
}

void thvd1450Poll(void)
{
    uint8_t data;
    uint8_t budget = THVD1450_POLL_BYTE_BUDGET;

    uart_rx_interrupt(THVD1450_UART_NUM, 0u);
    /* 限预算排空: 达 THVD1450_POLL_BYTE_BUDGET 即退出本轮, 剩余字节留下一轮 Poll 处理。 */
    while (budget > 0u && uart_query_byte(THVD1450_UART_NUM, &data))
    {
        thvd1450HandleByte(data);
        budget--;
    }
    uart_rx_interrupt(THVD1450_UART_NUM, 1u);
}

thvd1450StatusEnum thvd1450SendBytes(const uint8_t *payload, uint8_t length)
{
    uint8_t frameLength = 0u;
    thvd1450StatusEnum status;

    status = thvd1450ProtocolEncode(
        payload,
        length,
        thvd1450TxBuffer,
        (uint8_t)sizeof(thvd1450TxBuffer),
        &frameLength);
    if (THVD1450_STATUS_OK != status)
    {
        return status;
    }

    thvd1450SetMode(THVD1450_MODE_TRANSMIT);
    uart_write_buffer(THVD1450_UART_NUM, thvd1450TxBuffer, frameLength);
    thvd1450SetMode(THVD1450_MODE_RECEIVE);

    return THVD1450_STATUS_OK;
}

void thvd1450RxIrqHandler(void)
{
    uint8_t data;

    if (uart_query_byte(THVD1450_UART_NUM, &data))
    {
        thvd1450HandleByte(data);
    }
}

thvd1450StatusEnum thvd1450ReadFrame(thvd1450FrameStruct *frame)
{
    if (NULL == frame)
    {
        return THVD1450_STATUS_INVALID_PARAM;
    }

    uart_rx_interrupt(THVD1450_UART_NUM, 0u);
    if (0u == thvd1450RxCount)
    {
        uart_rx_interrupt(THVD1450_UART_NUM, 1u);
        return THVD1450_STATUS_NO_FRAME;
    }

    *frame = thvd1450RxQueue[thvd1450RxHead];
    thvd1450RxHead = thvd1450NextIndex(thvd1450RxHead);
    thvd1450RxCount--;
    uart_rx_interrupt(THVD1450_UART_NUM, 1u);
    return THVD1450_STATUS_OK;
}
