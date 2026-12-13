#include "THVD1450.h"

#include <string.h>

#include "zf_device_type.h"

#include "zf_driver_gpio.h"
#include "zf_driver_uart.h"

#define THVD1450_UART_NUM      (UART_4)
#define THVD1450_UART_TX_PIN   (UART4_TX_P14_1)
#define THVD1450_UART_RX_PIN   (UART4_RX_P14_0)

#define THVD1450_DIR_PIN             (P13_7) /* core2: RE#/DE 接 P13_7；与 core1 的驱动并发模型亦有意不同 */
#define THVD1450_RX_FRAME_QUEUE_SIZE (4u)
#define THVD1450_POLL_BYTE_BUDGET    (64u)   /* 未接 485 时 RX 悬空可能持续进噪声，前台轮询必须有上限 */
#define THVD1450_RX_BYTE_RING_SIZE   (128u)
#define THVD1450_ISR_BATCH_MAX       (16u)
#if THVD1450_UART_BAUDRATE != 1000000u
#error "Core1-Core2 RS-485 baud contract requires 1 Mbps"
#endif

static uint8_t thvd1450TxBuffer[THVD1450_FRAME_LENGTH_MAX];

static thvd1450ParserStruct thvd1450Parser;
static thvd1450FrameStruct thvd1450RxQueue[THVD1450_RX_FRAME_QUEUE_SIZE];

static volatile uint8_t thvd1450RxHead = 0u;
static volatile uint8_t thvd1450RxTail = 0u;
static volatile uint8_t thvd1450RxCount = 0u;

#if defined(CY_CORE_CM7_1)
/* UART ISR单写、前台单读。逐飞UART暂存不是ring，ISR必须立即搬走本批字节。 */
static uint8_t thvd1450RxByteRing[THVD1450_RX_BYTE_RING_SIZE];
static volatile uint8_t thvd1450RxByteHead = 0u;
static volatile uint8_t thvd1450RxByteTail = 0u;
static volatile uint32_t thvd1450RxOverflowSequence = 0u;
static volatile uint32_t thvd1450RxOverflowAcknowledged = 0u;
static uint8_t thvd1450RxDiscardState = 0u;
#endif

static uint8_t thvd1450NextIndex(uint8_t index)
{
    index++;
    if (index >= THVD1450_RX_FRAME_QUEUE_SIZE)
    {
        index = 0u;
    }

    return index;
}

#if defined(CY_CORE_CM7_1)
static uint8_t thvd1450NextByteIndex(uint8_t index)
{
    index++;
    if (index >= THVD1450_RX_BYTE_RING_SIZE)
    {
        index = 0u;
    }
    return index;
}

static void thvd1450PushByteFromIsr(uint8_t data)
{
    uint8_t next;

    if (thvd1450RxOverflowSequence != thvd1450RxOverflowAcknowledged)
    {
        return;
    }

    next = thvd1450NextByteIndex(thvd1450RxByteTail);
    if (next == thvd1450RxByteHead)
    {
        thvd1450RxOverflowSequence++;
        return;
    }

    thvd1450RxByteRing[thvd1450RxByteTail] = data;
    __DMB();
    thvd1450RxByteTail = next;
}
#endif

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
#if defined(CY_CORE_CM7_1)
    memset(thvd1450RxByteRing, 0, sizeof(thvd1450RxByteRing));
    thvd1450RxByteHead = 0u;
    thvd1450RxByteTail = 0u;
    thvd1450RxOverflowSequence = 0u;
    thvd1450RxOverflowAcknowledged = 0u;
    thvd1450RxDiscardState = 0u;
#endif

    uart_init(THVD1450_UART_NUM, THVD1450_UART_BAUDRATE, THVD1450_UART_TX_PIN, THVD1450_UART_RX_PIN);
    gpio_init(THVD1450_DIR_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);

    thvd1450SetMode(THVD1450_MODE_RECEIVE);

#if defined(CY_CORE_CM7_1)
    /* cm_7_1 通信核：uart4_isr在uart_isr_mask后立即把驱动暂存搬入本地SPSC ring，
     * 前台thvd1450Poll只消费ring并解析。控制环在cm_7_0，与本UART中断完全隔离：
     * RS-485 悬空/噪声的 RX 中断风暴只拖慢空闲的 cm_7_1，不影响 cm_7_0 的 500µs 控制 PIT。
     * ISR只做最多16字节的有界搬运，不解析协议、不发送。 */
    uart_rx_interrupt(THVD1450_UART_NUM, 1u);
#else
    /* cm_7_0 调参固件：保持 RX 中断关闭（原前台轮询范式，避免 485 悬空风暴饿死本核控制 PIT）。
     * 注：cm_7_0 生产固件用镜像实现，根本不编译本 thvd1450Init。 */
    uart_rx_interrupt(THVD1450_UART_NUM, 0u);
#endif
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

#if defined(CY_CORE_CM7_1)
    if (thvd1450RxOverflowSequence != thvd1450RxOverflowAcknowledged)
    {
        uint32_t overflowSequence;

        uart_rx_interrupt(THVD1450_UART_NUM, 0u);
        overflowSequence = thvd1450RxOverflowSequence;
        thvd1450RxByteHead = thvd1450RxByteTail;
        thvd1450ProtocolReset(&thvd1450Parser);
        thvd1450RxDiscardState = 1u;
        thvd1450RxOverflowAcknowledged = overflowSequence;
        uart_rx_interrupt(THVD1450_UART_NUM, 1u);
    }

    while ((budget > 0u) &&
           (thvd1450RxByteHead != thvd1450RxByteTail))
    {
        data = thvd1450RxByteRing[thvd1450RxByteHead];
        __DMB();
        thvd1450RxByteHead = thvd1450NextByteIndex(thvd1450RxByteHead);
        budget--;
        if (thvd1450RxDiscardState != 0u)
        {
            if (thvd1450RxDiscardState == 1u)
            {
                if (data == THVD1450_FRAME_TAIL)
                    thvd1450RxDiscardState = 2u;
            }
            else if (data == THVD1450_FRAME_HEAD)
            {
                thvd1450ProtocolReset(&thvd1450Parser);
                thvd1450HandleByte(data);
                thvd1450RxDiscardState = 0u;
            }
            continue;
        }
        thvd1450HandleByte(data);
    }
#else
    while ((budget > 0u) && uart_query_byte(THVD1450_UART_NUM, &data))
    {
        budget--;
        thvd1450HandleByte(data);
    }
#endif
}

void thvd1450RxIrqHandler(void)
{
#if defined(CY_CORE_CM7_1)
    uint8_t batch[THVD1450_ISR_BATCH_MAX];
    uint8_t count;
    uint8_t i;

    count = uart_query_buffer(THVD1450_UART_NUM, batch);
    if (count > THVD1450_ISR_BATCH_MAX)
    {
        count = THVD1450_ISR_BATCH_MAX;
    }
    for (i = 0u; i < count; i++)
    {
        thvd1450PushByteFromIsr(batch[i]);
    }
#endif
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

thvd1450StatusEnum thvd1450ReadFrame(thvd1450FrameStruct *frame)
{
    if (NULL == frame)
    {
        return THVD1450_STATUS_INVALID_PARAM;
    }

    if (0u == thvd1450RxCount)
    {
        return THVD1450_STATUS_NO_FRAME;
    }

    *frame = thvd1450RxQueue[thvd1450RxHead];
    thvd1450RxHead = thvd1450NextIndex(thvd1450RxHead);
    thvd1450RxCount--;
    return THVD1450_STATUS_OK;
}
