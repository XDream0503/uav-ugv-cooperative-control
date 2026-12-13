#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CY_CORE_CM7_1 (1)
#define __DMB() ((void)0)

#define _zf_device_type_h_
#define _zf_driver_gpio_h_
#define _zf_driver_uart_h_

typedef uint8_t uint8;
typedef uint32_t uint32;
typedef int uart_index_enum;
typedef int uart_tx_pin_enum;
typedef int uart_rx_pin_enum;
typedef int gpio_pin_enum;
typedef int gpio_dir_enum;
typedef int gpio_mode_enum;

#define UART_4          (4)
#define UART4_TX_P14_1  (141)
#define UART4_RX_P14_0  (140)
#define P13_7           (137)
#define GPO             (1)
#define GPIO_LOW        (0)
#define GPO_PUSH_PULL   (0)

static uint8_t driverRxBatch[16];
static uint8_t driverRxCount;

static void uart_init(uart_index_enum uartn, uint32 baud, uart_tx_pin_enum txPin, uart_rx_pin_enum rxPin)
{
    (void)uartn;
    (void)baud;
    (void)txPin;
    (void)rxPin;
}

static void uart_rx_interrupt(uart_index_enum uartn, uint32 status)
{
    (void)uartn;
    (void)status;
}

static uint8 uart_query_buffer(uart_index_enum uartn, uint8 *data)
{
    uint8 count = driverRxCount;

    (void)uartn;
    memcpy(data, driverRxBatch, count);
    driverRxCount = 0u;
    return count;
}

static void uart_write_buffer(uart_index_enum uartn, const uint8 *data, uint32 length)
{
    (void)uartn;
    (void)data;
    (void)length;
}

static void gpio_init(gpio_pin_enum pin, gpio_dir_enum direction, uint8 level, gpio_mode_enum mode)
{
    (void)pin;
    (void)direction;
    (void)level;
    (void)mode;
}

static void gpio_high(gpio_pin_enum pin)
{
    (void)pin;
}

static void gpio_low(gpio_pin_enum pin)
{
    (void)pin;
}

#include "../../core2_cyt4bb7/project/code/comm/THVD1450_protocol.c"
#include "../../core2_cyt4bb7/project/code/comm/THVD1450.c"

static int failures;

#define CHECK(condition, message)                                  \
    do                                                             \
    {                                                              \
        if (!(condition))                                          \
        {                                                          \
            fprintf(stderr, "FAIL: %s\n", (message));             \
            failures++;                                            \
        }                                                          \
    } while (0)

static void injectBatch(const uint8_t *data, uint8_t length)
{
    CHECK(length <= sizeof(driverRxBatch), "mock batch exceeds driver capacity");
    memcpy(driverRxBatch, data, length);
    driverRxCount = length;
    thvd1450RxIrqHandler();
    CHECK(0u == driverRxCount, "ISR did not drain driver batch");
}

static uint8_t encodeFrame(const uint8_t *payload, uint8_t payloadLength, uint8_t *frame)
{
    uint8_t frameLength = 0u;

    CHECK(THVD1450_STATUS_OK == thvd1450ProtocolEncode(
              payload,
              payloadLength,
              frame,
              THVD1450_FRAME_LENGTH_MAX,
              &frameLength),
          "frame encode failed");
    return frameLength;
}

static void expectFrame(const uint8_t *payload, uint8_t payloadLength)
{
    thvd1450FrameStruct frame;

    CHECK(THVD1450_STATUS_OK == thvd1450ReadFrame(&frame), "expected decoded frame");
    CHECK(payloadLength == frame.length, "decoded payload length mismatch");
    CHECK(0 == memcmp(payload, frame.payload, payloadLength), "decoded payload mismatch");
    CHECK(THVD1450_STATUS_NO_FRAME == thvd1450ReadFrame(&frame), "unexpected extra frame");
}

static void testPerByteIsrWithoutForegroundPoll(void)
{
    static const uint8_t payload[] = {0x42u, 0x10u, 0x7Au, 0x55u, 0xA5u, 0x5Au};
    uint8_t frame[THVD1450_FRAME_LENGTH_MAX];
    uint8_t frameLength;
    uint8_t i;

    thvd1450Init();
    frameLength = encodeFrame(payload, (uint8_t)sizeof(payload), frame);
    for (i = 0u; i < frameLength; i++)
    {
        injectBatch(&frame[i], 1u);
    }

    thvd1450Poll();
    expectFrame(payload, (uint8_t)sizeof(payload));
}

static void testBatchedIsrDrain(void)
{
    static const uint8_t payload[] = {
        0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u,
        0x08u, 0x09u, 0x0Au, 0x0Bu, 0x0Cu, 0x0Du, 0x0Eu, 0x0Fu,
    };
    uint8_t frame[THVD1450_FRAME_LENGTH_MAX];
    uint8_t frameLength;

    thvd1450Init();
    frameLength = encodeFrame(payload, (uint8_t)sizeof(payload), frame);
    injectBatch(frame, 16u);
    injectBatch(&frame[16], (uint8_t)(frameLength - 16u));

    thvd1450Poll();
    expectFrame(payload, (uint8_t)sizeof(payload));
}

static void testOverflowDropsPrefixAndRecovers(void)
{
    static const uint8_t payload[] = {0x31u, 0x32u, 0x33u, 0x34u};
    thvd1450FrameStruct unexpected;
    uint8_t noise[16];
    uint8_t frame[THVD1450_FRAME_LENGTH_MAX];
    uint8_t frameLength;
    uint8_t i;

    thvd1450Init();
    frameLength = encodeFrame(payload, (uint8_t)sizeof(payload), frame);

    /* 先让parser持有半帧，再制造ring溢出；溢出确认必须同时清掉半帧状态。 */
    injectBatch(frame, 3u);
    thvd1450Poll();

    memset(noise, 0x11, sizeof(noise));
    for (i = 0u; i < 9u; i++)
    {
        injectBatch(noise, (uint8_t)sizeof(noise));
    }

    thvd1450Poll();
    CHECK(THVD1450_STATUS_NO_FRAME == thvd1450ReadFrame(&unexpected),
          "overflowed prefix produced a frame");

    /* 只续传缺口后的原帧后缀，不得与溢出前半帧拼成合法帧。 */
    injectBatch(&frame[3], (uint8_t)(frameLength - 3u));
    thvd1450Poll();
    CHECK(THVD1450_STATUS_NO_FRAME == thvd1450ReadFrame(&unexpected),
          "frame was decoded across an overflow gap");

    injectBatch(frame, frameLength);
    thvd1450Poll();
    expectFrame(payload, (uint8_t)sizeof(payload));
}

int main(void)
{
    testPerByteIsrWithoutForegroundPoll();
    testBatchedIsrDrain();
    testOverflowDropsPrefixAndRecovers();

    if (0 != failures)
    {
        fprintf(stderr, "Core2 THVD1450 RX ring tests failed: %d\n", failures);
        return 1;
    }

    puts("Core2 THVD1450 RX ring tests passed");
    return 0;
}
