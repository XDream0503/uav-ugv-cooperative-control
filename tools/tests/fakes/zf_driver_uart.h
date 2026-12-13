#ifndef _CROSS_CORE_STATUS_TEST_ZF_DRIVER_UART_H_
#define _CROSS_CORE_STATUS_TEST_ZF_DRIVER_UART_H_

#include <stdint.h>

#define UART_2 (2)
#define UART_5 (5)
#define UART_6 (6)

static inline void uart_init(int uart, uint32_t baud, int tx, int rx)
{ (void) uart; (void) baud; (void) tx; (void) rx; }
static inline void uart_rx_interrupt(int uart, uint8_t enable)
{ (void) uart; (void) enable; }
#if defined(ZF_DRIVER_UART_EXTERNAL_IO)
uint8_t uart_query_byte(int uart, uint8_t *data);
uint8_t uart_query_buffer(int uart, uint8_t *data);
void uart_write_buffer(int uart, const uint8_t *data, uint32_t size);
#else
static inline uint8_t uart_query_byte(int uart, uint8_t *data)
{ (void) uart; (void) data; return 0u; }
static inline uint8_t uart_query_buffer(int uart, uint8_t *data)
{ (void) uart; (void) data; return 0u; }
static inline void uart_write_buffer(int uart, const uint8_t *data, uint32_t size)
{ (void) uart; (void) data; (void) size; }
#endif

#endif
