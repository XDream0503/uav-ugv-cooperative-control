#ifndef _CONFIG_SERIAL_DEBUG_H_
#define _CONFIG_SERIAL_DEBUG_H_

/* 逐飞底层断言/异常文本串口配置。UART0业务字节流仅承载参数网关。 */

/* 默认 debug UART: 若改串口且保留中断接收, 需同步更换 zf_common_debug 的中断 handler。 */
#define SERIAL_DEBUG_UART_INDEX         (UART_0)
#define SERIAL_DEBUG_UART_BAUDRATE      (1000000)
#define SERIAL_DEBUG_UART_TX_PIN        (UART0_TX_P00_1)
#define SERIAL_DEBUG_UART_RX_PIN        (UART0_RX_P00_0)
#define SERIAL_DEBUG_UART_USE_INTERRUPT (1)

/* 数值可比较的编译期保护；UART枚举不在预处理期比较。 */
#if (SERIAL_DEBUG_UART_BAUDRATE < 1)
#error "SERIAL_DEBUG_UART_BAUDRATE must be > 0"
#endif

#endif /* _CONFIG_SERIAL_DEBUG_H_ */
