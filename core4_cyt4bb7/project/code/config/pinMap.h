#ifndef CORE4_PIN_MAP_H
#define CORE4_PIN_MAP_H

/* Core4只登记本工程需要选择或约束的引脚；MT9V03X与IPS114使用CYT4逐飞默认引脚。
 * 业务UART5使用P02，屏幕使用SPI1，二者互不复用。
 */

/* Core1业务专线：4 Mbps，Core1 P03_1 TX -> Core4 P02_0 RX。 */
#define CORE4_CORE1_UART_NUM            (UART_5)
#define CORE4_CORE1_UART_RX_PIN         (UART5_RX_P02_0)
#define CORE4_CORE1_UART_TX_PIN         (UART5_TX_P02_1)
#define CORE4_CORE1_UART_SCB            (SCB7)

/* 共阳极 RGB 灯珠，低电平点亮。 */
#define CORE4_RGB_LED_R_PWM             (TCPWM_CH09_P05_0)
#define CORE4_RGB_LED_G_PWM             (TCPWM_CH11_P05_2)
#define CORE4_RGB_LED_B_PWM             (TCPWM_CH10_P05_1)

#endif /* CORE4_PIN_MAP_H */
