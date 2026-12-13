#ifndef CORET3_PIN_MAP_H
#define CORET3_PIN_MAP_H

/* coreT3 硬件映射集中头: 只放引脚/外设常量, 不放业务逻辑。 */
#define CORET3_DEBUG_UART_INDEX         (UART_0)
#define CORET3_DEBUG_UART_TX_PIN        (UART0_TX_P00_1)
#define CORET3_DEBUG_UART_RX_PIN        (UART0_RX_P00_0)

#define CORET3_MT9V03X_COF_IIC_SCL      (P17_1)
#define CORET3_MT9V03X_COF_IIC_SDA      (P17_2)
#define CORET3_MT9V03X_PCLK_PIN         (P06_5)
#define CORET3_MT9V03X_VSYNC_PIN        (P06_6)
#define CORET3_MT9V03X_DATA_PIN         (P18_0)

#define CORET3_KEY_1_PIN                (P20_3)
#define CORET3_KEY_2_PIN                (P20_2)
#define CORET3_KEY_3_PIN                (P20_1)
#define CORET3_KEY_4_PIN                (P20_0)
#define CORET3_KEY_5_PIN                (P19_4)

#endif /* CORET3_PIN_MAP_H */