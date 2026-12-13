#ifndef _PIN_MAP_H_
#define _PIN_MAP_H_

/*
 * core0 全工程自定义引脚集中管理（纯编译期 #define，零依赖）。
 *   右值为逆飞 GPIO/外设复用枚举（TCPWM/SPI/UART 通道名或裸 Pxx_y），
 *   仅在各消费 .c 的预处理期展开；本头不 include 任何驱动头，
 *   token 的实际定义由消费方自带的 zf_driver_* 头提供。
 */

/* ============================================================
 * 电机 ESC PWM（cm_7_0）
 *   实际物理方位映射：P5.0/P5.1/P5.2/P5.3 = BL/BR/FL/FR
 * ============================================================ */
#define ESC_CH_PHYSICAL_BL TCPWM_CH09_P05_0
#define ESC_CH_PHYSICAL_BR TCPWM_CH10_P05_1
#define ESC_CH_PHYSICAL_FL TCPWM_CH11_P05_2
#define ESC_CH_PHYSICAL_FR TCPWM_CH12_P05_3

/* ============================================================
 * UPixels 光流串口（cm_7_0，UART_1，19200 8N1，50Hz）
 *   光流模块 TX 接 MCU RX = P04_0；MCU TX = P04_1 仅占位可不接。
 * ============================================================ */
#define OPTICAL_FLOW_UART_TX_PIN (UART1_TX_P04_1)
#define OPTICAL_FLOW_UART_RX_PIN (UART1_RX_P04_0)

/* ============================================================
 * 核间链路串口（cm_7_0，UART_2，P10 ↔ core1 P04/UART_1，4 Mbps）
 *   单线双向(group0): core0 发按键事件/心跳, 收 core1 心跳/状态。
 *   远程菜单系统用(core0 按键透传给 core1)。group1(P14) 不用于核间。
 * ============================================================ */
#define CROSS_CORE_UART_TX_PIN (UART2_TX_P10_1)
#define CROSS_CORE_UART_RX_PIN (UART2_RX_P10_0)

/* ============================================================
 * ToF 硬件 SPI 总线（cm_7_0，VL53L8CX，SPI_3）
 *   仅 ALT_TOF_L8CX_COMM_SELECT == HARD_SPI 时由 tofBus.c 引用
 * ============================================================ */
#define TOF_SPI_SCK_PIN  (SPI3_CLK_P03_2)
#define TOF_SPI_MOSI_PIN (SPI3_MOSI_P03_1)
#define TOF_SPI_MISO_PIN (SPI3_MISO_P03_0)
#define TOF_SPI_NCS_PIN  (P03_3)

/* ============================================================
 * ToF 软件 IIC 总线（cm_7_0，位翻）
 *   硬件 SPI 未选中时由 tofBus.c 引用
 * ============================================================ */
#define TOF_IIC_SDA_PIN (P19_0)
#define TOF_IIC_SCL_PIN (P19_1)

/* ============================================================
 * VL53L1X 控制脚（数据就绪 INT / 复位 XSHUT）
 * VL53L8CX 控制脚（数据就绪 INT / 复位 XSHUT）
 *   IAR 工程会同时编译两个驱动源，但上层由 ALT_TOF_SENSOR_SELECT 在 init 时
 *   只绑定一种运行路径。INT/SHUT 共用同一物理引脚（P07_2/P07_3），保留独立
 *   命名防误用——勿合并为单一宏。
 * ============================================================ */
#define VL53L1X_IIC_INT_PIN  (P07_2)
#define VL53L1X_IIC_SHUT_PIN (P07_3)
#define VL53LMZ_INT_PIN      (P07_2)
#define VL53LMZ_SHUT_PIN     (P07_3)

/* ============================================================
 * 菜单按键（cm_7_1，5 路 GPI 上拉）
 * ============================================================ */
#define MENU_KEY1_PIN (P20_3)
#define MENU_KEY2_PIN (P20_2)
#define MENU_KEY3_PIN (P20_1)
#define MENU_KEY4_PIN (P20_0)
#define MENU_KEY5_PIN (P19_4)

#endif /* _PIN_MAP_H_ */
