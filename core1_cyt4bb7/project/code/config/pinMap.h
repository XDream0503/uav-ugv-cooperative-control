#ifndef _PIN_MAP_H_
#define _PIN_MAP_H_

/*
 * core1 飞机副控 / 视觉决策中枢 MCU 引脚集中管理（纯编译期 #define，零依赖）。
 *   右值为逐飞 GPIO/外设复用枚举（UART/TCPWM 通道名或裸 Pxx_y），
 *   仅在各消费 .c 的预处理期展开；本头不 include 任何驱动头，
 *   token 的实际定义由消费方自带的 zf_driver_* 头提供。
 *
 * 硬件事实详见 PROJECT.md §3.5 / §5；引脚汇总见 docs/PINOUT.md。
 */

/* ============================================================
 * 核间双 UART（core0 ↔ core1 同板，两条独立链路，分组交叉相连）
 *   分组 0：core1 P04 ↔ core0 P10
 *   分组 1：core1 P10 ↔ core0 P14
 *   引脚号跨核不同，靠同板线缆相连。建议一条专传算法/遥测、
 *   一条专传人机交互（仅 core0 有按键，交互信息汇于 core0）。
 *   *_NUM 为 UART 外设编号（外设复用选择，与引脚同属映射范畴）。
 * ============================================================ */
#define LINK_GROUP0_UART_NUM    (UART_1)
#define LINK_GROUP0_UART_RX_PIN (UART1_RX_P04_0)
#define LINK_GROUP0_UART_TX_PIN (UART1_TX_P04_1)

/* ============================================================
 * core3 后向观察板正式业务专线：
 *   core1 P02_1 TX -> core3 P02_0 RX，
 *   core3 P02_1 TX -> core1 P02_0 RX。
 * ============================================================ */
#define OBSERVER_CORE3_UART_NUM    (UART_5)
#define OBSERVER_CORE3_UART_RX_PIN (UART5_RX_P02_0)
#define OBSERVER_CORE3_UART_TX_PIN (UART5_TX_P02_1)
#define OBSERVER_CORE3_UART_SCB    (SCB7)

/* core4 前向观察板正式业务专线：core1 UART6/P03。 */
#define OBSERVER_CORE4_UART_NUM    (UART_6)
#define OBSERVER_CORE4_UART_RX_PIN (UART6_RX_P03_0)
#define OBSERVER_CORE4_UART_TX_PIN (UART6_TX_P03_1)
#define OBSERVER_CORE4_UART_SCB    (SCB6)

/* ============================================================
 * RS-485 收发器 THVD1450（UART_4，core1 ↔ core2 飞机-车模链路）
 *   RE#/DE 单引脚控制方向：高=发送 / 低=接收；外部下拉默认接收。
 * ============================================================ */
#define RS485_UART_NUM    (UART_4)
#define RS485_UART_RX_PIN (UART4_RX_P14_0) /* THVD1450 RO -> MCU RX */
#define RS485_UART_TX_PIN (UART4_TX_P14_1) /* MCU TX -> THVD1450 DI */
#define RS485_DIR_PIN     (P14_4)          /* RE#/DE 方向控制 */

/* ============================================================
 * RGB LED 灯珠（三路 TCPWM，共阳极：控制脚接阴极，低电平点亮）
 *   右值为 TCPWM 通道令牌（通道+引脚一体，对标 core2 MOTOR_*_EN_PWM），
 *   消费方 pwm_init/pwm_set_duty 直接取用。
 * ============================================================ */
#define RGB_LED_R_PWM (TCPWM_CH10_P05_1)
#define RGB_LED_G_PWM (TCPWM_CH11_P05_2)
#define RGB_LED_B_PWM (TCPWM_CH09_P05_0)

#endif /* _PIN_MAP_H_ */
