#ifndef _PIN_MAP_H_
#define _PIN_MAP_H_

/*
 * core2 麦轮车 MCU 引脚集中表（对标 core0 pinMap.h）
 *
 * 集中原散落在 motor.c / encoder.c / currentSense.c / menuKey.c /
 * loraNavControl.c / lightStrip.h 的引脚定义。
 * 零依赖纯 #define：消费 .c 各自 include 对应 zf_driver / zf_device 头展开 token
 * （TCPWM/ADC/编码器/GPIO 枚举值由各驱动头提供，本文件不引头）。
 *
 * 非引脚的频率/步长/时序参数不在此（在 configCore2Build.h / 其它参数子头或各模块本地）。
 */

/* ============================================================
 * 电机驱动（4 路：使能 PWM + 方向 GPIO）
 * ============================================================ */
#define MOTOR_FL_EN_PWM (TCPWM_CH11_P05_2)
#define MOTOR_FR_EN_PWM (TCPWM_CH12_P05_3)
#define MOTOR_BL_EN_PWM (TCPWM_CH30_P10_2)
#define MOTOR_BR_EN_PWM (TCPWM_CH25_P09_1)

#define MOTOR_FL_PH_PIN (P05_0)
#define MOTOR_FR_PH_PIN (P05_1)
#define MOTOR_BL_PH_PIN (P10_3)
#define MOTOR_BR_PH_PIN (P09_0)

/* ============================================================
 * 正交编码器（4 路：通道索引 + A/B 相引脚）
 * ============================================================ */
#define ENCODER_FL_INDEX (TC_CH07_ENCODER)
#define ENCODER_FR_INDEX (TC_CH20_ENCODER)
#define ENCODER_BL_INDEX (TC_CH27_ENCODER)
#define ENCODER_BR_INDEX (TC_CH58_ENCODER)

#define ENCODER_FL_CH1 (TC_CH07_ENCODER_CH1_P07_6)
#define ENCODER_FL_CH2 (TC_CH07_ENCODER_CH2_P07_7)
#define ENCODER_FR_CH1 (TC_CH20_ENCODER_CH1_P08_1)
#define ENCODER_FR_CH2 (TC_CH20_ENCODER_CH2_P08_2)
#define ENCODER_BL_CH1 (TC_CH27_ENCODER_CH1_P19_2)
#define ENCODER_BL_CH2 (TC_CH27_ENCODER_CH2_P19_3)
#define ENCODER_BR_CH1 (TC_CH58_ENCODER_CH1_P17_3)
#define ENCODER_BR_CH2 (TC_CH58_ENCODER_CH2_P17_4)

/* ============================================================
 * 电机电流采样 ADC（4 路）
 * ============================================================ */
#define CURRENT_SENSE_FL_ADC (ADC0_CH01_P06_1)
#define CURRENT_SENSE_FR_ADC (ADC0_CH00_P06_0)
#define CURRENT_SENSE_BL_ADC (ADC1_CH09_P12_5)
#define CURRENT_SENSE_BR_ADC (ADC1_CH08_P12_4)

/* ============================================================
 * 板载 5 键（GPI + 上拉，按下=LOW；丝印顺序与 coreT1/coreT2 反向）
 * ============================================================ */
#define KEY_INPUT_KEY1_PIN (P19_4)
#define KEY_INPUT_KEY2_PIN (P20_0)
#define KEY_INPUT_KEY3_PIN (P20_1)
#define KEY_INPUT_KEY4_PIN (P20_2)
#define KEY_INPUT_KEY5_PIN (P20_3)

/* ============================================================
 * 蜂鸣器（NPN S8050 高电平驱动）+ 灯光 PWM
 * ============================================================ */
#define BEEP_PIN                (P07_2)
#define LIGHT_STRIP_PWM_CHANNEL (TCPWM_CH19_P08_0) /* TODO 硬件确认后改实际通道 */

/* ============================================================
 * RS-485 收发器 THVD1450（UART_4，与 core1 通信）
 *   引脚实际定义在 THVD1450.c 内；两核 THVD 协议层同源，驱动因 RX 并发模型不同而有意分叉；
 *   此处集中登记便于核对：RE#/DE=P13_7、RX=P14_0、TX=P14_1。
 * ============================================================ */
#define RS485_DIR_PIN (P13_7) /* RE#/DE 方向控制（高=发送/低=接收）*/
#define RS485_RX_PIN  (P14_0) /* UART4 RX */
#define RS485_TX_PIN  (P14_1) /* UART4 TX */

#endif /* _PIN_MAP_H_ */
