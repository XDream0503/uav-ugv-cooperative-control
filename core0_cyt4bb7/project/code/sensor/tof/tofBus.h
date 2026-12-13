#ifndef _TOF_BUS_H_
#define _TOF_BUS_H_

#include <stdint.h>

/*
 * ToF 统一通信传输层
 *   按 boardConfig.h / configAltitudeTof.h 宏在 [软件 IIC] / [硬件 SPI] 间编译期切换；
 *   VL53L1X / VL53L8CX 两款芯片共用同一组寄存器读写原语
 *   （16-bit 寄存器地址 + 字节缓冲，地址大端）。
 *
 *   - 软件 IIC：逐飞 zf_driver_soft_iic，P19_0(SDA)/P19_1(SCL)，从机地址 0x29
 *   - 硬件 SPI：逐飞 zf_driver_spi（SPI_3，引脚 P03_x），NCS 软件管理(P03_3)
 *               L8CX SPI 协议：地址高字节 MSB=1 写 / =0 读；Mode3(CPOL=1,CPHA=1)；≤3MHz
 *
 *   仅 L8CX + HARD_SPI 使用 SPI 后端，其余（含 VL53L1X）使用软件 IIC。
 *   返回值 0 = 成功（与 ST ULD VL53LMZ_STATUS_OK 约定一致）。
 */

void tofBusInit(void);
/* 设置软件 IIC 从机 7-bit 地址；SPI 后端经 NCS 选片，忽略此值 */
void tofBusSetAddress(uint8_t addr7);
uint8_t tofBusWriteReg16(uint16_t reg, const uint8_t *buf, uint32_t size);
uint8_t tofBusReadReg16(uint16_t reg, uint8_t *buf, uint32_t size);
void tofBusDelayMs(uint32_t ms);

#endif /* _TOF_BUS_H_ */
