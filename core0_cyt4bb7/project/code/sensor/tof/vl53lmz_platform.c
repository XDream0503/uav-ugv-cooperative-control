#include "vl53lmz_platform.h"

#include "pinMap.h"
#include "tofBus.h"
#include "zf_driver_gpio.h"

/* L8CX 芯片控制脚 INT/XSHUT(P07_2/P07_3) 见 pinMap.h。总线(软 IIC P19 或 硬 SPI P03)由 tofBus 管理。 */
#define VL53LMZ_IIC_OK (0u)

static void selectDevice(const VL53LMZ_Platform *platform)
{
    /* ULD 保存 8 位地址(默认 0x52)，软件 IIC 用 7 位(0x29)；SPI 后端忽略 */
    tofBusSetAddress((uint8_t) (platform->address >> 1u));
}

uint8_t vl53lmzPlatformInit(void)
{
    tofBusInit();
    gpio_init(VL53LMZ_INT_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(VL53LMZ_SHUT_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    tofBusDelayMs(2u);
    gpio_high(VL53LMZ_SHUT_PIN);
    tofBusDelayMs(10u);
    return VL53LMZ_IIC_OK;
}

uint8_t RdByte(VL53LMZ_Platform *platform, uint16_t registerAddress, uint8_t *value)
{
    return RdMulti(platform, registerAddress, value, 1u);
}

uint8_t WrByte(VL53LMZ_Platform *platform, uint16_t registerAddress, uint8_t value)
{
    return WrMulti(platform, registerAddress, &value, 1u);
}

uint8_t WrMulti(VL53LMZ_Platform *platform, uint16_t registerAddress, uint8_t *values, uint32_t size)
{
    selectDevice(platform);
    /* 分块（软件 IIC）/ 单事务（SPI）由 tofBus 内部处理 */
    return tofBusWriteReg16(registerAddress, values, size);
}

uint8_t RdMulti(VL53LMZ_Platform *platform, uint16_t registerAddress, uint8_t *values, uint32_t size)
{
    selectDevice(platform);
    return tofBusReadReg16(registerAddress, values, size);
}

void SwapBuffer(uint8_t *buffer, uint16_t size)
{
    uint16_t i;

    for (i = 0u; i + 3u < size; i = (uint16_t) (i + 4u))
    {
        uint8_t tmp = buffer[i];
        buffer[i] = buffer[i + 3u];
        buffer[i + 3u] = tmp;
        tmp = buffer[i + 1u];
        buffer[i + 1u] = buffer[i + 2u];
        buffer[i + 2u] = tmp;
    }
}

uint8_t WaitMs(VL53LMZ_Platform *platform, uint32_t timeMs)
{
    (void) platform;
    tofBusDelayMs(timeMs);
    return VL53LMZ_IIC_OK;
}
