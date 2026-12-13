#include "tofBus.h"

#include <string.h>

#include "boardConfig.h" /* ALT_TOF_SENSOR_SELECT / ALT_TOF_L8CX_COMM_SELECT 等编译期选择器 */
#include "configAltitudeTof.h"
#include "pinMap.h"
#include "zf_driver_delay.h"
#include "zf_driver_gpio.h"

/* 后端选择：仅 VL53L8CX + 硬件 SPI 走 SPI，其余（含 VL53L1X）走软件 IIC */
#if (ALT_TOF_SENSOR_SELECT == ALT_TOF_SENSOR_VL53L8CX) && \
    (ALT_TOF_L8CX_COMM_SELECT == ALT_TOF_L8CX_COMM_HARD_SPI)
#define TOF_BUS_BACKEND_SPI (1)
#else
#define TOF_BUS_BACKEND_SPI (0)
#endif

/* ==========================================================
 * 硬件 SPI 后端（WiFi SPI 引脚，NCS 软件管理）
 * ========================================================== */
#if TOF_BUS_BACKEND_SPI

#include "zf_driver_spi.h"

#define TOF_SPI_INDEX      (SPI_3)
/* SPI3 SCK/MOSI/MISO/NCS 引脚见 pinMap.h */
#define TOF_SPI_BAUD       (2000000u) /* 2MHz：低于手册 ≤3MHz 上限留裕量，避免分频取整超频/信号完整性问题 */
#define TOF_SPI_WRITE_FLAG (0x80u)    /* 地址高字节 MSB：写=1，读=0 */
#define TOF_SPI_SCRATCH    (64u)      /* 全双工分块缓冲：写时丢弃 RX / 读时发 0 哑数据 */

static uint8_t tofSpiScratch[TOF_SPI_SCRATCH];

/* 全双工写：发 tx，同步收到的 RX 丢进 scratch。spi_transfer_8bit 逐字节读 RX FIFO，
 * 避免"只写不读"导致全双工 RX FIFO 溢出/残留（L8CX 固件上传为大块写）。NCS 由调用方维持。 */
static void tofSpiWrite(const uint8_t *tx, uint32_t len)
{
    uint32_t off = 0u;

    while (off < len)
    {
        uint32_t n = (len - off > TOF_SPI_SCRATCH) ? TOF_SPI_SCRATCH : (len - off);
        spi_transfer_8bit(TOF_SPI_INDEX, &tx[off], tofSpiScratch, n);
        off += n;
    }
}

/* 全双工读：发 0 哑数据，收 RX 到 rx。 */
static void tofSpiRead(uint8_t *rx, uint32_t len)
{
    uint32_t off = 0u;

    while (off < len)
    {
        uint32_t n = (len - off > TOF_SPI_SCRATCH) ? TOF_SPI_SCRATCH : (len - off);
        memset(tofSpiScratch, 0, n);
        spi_transfer_8bit(TOF_SPI_INDEX, tofSpiScratch, &rx[off], n);
        off += n;
    }
}

void tofBusInit(void)
{
    /* CS 传 SPI_CS_NULL：禁用驱动自动 CS，改由 NCS GPIO 跨"地址+数据"事务手动保持低 */
    spi_init(TOF_SPI_INDEX, SPI_MODE3, TOF_SPI_BAUD,
        TOF_SPI_SCK_PIN, TOF_SPI_MOSI_PIN, TOF_SPI_MISO_PIN, SPI_CS_NULL);
    gpio_init(TOF_SPI_NCS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
}

void tofBusSetAddress(uint8_t addr7)
{
    (void) addr7; /* SPI 经 NCS 选片，无从机地址 */
}

uint8_t tofBusWriteReg16(uint16_t reg, const uint8_t *buf, uint32_t size)
{
    uint8_t addr2[2];

    /* 非法 buffer：与软件 IIC 后端口径一致，返回错误而非伪装成功，
     * 避免平台层错误被 ST ULD 当成成功（防后续驱动扩展踩坑）。 */
    if (size != 0u && buf == NULL)
    {
        return 1u;
    }

    addr2[0] = (uint8_t) (((reg >> 8) & 0x7Fu) | TOF_SPI_WRITE_FLAG);
    addr2[1] = (uint8_t) reg;

    gpio_low(TOF_SPI_NCS_PIN);
    tofSpiWrite(addr2, 2u);
    if (size != 0u)
    {
        tofSpiWrite(buf, size);
    }
    gpio_high(TOF_SPI_NCS_PIN);
    return 0u;
}

uint8_t tofBusReadReg16(uint16_t reg, uint8_t *buf, uint32_t size)
{
    uint8_t addr2[2];

    /* 非法 buffer：与软件 IIC 后端口径一致，返回错误而非伪装成功。 */
    if (size != 0u && buf == NULL)
    {
        return 1u;
    }

    addr2[0] = (uint8_t) ((reg >> 8) & 0x7Fu);
    addr2[1] = (uint8_t) reg;

    gpio_low(TOF_SPI_NCS_PIN);
    tofSpiWrite(addr2, 2u);
    if (size != 0u)
    {
        tofSpiRead(buf, size);
    }
    gpio_high(TOF_SPI_NCS_PIN);
    return 0u;
}

/* ==========================================================
 * 软件 IIC 后端（P19_0/P19_1 位翻）
 * ========================================================== */
#else

#include "zf_driver_soft_iic.h"

/* 软件 IIC SDA/SCL 引脚（P19_0/1）见 pinMap.h */
#define TOF_IIC_DEFAULT_ADDR (0x52u >> 1u)
#define TOF_IIC_WRITE_CHUNK  (256u) /* ULD 固件上传大块写按此分块（与地址各 2 字节前缀） */

#if (ALT_TOF_SENSOR_SELECT == ALT_TOF_SENSOR_VL53L1X)
#define TOF_IIC_DELAY (ALT_TOF_L1X_IIC_DELAY)
#else
#define TOF_IIC_DELAY (ALT_TOF_L8CX_IIC_DELAY)
#endif

static soft_iic_info_struct tofIic;
static uint8_t tofIicTxBuf[TOF_IIC_WRITE_CHUNK + 2u];

void tofBusInit(void)
{
    soft_iic_init(&tofIic, TOF_IIC_DEFAULT_ADDR, TOF_IIC_DELAY,
        TOF_IIC_SCL_PIN, TOF_IIC_SDA_PIN);
}

void tofBusSetAddress(uint8_t addr7)
{
    tofIic.addr = addr7;
}

uint8_t tofBusWriteReg16(uint16_t reg, const uint8_t *buf, uint32_t size)
{
    uint32_t offset = 0u;

    /* 分块 ≤256，每块自带 16-bit 起始地址（地址随偏移递增）；size==0 时不发送 */
    if (size != 0u && buf == NULL)
    {
        return 1u;
    }
    while (offset < size)
    {
        uint32_t remaining = size - offset;
        uint32_t chunk = (remaining > TOF_IIC_WRITE_CHUNK) ? TOF_IIC_WRITE_CHUNK : remaining;
        uint16_t chunkReg = (uint16_t) (reg + offset);

        tofIicTxBuf[0] = (uint8_t) (chunkReg >> 8);
        tofIicTxBuf[1] = (uint8_t) chunkReg;
        memcpy(&tofIicTxBuf[2], &buf[offset], chunk);
        soft_iic_write_8bit_array(&tofIic, tofIicTxBuf, chunk + 2u);
        offset += chunk;
    }
    return 0u;
}

uint8_t tofBusReadReg16(uint16_t reg, uint8_t *buf, uint32_t size)
{
    uint8_t addr2[2];

    if (size == 0u)
    {
        return 0u;
    }
    if (buf == NULL)
    {
        return 1u;
    }
    addr2[0] = (uint8_t) (reg >> 8);
    addr2[1] = (uint8_t) reg;
    soft_iic_transfer_8bit_array(&tofIic, addr2, 2u, buf, size);
    return 0u;
}

#endif /* TOF_BUS_BACKEND_SPI */

void tofBusDelayMs(uint32_t ms)
{
    system_delay_ms(ms);
}
