#include "core0Loop.h"

#include <stdint.h>
#include <string.h>

#include "seekfree_assistant.h"
#include "seekfree_assistant_interface.h"
#include "zf_device_ips114.h"
#include "zf_device_mt9v03x.h"
#include "zf_device_wifi_spi.h"
#include "zf_driver_delay.h"

#include "config/configImageStream.h"
#include "config/configWifiSpi.h"

/* coreT3 极简固件：只做两件事——
 *   1. MT9V03X 采集的整帧经 WiFi SPI 逐飞助手协议发到 PC 上位机；
 *   2. 同一帧在本板 IPS114 显示。
 * 前台单循环、无 PIT/按键/状态计数（参考 SeekFree E6_12 已验证结构；
 * 之前加 10ms PIT 会抢占阻塞式 WiFi SPI 发送，发 1 帧即卡死）。 */

/* 发送前先拷贝到本地缓冲，发送与显示读同一快照，避免与相机 DMA 撕裂。 */
static uint8_t imageCopy[MT9V03X_H][MT9V03X_W];

static void wifiSpiInitBlock(void)
{
    while (wifi_spi_init(CORET3_WIFI_SSID, CORET3_WIFI_PASSWORD))
    {
        ips114_show_string(0u, 0u, "WiFi connecting...");
        system_delay_ms(100u);
    }

    if (1 != WIFI_SPI_AUTO_CONNECT)
    {
        while (wifi_spi_socket_connect("TCP",
                                       CORET3_WIFI_TARGET_IP,
                                       CORET3_WIFI_TARGET_PORT,
                                       CORET3_WIFI_LOCAL_PORT))
        {
            ips114_show_string(0u, 0u, "TCP  connecting...");
            system_delay_ms(100u);
        }
    }
}

void processInit(void)
{
    /* 本驱动方向命名反直觉：PORTAIT=240x135(宽x高)、CROSSWISE=135x240。
     * 188 宽需要 240 宽的绘制区，故用 PORTAIT_180 才容得下 188x120，
     * 用 CROSSWISE(宽 135) 会因 x+188-1>135 触发 set_region 超边界断言。 */
    ips114_set_dir(IPS114_PORTAIT_180);
    ips114_init();
    ips114_clear();
    ips114_show_string(0u, 0u, "coreT3 WiFi SPI");

    wifiSpiInitBlock();

    mt9v03x_init();
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X,
                                                 imageCopy[0],
                                                 MT9V03X_W,
                                                 MT9V03X_H);

    ips114_clear();
}

void pitProcess0(void)
{
}

void pitProcess1(void)
{
}

void whileProcess(void)
{
    if (mt9v03x_finish_flag)
    {
        mt9v03x_finish_flag = 0u;
        memcpy(imageCopy[0], mt9v03x_image[0], MT9V03X_IMAGE_SIZE);

        seekfree_assistant_camera_send();
        ips114_show_gray_image(0u, 0u, imageCopy[0], MT9V03X_W, MT9V03X_H, MT9V03X_W, MT9V03X_H, 0u);
    }
}
