# 物理端点与接线

登记各板卡的外设 owner、UART/SCB/SPI/IRQ 分配和板间交叉接线。工程选择的引脚以各板 `config/pinMap.h` 为准，MT9V03X、IPS114 等厂商设备的默认引脚以逐飞设备头为准。

## 板间链路

| 链路 | 端点 A | 端点 B | 接线 |
|---|---|---|---|
| Core0↔Core1 | Core0 cm7_0 UART2/P10，4 Mbps | Core1 cm7_0 UART1/P04，4 Mbps | 两端 TX→对端 RX |
| Core1↔Core2 | Core1 cm7_0 UART4 P14_0/P14_1，DIR=P14_4 | Core2 cm7_1 UART4 P14_0/P14_1，DIR=P13_7 | THVD1450 A/B 总线；1 Mbps |
| Core1↔Core3 | Core1 cm7_1 UART5：RX=P02_0、TX=P02_1、SCB7 | Core3 cm7_0 UART5：RX=P02_0、TX=P02_1、SCB7 | Core1 P02_1→Core3 P02_0、Core3 P02_1→Core1 P02_0；4 Mbps |
| Core1↔Core4 | Core1 cm7_1 UART6：RX=P03_0、TX=P03_1、SCB6 | Core4 cm7_0 UART5：RX=P02_0、TX=P02_1、SCB7 | Core1 P03_1→Core4 P02_0、Core4 P02_1→Core1 P03_0；4 Mbps |
| Core1↔归档Core3 CYT2 | Core1 cm7_1 UART5：RX=P02_0、TX=P02_1、SCB7 | Core3 cm4 UART2：RX=P07_0、TX=P07_1、SCB5 | 历史线束，仅供`_legacy/core3_cyt2bl3`参考 |

## 关键外设 owner

| 目标 | 外设 | owner | 端点/约束 |
|---|---|---|---|
| Core0 | 四旋翼 PWM、IMU、ToF、光流 | cm7_0 | 电机与传感器直接控制不得下放给菜单/视觉核 |
| Core0 | MT9V03X、IPS114、按键 | cm7_1 | 相机完成源只在快照复制时屏蔽专用系统中断 |
| Core1 | RS-485、Core0 UART | cm7_0 | 唯一飞机侧总线主 |
| Core1 | MT9V03X、IPS114、RGB、Core3 UART5、Core4 UART6 | cm7_1 | 两个UART RX ISR只入各自环形缓冲，状态不得共用 |
| Core2 | 电机PWM/方向、编码器、电流ADC、IMU、IPS114 | cm7_0 | 失控保护与输出唯一 owner |
| Core2 | RS-485、LoRa UART | cm7_1 | 中断驱动 RX，经共享内存给控制核 |
| Core3 | Core1 UART5、启动日志UART1 | cm7_0 | UART5 RX ISR只搬业务字节；UART1 P04_0/P04_1仅用于逐飞调试接口 |
| Core3 | MT9V03X、IPS114、RGB、WorkFlash | cm7_1 | 相机P17/P06/P18；IPS114 SPI1/P12与P22/P11控制脚；RGB共阳低电平PWM |
| Core4 | Core1 UART5、启动日志UART1 | cm7_0 | UART5 RX ISR只搬业务字节；endpoint身份固定source4/front observer |
| Core4 | MT9V03X、IPS114、RGB、WorkFlash | cm7_1 | 与Core3同硬件端点；使用独立C4VP v2，实际相机体质须单独标定 |
| CoreT3 | MT9V03X、WiFi SPI、IPS114 | cm7_0 | 图像经 WiFi SPI/TCP；UART0 仅日志 |

## Core2 高危执行器端点

| 轮 | PWM | 方向 | 编码器 | 电流 ADC |
|---|---|---|---|---|
| FL | CH11 P05_2 | P05_0 | P07_6/P07_7，CH07 | ADC0_CH01 P06_1 |
| FR | CH12 P05_3 | P05_1 | P08_1/P08_2，CH20 | ADC0_CH00 P06_0 |
| BL | CH30 P10_2 | P10_3 | P19_2/P19_3，CH27 | ADC1_CH09 P12_5 |
| BR | CH25 P09_1 | P09_0 | P17_3/P17_4，CH58 | ADC1_CH08 P12_4 |

BL/BR 编码器与极性是伤人风险点。修改前读 [SAFETY](../SAFETY.md)，核对 `configChassisPolarity.h`、实线和低功率测试。

## 引脚裁决

- Core3 IPS114/MT9V03X默认引脚不镜像到`pinMap.h`。逐飞CYT4头定义MT9V03X为IIC P17_1/P17_2、PCLK/VSYNC P06_5/P06_6、数据P18_0..P18_7；IPS114为SPI1 P12_2/P12_1、CS P12_3、RST/DC P22_4/P22_3、BLK P11_0，仍须结合实际板卡裁决。
- Core3 RGB模块脚号1/3/4分别为R/B/G：R=`TCPWM_CH09_P05_0`、B=`TCPWM_CH10_P05_1`、G=`TCPWM_CH11_P05_2`，共阳极低电平亮。
- IPS114当前源码方向配置为：Core0/Core1/Core2/CoreT3使用`IPS114_PORTAIT_180`，Core3/Core4使用相反的`IPS114_PORTAIT`；六者逻辑画布均为240×135。装配后按实际朝向核对一次屏幕方向。
- 不同板的同名引脚不构成冲突；同一板同一 SCB/IRQ 被两个 owner 初始化才是冲突，以 [SYSTEM_ARCHITECTURE](SYSTEM_ARCHITECTURE.md) 的 owner 表裁决。
- 物理接线以实线和万用表核对为准，注释只作参考。
