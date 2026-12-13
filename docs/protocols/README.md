# 接口文档索引

板间链路和核内共享内存的接口文档入口。wire 定义以两端协议头、codec 和静态断言为准，本文只做导航。

| 接口 | 文档 | 源码权威 |
|---|---|---|
| Core0 ↔ Core1 UART | [CORE0_CORE1_UART.md](CORE0_CORE1_UART.md) | 两端 `uartLinkProto.h/.c` |
| Core1 ↔ Core2 RS-485 | [CORE1_CORE2_RS485.md](CORE1_CORE2_RS485.md) | 两端 `THVD1450_protocol.h/.c`、`chassisLinkProtocol.h` |
| Core1 ↔ Core3/Core4 Observer UART V3 | [CORE1_CORE3_UART.md](CORE1_CORE3_UART.md) | 三端 `observerLinkProtocol.h/.c` |
| 核内共享内存 | [SHARED_MEMORY.md](SHARED_MEMORY.md) | Core0/1/2/3/4各自`coreDataTransfer` facade与静态断言 |

物理端点查 [PINOUT](../PINOUT.md)，owner 与控制链查 [系统架构](../SYSTEM_ARCHITECTURE.md)。修改任一成对协议时必须同时审查两端源码与本索引列出的验证入口。

整机参数读取只使用Core1下载器UART0作为PC入口；Core0/Core2/Core3/Core4复用上表既有跨板链路，核内owner访问见共享内存文档。协议v2公开读取库槽1～5与runtime共六套结果，能力为`READ | LIBRARY_RUNTIME_SPLIT (0x05)`；PC不提供板端写入控件。板端菜单的五板SAVE/LOAD及只读`INSPECT_LIBRARY`由Core1内部协调，检查结果只用于槽页完整性显示。既有12B/28B状态DTO和控制帧长度不变，读取和协调事务没有停车、飞行模式、姿态或运动状态门。

真实 PC 串口、五板连续读取、物理掉线和高负载恢复这几种场景还没有在实机上完整跑过。
