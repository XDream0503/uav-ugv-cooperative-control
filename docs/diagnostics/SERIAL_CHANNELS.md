# 串口与图像诊断出口

登记各目标当前仍可达的诊断出口，以及打开它们的编译开关。业务链路不属于诊断通道，见 [protocols](../protocols/README.md)。

## 当前出口

| 目标 | 出口 | 当前用途 | 权威入口 |
|---|---|---|---|
| Core0 cm7_0 | UART0 文本 | 逐飞底层断言/异常文本 | `configSerialDebug.h`；无项目级周期浮点调试流 |
| Core1 cm7_0 | UART0 COBS v2 / 异常文本 | 整机只读 Flash 网关；逐飞底层断言/异常文本 | `paramSyncGateway*`、`configSerialDebug.h` |
| Core2 cm7_0 | UART0 文本 | 逐飞底层断言/异常文本 | `configSerialDebug.h`；无项目级周期浮点调试流 |
| Core3 cm7_0 | UART1 P04 文本 | 逐飞启动/断言日志 | `configSerialDebug.h`；业务专线独立使用UART5 P02 |
| Core4 cm7_0 | UART1 P04 文本 | 逐飞启动/断言日志 | `configSerialDebug.h`；业务专线独立使用UART5 P02 |
| CoreT3 cm7_0 | UART0 文本 | 初始化/状态日志 | 图像不走 UART |
| CoreT3 cm7_0 | WiFi SPI/TCP | 188×120 gray8 原始帧 | `seekfree_assistant`；PC 入口 `tools/vision_frame_recorder/` |

## 使用约束

- Core0～Core4 项目级周期浮点调试 manager、packer、注册和派发链均已删除；不得重新把业务数据复用到底层断言串口。
- Core1 UART0 的 COBS v2 只读 Flash 网关是业务协议，不属于调试通道；其波特率、帧格式和消息类型见参数工具及协议源码。
- 发送与 WiFi 图像上传只能在前台；禁止从 ISR/PIT 或全局关中断区调用。
- 开启调试输出会占用前台时间和串口带宽，性能证据必须记录编译开关。
