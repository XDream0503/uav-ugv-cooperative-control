# CoreT3 调试目标

CoreT3 用于采集 MT9V03X 188×120 gray8 原始图像，经 WiFi SPI 和逐飞助手摄像头协议发送到PC录制。它是调试/数据采集目标，不参与 Core0～Core4 五板生产控制系统。

## 事实来源

- 运行行为以 `core0Loop.c` 和当前配置头为准。
- 图像尺寸/相机设置以 `config/configImageStream.h` 为准。
- WiFi 宏接口以 `config/configWifiSpi.h` 为准；现场值来自被忽略的 `config/configWifiSpiLocal.h`，由公开示例和 bootstrap 首次创建。长期文档不复制 SSID、密码或目标 IP。
- 引脚以 `config/pinMap.h` 和厂商设备头为准。

相关文件：`core0Loop.c/h`、`config/configImageStream.h`、`config/configWifiSpi.h`、`config/configWifiSpiLocal.example.h`、`tools/vision_frame_recorder/`。

## 本文不涉及

本文不定义正式Core3业务专线、视觉算法、控制行为、协议位域或环境相关IP。CoreT3没有参数持久化、菜单或安全执行器。

## 任务路由

| 任务 | owner / 入口 | 必读 | 验证 |
| --- | --- | --- | --- |
| 相机采集 | `core0Loop.c`、厂商MT9驱动 | 本文、PINOUT | 屏幕帧、完成标志 |
| WiFi/TCP | `configWifiSpi.h`、本地 `configWifiSpiLocal.h`、`wifi_spi_*` | recorder README | PC监听、网络连通 |
| 录制/回放 | `tools/vision_frame_recorder/` | 工具README | PGM/frames.csv优先 |
| IAR接入 | 两个CYT4BB7 EWP | `source-integration` | cm7_0构建；cm7_1保持空闲 |

## owner 与运行

- `cm_7_0/core0Loop.c` 是唯一应用owner：初始化IPS114、WiFi/TCP、MT9V03X和seekfree assistant；前台轮询、复制、发送、显示。
- `cm_7_1` 保留空闲工程，不参与采集或发送。
- 公开入口只有 `processInit`、空的 `pitProcess0/1` 和 `whileProcess`。
- 本目标不初始化PIT、没有按键和状态机。曾经的10ms PIT会抢占阻塞式WiFi发送，因此不得恢复到该路径。

启动流程：

1. 初始化调试UART和IPS114。
2. 阻塞重试WiFi初始化；按配置决定是否阻塞重试TCP连接。
3. 初始化MT9V03X和seekfree assistant camera信息。
4. 进入前台循环。

前台发现 `mt9v03x_finish_flag` 后清标志，将公开 `mt9v03x_image` 复制到应用私有 `imageCopy`，再依次阻塞发送和整帧显示。无新帧时不发送。

## 快照与失效边界

- `imageCopy` 是发送/显示的一致应用快照；禁止直接发送驱动正在更新的缓冲。
- 只消费公开 `mt9v03x_image`；禁止引用厂商内部绝对放置的 `mt9v03x_image_temp`。
- CoreT3没有应用层帧超时、自动重连状态机或失效snapshot；WiFi/TCP初始化失败表现为阻塞重试。
- 相机采集fps和成功上行fps是两个事实。出现无帧先查相机完成链，再查网络/发送。
- 整帧复制、发送、显示必须留在前台，禁止放入PIT或ISR。

## 配置与接口

- 图像：188×120 gray8；曝光、增益和相机目标fps链接 `configImageStream.h`。
- 首次构建前运行根目录 `tools/bootstrap_deps.ps1`；脚本在本地配置不存在时复制 `configWifiSpiLocal.example.h`。只修改本地文件，禁止把真实网络配置写回示例或提交到 Git。
- Debug：UART0 115200、无RX中断；不承载图像。
- WiFi SPI与IPS114位于不同SPI总线；新增外设前核对pinMap和厂商宏。
- PC端是TCP服务器，板端是客户端。默认工具入口：
  - GUI：`python tools/vision_frame_recorder/gui.py`
  - CLI：`python tools/vision_frame_recorder/capture.py`（监听参数按工具README与板端配置设置）

监听端口必须与板端配置一致；目标IP必须取PC在当前网络中的实际地址。录制目录相对工具启动工作目录，不能假设总在主检出。视频用于查看；算法回放优先使用无损PGM和`frames.csv`。

## 构建与复验

- IAR：`project/iar/project_config/cyt4bb7_cm_7_0.ewp`、`cyt4bb7_cm_7_1.ewp`。
- 上电前先启动PC监听，再给板端上电。
- 核对屏幕连续出图、PC帧尺寸、时间戳单调、断开后的工具行为和保存路径。
- 改尺寸/FPS/WiFi/串口时同步配置权威、PC工具和对应根事实文档；不要把现场IP写成长期验证事实。
