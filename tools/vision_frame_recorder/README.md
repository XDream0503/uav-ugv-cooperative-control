# coreT3 图像录制上位机（WiFi SPI / TCP）

coreT3 cm_7_0 使用逐飞 WiFi SPI 模块，把 MT9V03X 灰度图以**逐飞助手（seekfree_assistant）摄像头协议**通过 TCP 上行。板端是 TCP **客户端**，主动连到本 PC，所以本工具是 TCP **服务器**，板端拨入后即可预览、录制。

`gui.py` 是推荐入口（可视化：设监听端口、启动/停止监听、实时预览、开始/停止录制、保存单帧）。`capture.py` 保留命令行入口，适合脚本化采集。

## 组网与连接

1. 让板端和本 PC 处于同一网络：
   - 用 WiFi 路由器：把板端 `configWifiSpi.h` 的 `CORET3_WIFI_SSID/PASSWORD` 设成该路由器，`CORET3_WIFI_TARGET_IP` 设成本 PC 在该网络里的实际 IP（用 `ipconfig` 查）。
   - 或用 Windows 移动热点：本 PC 开热点，板端连热点，`CORET3_WIFI_TARGET_IP` 填 `192.168.137.1`（热点网关）。
2. `CORET3_WIFI_TARGET_PORT`（默认 `8086`）必须与本工具的监听端口一致。
3. 先在 PC 启动本工具监听，再给板端上电/复位，板端连入后开始出图。

## 协议（seekfree_assistant 摄像头协议，小端）

每帧 = 8 字节协议头 + 图像数据（板端不发边线，故无后续打点包）：

| 偏移 | 字段 | 说明 |
|------|------|------|
| 0 | head | `0xAA` |
| 1 | function | `0x02`（摄像头） |
| 2 | camera_type | bit7-5=类型(2=MT9V03X)、bit4=无图像标志、bit3-0=边界数 |
| 3 | length | `8`（协议头长度） |
| 4 | image_width | u16 |
| 6 | image_height | u16 |
| 8… | 图像数据 | MT9V03X 为 `width*height` 字节 gray8，行主序 |

TCP 有序可靠，无需逐帧 CRC；解析器按 `head`/`function`/`length`/尺寸做同步与健壮性校验。与逐飞官方上位机同源，可互为验证。

## 可视化界面

```powershell
pip install -r tools\vision_frame_recorder\requirements.txt
python tools\vision_frame_recorder\gui.py
```

界面操作：

- `监听地址 / 端口`：默认 `0.0.0.0` / `8086`（端口需与板端 `CORET3_WIFI_TARGET_PORT` 一致）。
- `启动监听 / 停止监听`：开启/关闭 TCP 服务器接收线程；板端断开后自动继续监听等待重连。
- `开始录制 / 停止录制`：控制录制开关。
- `保存单帧`：保存当前图像为 PGM。
- `保存无损 PGM`：同时保存逐帧 PGM，推荐用于仿真。
- `不写视频`：只保存 PGM/CSV，不生成 AVI。

输出目录默认 `captures/`。每次录制生成一个时间戳目录，包含：

- `capture.avi`：MJPG 视频，便于快速查看。
- `frames/`：启用 `保存无损 PGM` 后保存的无损帧，适合喂给仿真。
- `frames.csv`：帧序号、宽高、摄像头类型、对应文件名（主机时间戳）。
- `protocol.txt`：录制协议摘要。

## 命令行入口

```powershell
python tools\vision_frame_recorder\capture.py --port 8086 --preview --save-pgm
```

运行后按键：`r` 开始/停止录制，`s` 保存当前帧，`q` 退出。

只想保存无损帧、不写视频：

```powershell
python tools\vision_frame_recorder\capture.py --port 8086 --save-pgm --no-video
```

常用参数：`--host`（默认 `0.0.0.0`）、`--port`（默认 `8086`）、`--fps`（AVI 帧率，默认 30）、`--record-on-start`、`--out-dir`、`--codec`。

## 依赖

`numpy` + `opencv-python`（`tkinter` 为 Python 标准库）。不再依赖 `pyserial`。
