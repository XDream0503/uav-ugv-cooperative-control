# THVD1450 RS-485 PC Tools

## Install

```powershell
python -m pip install -r tools/rs485_test/requirements.txt
```

Windows 上请使用带 Tcl/Tk 的标准 Python 安装包；如果 tkinter 无法启动，重新安装 Python 时勾选 `tcl/tk and IDLE`。

可选类型检查需要额外安装 `types-pyserial`。

## GUI

```powershell
python tools/rs485_test/rs485_gui.py
```

Typical loopback test flow:

1. Flash `core1_cyt4bb7` cm_7_0 with `RS485_TEST_MODE_LOOPBACK`.
2. Open the GUI.
3. Click `刷新`, select the USB serial COM port, keep baudrate `115200`.
4. Click `连接`.
5. Use `发送一次并等待回显`, or set `Count=100` and click `开始 Loopback`.
6. A healthy link should show `OK` increasing and `Timeout/Mismatch` staying at 0.

Typical heartbeat monitor flow:

1. Flash `core1_cyt4bb7` cm_7_0 with `RS485_TEST_MODE_HEARTBEAT`.
2. Connect in the GUI.
3. Click `开始 Monitor`.
4. The log should receive one decoded frame about every 500 ms.

## core1<->core2 链路双向连通性测试 GUI（不改固件）

PC 经 **485转TTL** 接到 RS-485 总线（core1 主 / core2 从同一条总线，115200 8N1），
按板端现有 `chassisLink`/`THVD1450` 协议测两核连通性。**无需改板端代码。**

```powershell
python tools/rs485_test/link_tester_gui.py
```

三种模式：

| 模式 | PC 角色 | 测什么 | 现场接线 |
|------|---------|--------|----------|
| **嗅探 Sniff** | 被动监听 | 总线上 core1(COMMAND)/core2(TELEMETRY/LORA_MOTION) 谁在线 | core1+core2 都在总线，PC 并接 |
| **扮 core1 → 测 core2** | 总线主 | core2 双向（收命令 + 回应答）：发 `MSG_COMMAND`，收到 core2 应答即通 | **core1 下电/离线**，PC 当主 |
| **扮 core2 → 测 core1** | 从 | core1 双向：收 `MSG_COMMAND` 证 core1 在发；PC 自动回 `MSG_TELEMETRY`，core1 屏应显 core2 在线 | **core2 下电/离线**，PC 当从 |

界面要点：
- 顶部端口/波特率/连接；右上 `core1`/`core2` 指示灯（最近 1.5s 收到对应方帧→亮）。
- 主模式可设周期/vx/vy/wz/cmd 位(ENABLE/ESTOP/LAUNCH/CORE0_ALIVE)/源(485/LoRa)/蜂鸣码；统计含 `core2resp/s`、`resp%`、`lat`(往返延迟)。
- 从模式可设 status 位(ENABLED/LINK_OK/ESTOP/LAUNCHED) 与应答类型，收到命令自动回。
- 底部帧日志（时间/方向/类型/hex/解码），TX 蓝、core1 绿、core2 橙、错误红；统计含 checksum/tail 错误计数。

> 协议层 `chassis_link.py` 以板端 `chassisLinkProtocol.h`/`THVD1450_protocol.c/h` 为真相源。默认发送规范 15B COMMAND、14B LORA_MOTION；接收兼容 14B COMMAND（缺省 sysByte=0）和 13B LORA_MOTION（缺省 flags=0），并忽略允许范围内的扩展尾字节。
> 注意 RS-485 半双工：**测 core2 时 core1 不能同时在总线、测 core1 时 core2 不能在总线**，否则双主/双从冲突。

## CLI loopback

```powershell
python tools/rs485_test/rs485_loopback.py --port COM7 --count 100
python tools/rs485_test/rs485_loopback.py --port COM7 --hex 01020304 --count 10
python tools/rs485_test/rs485_loopback.py --port COM7 --float 1.0 2.0 3.0 4.0 --count 10
```

## CLI monitor

```powershell
python tools/rs485_test/rs485_monitor.py --port COM7
```

## Frame format

```text
0x7A | length | payload(max 16 bytes) | checksum | 0x55
```

`checksum = length xor payload[0] xor ... xor payload[n-1]`.
