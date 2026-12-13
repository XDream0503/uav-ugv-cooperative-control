# 整机 Flash 参数工具

工具只提供两个业务动作：

1. 通过 Core1 下载器 UART0 读取五个整机参数库槽和一套五核运行
   Flash；完整参数集保存为 CSV，异常槽保存为诊断 JSON。
2. 读取一份完整 CSV，将其中参数值原子同步到仓库内绑定的源码默认值。

工具不提供板端写入、载入槽位、恢复默认、事务状态或运行时参数激活。

## 连接与读取

- UART：Core1 UART0，`1 Mbps`，8N1。
- 协议：COBS 分帧、CRC32、协议 v2。
- `HELLO`无应答会以同一 session、新 sequence 最多尝试三次，间隔 50 ms；合法ACK暂不可用时在同一session内最多等待8秒恢复，boot或协议身份变化立即失败。
- 读取前要求 Core0～Core4 五个目标在线；该条件只表示数据完整性，不检查飞行模式、发车状态、姿态或停车状态。
- 每个库槽按五核先读 META、分块读取 blob、再重读 META。单槽异常只生成
  JSON，不阻断其余槽或 runtime；发生代次变化的槽不得生成 CSV。
- runtime按五核独立读取；无效、超时、schema/CRC错误或读取期间META变化时生成独立`runtime.json`诊断，其余完整库槽仍原子发布。
- runtime META中的`sourceSlot=0..5`和`transactionId`是已提交内容的来源追踪字段：直接保存runtime时通常为0，从库槽LOAD后保留槽号和事务身份；它们不是保留字段。`pending`在可读取会话中仍必须为0，真正的reserved字节仍必须为0。
- 一次读取最多生成六份完整 CSV（槽1～5及runtime）。所有 CSV、异常 JSON
  和带 SHA256 的 `capture.json` 先写入临时目录，再以目录重命名一次性发布。

保留的消息编号不重排：

- `HELLO/HELLO_ACK`：1/2
- `ENUM_TARGETS/TARGETS`：3/4
- `READ_META/META`：5/6
- `READ_CHUNK/CHUNK`：7/8
- `ERROR`：16
- `READ_RUNTIME_META/RUNTIME_META`：17/18
- `READ_RUNTIME_CHUNK/RUNTIME_CHUNK`：19/20

HELLO 必须宣告 `READ | LIBRARY_RUNTIME_SPLIT = 0x05`。工具不要求、也不接受
板端写能力作为读取前提；旧写入版 EXE 要求 `0x07`，应在握手阶段与只读固件明确区分。

## CSV 同步源码

CSV v7 携带 `source_kind` 和 `source_slot`；仍兼容读取 v2～v6。CSV 必须覆盖
当前五核完整352项 schema，并通过字段身份、类型、单位、`raw_hex`、schema hash、
Flash version 和每核 blob CRC 校验。同步只修改 schema 显式绑定的源码默认宏。

源码更新使用跨进程锁、持久事务清单、原子替换、失败回滚和提交后复核。工具启动时会恢复上一次中断的源码同步事务，不会操作板端 Flash。

## 构建 EXE

在本目录执行：

```powershell
.\build_exe.ps1
```

脚本优先通过 Windows Python Launcher 选择默认 Python 3，并要求
`requirements-dev.txt`中锁定的PyInstaller/pyserial版本；也可显式指定解释器：

```powershell
.\build_exe.ps1 -PythonExe C:\path\to\python.exe
```

脚本依次生成/审计 schema、运行 Python 测试并用 PyInstaller 构建，成功后输出
文件大小和SHA-256：

`tools/param_sync/dist/CoreParamSync.exe`
