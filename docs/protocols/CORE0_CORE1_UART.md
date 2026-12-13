# Core0 ↔ Core1 UART

飞机主控与副控之间唯一的有线链路，全双工，4 Mbps。两端 `project/code/comm/uartLinkProto.h/.c` 是 wire 定义的唯一来源，两份副本必须逐字节一致。

## 契约

- 单条全双工 UART 链路使用独立 TX/RX 并交叉，业务波特率由 `UART_LINK_BAUDRATE` 单点定义为 4 Mbps；不是单根数据线。
- STATUS使用自身8位递增序列和600ms专属新鲜度；其它帧不能替其中的Core2失联、Core2姿态故障、通用必需视觉故障、M2与信标事实续鲜。14字节STATUS携带`beaconCount/linkFlags/faultSource/faultClass`及非零Core1启动身份，其中`linkFlags bit7 (0x80)`独立表示Core2姿态故障，故障来源和类别只在`requiredVisionFault`有效时消费。STATUS必须先通过完整业务语义门：`LINK_OK`必置位、故障位与source/class严格一致，且无fresh信标事实时count和SEARCH位必须为0；语义非法帧不能绑定或续鲜，并立即令STATUS/MOTION进入fail-closed。在线绑定期间Core0只接受当前producer session，其它身份不能抢占；STATUS进入600ms离线栅栏后，任一语义合法且非零的session可重新绑定，包含单板冷启动回到低值或同值的情况。重绑先撤销旧STATUS/MOTION业务基线；STATUS建立身份后，非零MOTION仍必须等待同身份、wire序列前进的显式零MOTION完成安全fence。重复或旧零帧不能重锚序列，因而不能带活其后的历史非零运动。Core1发现Core0状态重建时也会撤销本地MOTION发送priming，使下一次非零请求先发零。stale后的非前进M2低帧只允许重锚wire序号，不提交业务事实或建立M2低电平基线；下一前进的真实低帧才使M2请求事实有效。信标、Core2失联、Core2姿态故障和必需视觉故障按独立STATUS有效性发布，不与M2基线耦合。`linkFlags` bit4/bit5/bit6分别发布正在寻灯/寻灯超时/信标事实有效；Core0本地信标语义seq只在`valid/count/searching/timeout`元组变化时递增，周期STATUS不制造新Policy事件。Core1规划seq停更或其携带的运行时超时到期会清字段和valid。模式2/3 LoRa请求绑定当前系统模式；启动、模式边沿、超时或重连后，Core0只以连续400ms真实新鲜低电平且Core2在线重新武装，陈旧/失联安全零不得冒充低电平。飞行中的模式2/3人工缓降不受KVM操控对象或其它链路状态门控。
- `core0 cm_7_0` 与 `core1 cm_7_0` 各自独占本端 UART、RX ISR、解析器和发送调度。
- RX ISR 只收字节；解码、状态转换、显示和发送均在前台。
- 主要消息族：心跳、按键/KVM、Core0 系统状态、Core0 pose、Core1 状态与 MOTION。
- C0POSE继续使用既有16字节长度、字段偏移和XOR校验。位置侧由`POSITION_NUMERIC_VALID/POSITION_FRESH`表达，heading侧由`HEADING_FRESH`独立表达：位置只消费跟踪/丢失状态及合法x/y，heading只消费本帧朝向新鲜、保护状态及合法yaw/置信度；任一侧不合格只清零本侧payload和flag，不得撤销另一侧。两端`uartLinkProto.h/.c`必须同批更新并保持逐字节一致。
- Core1分别复核位置范围和heading有限数/范围/置信度，并分别更新时间。每次可信`LAUNCHED`首态或`0→1`都以当时`(poseEpoch, seq32)`建立位置资格栅栏；边沿无可读pose身份时，之后首份pose也只能建立栅栏并刷新显示。后续首个wrap-aware前进且位置有效的新pose才放行Core1位姿依赖规划。未取得本架次资格时保留last-good显示但固定`WAIT_FIRST`，所有模式均不产生pose fault，Core1水平追踪输出保持为零；可信STATUS空窗只进入`LINK_BYPASS`，不得伪造下降沿，飞行中pose epoch改变则重新武装同一无限等待门。模式3既有LoRa人工运动链不消费该规划门，本次语义不改变该链。
- Core0状态中的`altReached`是飞行episode资格：表示已经到达CRUISE且尚未进入RAMP/正式缓降；CRUISE后的ToF短时HOLD保持该位，不能把它解释为每拍ToF健康。独立的ToF健康位仍负责告警和起飞前资格。
- 超时、旧启动身份、旧序列、非法长度/校验或非有限运动量必须 fail-closed；22字节MOTION还受 Core1 派发门与 Core0 消费门双重约束。
- KVM 的 route authority 在 Core0，租约与事件幂等语义在 Core1 router；显示状态不是控制授权来源。

## 修改入口

| 任务 | 必读 |
|---|---|
| 帧类型/长度/校验 | 两端 `uartLinkProto.h/.c` |
| 失链、状态、MOTION | 两端 `crossCoreLink.c/h` |
| KVM | Core0 `menu.c`、Core1 `core1KvmRouter.c/h` |
| 引脚/SCB/ISR | 两端 `pinMap.h`、ISR 文件、[PINOUT](../PINOUT.md) |

协议常量、字段偏移和帧长度不在本文复制；修改后以两端头文件与 codec 测试为准。

## 参数库与runtime扩展

Core1沿本链路向Core0转发低优先级库槽/runtime读取及五板SAVE/LOAD协调请求。库槽1～5与独立runtime由Core0同一Flash owner管理；既有STATUS、MOTION及其它控制帧长度不变。

读取与联合SAVE/LOAD不检查停车、模式、姿态、发车或运动状态，也不参与Core0起飞门。仍需校验链路、session/sequence、target、长度、owner boot、CRC、槽位和事务身份。真实跨板时序和读取期间重启尚未在实机上验证。
