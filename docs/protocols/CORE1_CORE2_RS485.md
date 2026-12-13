# Core1 ↔ Core2 RS-485

飞机与车模之间唯一的有线控制总线，半双工，1 Mbps 请求—应答。两端 `THVD1450_protocol.h/.c`、`chassisLinkProtocol.h` 与 `chassisLink.c/h` 是 wire 定义的唯一来源。

## 契约

- Core1 是唯一总线主；Core2 只在收到有效请求后应答，避免半双工碰撞。
- FOLLOW_485遥测中的模式2LoRa请求来自Core2真实新帧组合键状态机：连续新帧跨200ms确认后置位约700ms，覆盖至少三次Core1到Core0的200ms STATUS发布机会；Core1必须先排空本拍应答并更新该事实，再向Core0发布STATUS。
- 波特率由两端 `THVD1450_UART_BAUDRATE` 定义为 1 Mbps；帧层由头、长度、payload、校验和尾组成。
- Core1 周期发送 `MSG_COMMAND`；Core2 根据运行态应答 `MSG_TELEMETRY` 或 `MSG_LORA_MOTION`。
- Core1 发送完成后才释放 DE 并切回接收；不得靠固定延时猜测发送完成。
- Core2 对命令 freshness、ENABLE、ESTOP、LAUNCH 和控制源独立门控；失链不复用陈旧命令。
- Core2运行期姿态故障不撤销底盘授权，也不伪装为`ESTOP`。`MSG_TELEMETRY.status bit5 (0x20)`与`MSG_LORA_MOTION.flags bit1 (0x02)`独立上报明确的姿态数值/估算故障及持续成功读取同一旧序号；Core2至少保持700个1ms IMU样本，单次TryRead碰撞、短暂无新序号或正常调度抖动不置位。Core1转发该事实供Core0禁起飞或缓降。
- 运动命令虽以`float32`传输，但并非无限范围：Core1仅派发三轴绝对值小于200的规划量，Core2拒绝任一分量绝对值大于100的命令；合法命令进入底盘后仍按线速度10m/s、角速度50rad/s钳位，并在麦轮逆解算后按最大轮速统一归一化。Core1菜单范围不得跨越这些合法域后仍宣称可执行。
- 15字节命令及`float32 wz`字段保持不变。Core1只接受有效TRACK+C1/C3/C4、STARTUP+NONE及SEARCH+NONE；IDLE不得有效派发。规划端和cm7_0共同校验联合轴语义：SEARCH必须`vx/vy==0`，STARTUP必须`vy/wz==0`，TRACK+C1必须`wz==0`，未知`state/sourceId`或越权轴均使整份运动意图归零；仅SEARCH及TRACK+C3/C4允许非零`wz`。Core2对所有来源采用统一语义：有限且精确`wz==0`表示锁存当前航向并主动保持，`wz!=0`表示解除航向参考并按角速度旋转；不使用epsilon或新增RS-485 wire字段。
- Core1/Core2 端点、DIR 极性和消息副本必须成对修改。

## 修改入口

| 任务 | 必读 |
|---|---|
| 帧层/速率 | 两端 `THVD1450_protocol.h/.c` |
| payload 语义 | 两端 `chassisLinkProtocol.h`、`chassisLink.c/h` |
| 请求调度/安全门 | Core1/Core2 `app/core0Loop.c` |
| 物理端点 | [PINOUT](../PINOUT.md) |

车模无线只用于 Core2 本地模式；飞机与车模之间不得新增无线控制通道。

## 参数库与runtime扩展

Core1在既有1 Mbps主站请求—应答链路中以低优先级小块消息读取Core2库槽/runtime，并传递五板SAVE/LOAD协调请求；控制、心跳和安全状态始终优先，原控制载荷长度与语义不变。参数POLL必须匹配当前`requestId/target/reserved`，禁止把旧owner响应重标为新请求。

读取与联合SAVE/LOAD不检查四轮输出、停车、模式、发车或姿态，也不会锁车。参数请求仍遵守4 ms从站应答保护窗和10 ms控制命令优先级；目标离线、owner忙、身份/长度/CRC不匹配时拒绝。真实总线周转、高负载读取和掉线恢复尚未在实机上验证。
