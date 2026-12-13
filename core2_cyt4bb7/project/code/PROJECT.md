# Core2 麦轮底盘

麦轮车底盘。`cm_7_0` 负责实时控制和人机界面，`cm_7_1` 负责 RS-485/LoRa 通信。本文给出 owner、公开入口、失效语义和验证入口；周期细节见 [ARCHITECTURE.md](ARCHITECTURE.md)，操作见 [INTERACTION.md](INTERACTION.md)。

## 事实来源

- 运行行为以当前 C/H、IAR 工程和调用链为准。
- wire 格式以 codec/协议头及 [Core1↔Core2 协议](../../../docs/protocols/CORE1_CORE2_RS485.md) 为准。
- 引脚和外设端点以 [`config/pinMap.h`](config/pinMap.h) 与 [PINOUT](../../../docs/PINOUT.md) 为准。
- 默认值以 `config/config*.h` 为准；本文不复制默认值。

相关文件：`app/core0Loop.c`、`app/core1Loop.c`、`control/chassisApplication.c`、`control/motorControl.c`、`comm/chassisLink.c`、`comm/loraRemote.c`、`comm/coreDataTransfer.c`、`config/chassisParams*.c`。

## 本文不涉及

本文不定义协议字节、参数默认值和板端接线。跨板内容从 [docs/README](../../../docs/README.md) 进入。

## 任务路由

| 任务 | owner / facade | 运行入口 | 必读 | 验证入口 |
| --- | --- | --- | --- | --- |
| 底盘运动学 | `chassisApplication*`、`chassisMecanum*` | `pitProcess0` | 本文、ARCHITECTURE | `tools/mecanum_sim/` |
| 电机级联与失控保护 | `motorControl*`；底层 `motor*` | `pitProcess0` 500µs | ARCHITECTURE | 静止架空轮、再实车 |
| RS-485 跟随 | `chassisLink*` | cm7_1 poll；cm7_0 mirror | 协议文档、ARCHITECTURE | `tools/rs485_test/` |
| LoRa / NAV | `loraRemote*`、`loraNavControl*` | cm7_1 RX；cm7_0控制 | INTERACTION | 遥控、录制/回放矩阵 |
| 双核共享内存 | `coreDataRead/Write*` | 两核前台 | [SHARED_MEMORY](../../../docs/protocols/SHARED_MEMORY.md) | magic/单核复位/断线 |
| 菜单、五槽参数库、runtime与Flash读取 | `chassisMenu*`、`chassisParams*`、同步owner | cm7_0前台 | INTERACTION、[PARAMS](../../../docs/PARAMS_PERSISTENCE.md) | 五槽A/B、runtime A/B、联合SAVE/LOAD、重启、坏CRC |
| 编译期调参 | `tuneMode*` | `CORE2_BUILD_TUNE` | INTERACTION | IPS114本地观测 + 架空轮 |

## 核分工与 owner

| 资源 | owner | 约束 |
|---|---|---|
| 500µs控制、PWM、编码器、电流、IMU | `cm_7_0` | 只有控制核写执行器；外部模块走 `motorControl` / `chassisApplication` |
| IPS114、5键、^灯条、蜂鸣 | `cm_7_0` | `chassisMenu`拥有屏；`lightStrip`拥有^灯条PWM；`buzzerTick`是 BEEP 唯一写者 |
| RS-485 UART4、LoRa UART1 | `cm_7_1`（生产态） | ISR只入软件缓冲；解析和发送在前台 |
| 双核传输区 | `coreDataTransfer` | 单写者；magic/seq；Clean/Invalidate；缓存操作不进500µs ISR |

调参固件是例外：真实 UART 实现可编入 `cm_7_0` 以做物理层验证。该例外由 `CORE2_BUILD_MODE` 编译门控制，不能带入生产路径。

## 公开 facade

| 能力 | 公开头 / API |
|---|---|
| 核入口 | `app/core0Loop.h`：`processInit`、`pitProcess0/1`、`whileProcess`、`carModeIsStandalone`、`carGetRunState` |
| 底盘命令 | `control/chassisApplication.h`：`Init`、`Stop`、`ApplyCommand*`、`ApplyReplayWheelTarget`、`UpdateFeedback`、`YawRateTick` |
| 电机控制 | `control/motorControl.h`：目标、反馈、各环 tick、`Output`、`StopAll`、失控查询/清除 |
| RS-485状态 | `comm/chassisLink.h`：`GetCommand`、`CommandReceived`、`IsAlive`、`GetCore0Alive` |
| LoRa状态 | `comm/loraRemote.h`：链路/解锁/运动/按键边沿 getter；`loraNavControl.h`：状态机入口 |
| 双核快照 | `comm/coreDataTransfer.h`：`coreDataRead/WriteCommToControl`、`coreDataRead/WriteControlToComm` |
| 参数 | `config/chassisParams.h`：defaults、sanitize、flash load/save/erase |

禁止建议业务调用 `*Internal.h`、owner context、可写全局或厂商 DTO。诊断读取 `motorControlData` 等可写全局不等于获得写权限。

## 输入、输出与失效语义

### 输入

- Core1 每 10ms 发来的 RS-485 命令、系统源位、使能/急停/发车和蜂鸣意图。
- LoRa 原始摇杆、锁/解锁、S3/S4 事件。
- 编码器、电流和陀螺反馈。
- Flash 中的 `chassisParams` blob。

### 输出

- 四轮 PWM；车载蜂鸣和^灯条；IPS114状态。
- 对 Core1 的遥测或 LoRa motion 应答。
- 双核 `commToControl` / `controlToComm` 快照。

### 失效

- RS-485命令超过500ms判失活；先进入 `WAIT_LINK` 全停，累计到 `AG_CAR_RS485_WAIT_MS` 后进入 `MODE4` 本地LoRa兜底。链路恢复后重新按源位决策，不锁存MODE4。
- `FOLLOW_485` 只有 `ENABLE=1 && ESTOP=0 && LAUNCH=1` 才允许输出；任一条件失败同拍 `motorControlStopAll`。
- `FOLLOW_485`与LoRa的主2ms驱动拍统一在应用运动命令前刷新本拍IMU/编码器反馈。运行期姿态故障不撤销底盘授权：yaw数据不健康时清当前yaw修正，合法平移/旋转前馈继续；独立故障位保持并经Core1上报Core0。
- LoRa超时或本地锁定由 LoRa/NAV owner 清目标并停机。
- 所有运动owner统一按有限且精确的`wz`语义运行：`wz==0`锁存当前相对yaw并用纯P航向外环生成角速度目标，`wz!=0`解除航向参考并保留旋转前馈及角速度内环；非零转零在切换当下就地锁存。
- 六轴Mahony使用车体“前、左、上”坐标与1ms更新，上电需先由0.5g~1.5g有效重力样本完成roll/pitch对准。运行期有限加速度模长越界只暂停加速度校正并继续陀螺积分；明确的非有限值、队列溢出、姿态数值异常或持续成功读取同一旧序号置独立故障事实，但均不作为底盘停车条件。单次TryRead碰撞、短暂无新序号和正常调度抖动不置该事实。本解算只校正roll/pitch，不宣称长期绝对航向。
- 任一轮输出持续饱和达到失控阈值后持久锁车；只能复位或 HOME K5 长按人工清锁，`motorControlInit` 不得顺带清除。
- 共享内存 magic 未就绪时不应用；事件用单调 seq 交付，禁止跨核 read-and-clear。
- Flash值必须过版本/长度/CRC和 sanitize；不可信值不能直达控制器。

## 构建与验证

- IAR：`project/iar/project_config/cyt4bb7_cm_7_0.ewp` 与 `cyt4bb7_cm_7_1.ewp`。
- 生产固件必须同时构建并烧录两核；`cm_7_1`不是可省略的空核。
- 运动学分析可使用`tools/mecanum_sim/`，RS-485现场诊断可使用`tools/rs485_test/`；随后按[INTERACTION.md](INTERACTION.md)做等待、发车、断线、LoRa/NAV、失控锁和重启持久化复验。
- 修改 `.c/.h` 后按 `source-integration` 同步两个EWP和`.clangd`；本文档批次不修改构建配置。
