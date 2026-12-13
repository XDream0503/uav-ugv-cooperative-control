# 飞跃雷区空地协同系统

悬停飞行器与不可离地的麦轮地面车通过短线缆连接，共同完成雷区赛题。飞行器负责全部环境感知：机载下视相机找地面红外信标，车顶相机找车体光学标志，前后两块观察板补盲区。地面车不带任何环境感知传感器，只接收有线链路传来的运动计划，靠编码器闭环执行。飞机与车之间不使用无线通信，无线只出现在车端的本地人工遥控模式。

系统由五个逻辑控制节点组成，共十颗 Cortex-M7，全部是 CYT4BB7（Infineon Traveo II Body High），每颗芯片内部是 `cm7_0` 与 `cm7_1` 两个 250 MHz 核。主飞控板集成 Core0 与 Core1，两块观察板分别是 Core3 与 Core4，底盘板是 Core2。另有一块 CoreT3 原始图像录制板作为开发工具，不参与比赛时的控制闭环。

## 五个节点各做什么

| 节点 | 核 | 职责 | 时基 |
| --- | --- | --- | --- |
| Core0 | cm7_0 | 飞控：IMU、ToF、光流、四旋翼电机、起降阶段协调、与 Core1 的 UART | 1 ms |
| Core0 | cm7_1 | 车体光学标志视觉、参数 Flash、IPS114 屏、五键、KVM 根菜单 | 逐帧 |
| Core1 | cm7_0 | Core0 UART、Core2 RS-485 主站、跨核计划执行桥 | 1 ms 心跳 |
| Core1 | cm7_1 | 下视红外信标视觉、三来源连续性、运动规划、Core3/Core4 两条专线、菜单与屏幕 | 10 ms |
| Core2 | cm7_0 | 麦轮底盘：电机 PWM、编码器、电流采样、底盘姿态、运行状态机、菜单与屏幕 | 500 µs 电流环 / 2 ms 速度环 |
| Core2 | cm7_1 | RS-485 与 LoRa 的 UART 接收，中断驱动 | 中断 |
| Core3 | cm7_0 | Core1 UART5 专线、wire codec、核间桥 | 10 ms |
| Core3 | cm7_1 | 后向相机、信标视觉、参数 WorkFlash、菜单、屏幕、RGB | 逐帧 |
| Core4 | cm7_0 | Core1 UART5 专线、wire codec、核间桥 | 10 ms |
| Core4 | cm7_1 | 前向相机、信标视觉、参数 WorkFlash、菜单、屏幕、RGB | 逐帧 |

```mermaid
flowchart TB
    subgraph FC["主飞控板"]
        C0A["Core0 cm7_0<br/>飞控 · 起降协调"]
        C0B["Core0 cm7_1<br/>车标视觉 · 菜单根"]
        C1A["Core1 cm7_0<br/>总线主站 · 计划派发"]
        C1B["Core1 cm7_1<br/>下视信标 · 连续性 · 规划"]
        C0B -->|"共享内存 位姿"| C0A
        C0A -->|"UART2/P10 4 Mbps"| C1A
        C1A -->|"共享内存"| C1B
    end

    OBS3["Core3 后向观察板<br/>信标视觉"]
    OBS4["Core4 前向观察板<br/>信标视觉"]
    OBS3 -->|"UART5/P02 4 Mbps"| C1B
    OBS4 -->|"UART6/P03 4 Mbps"| C1B

    CH["Core2 底盘板<br/>麦轮 · 编码器 · 电流"]
    C1A -->|"RS-485 1 Mbps"| CH
    C1A -->|"MOTION 帧"| C0A
    LORA["LoRa 遥控"] -.->|"模式 3"| CH
```

### Core0：飞控与车标视觉

`cm7_0` 是唯一的飞行执行核。它独占 IMU660RA、ToF 阵列、光流模块、四路 Servo PWM 和 UART2，负责姿态解算、串级 PID、混控输出和硬安全状态机。菜单、视觉和参数 Flash 全部在 `cm7_1`，两个核之间只通过共享内存快照交换事实，`cm7_0` 不直接调用 `cm7_1` 的任何函数。

`cm7_1` 跑 MT9V03X 相机，识别车顶的 `^` 形光学标志，输出相对误差与视觉速度；同时是参数 Flash 的唯一 owner、IPS114 与五键的唯一 owner，也是 KVM 的输入根。

### Core1：感知融合与运动规划

`cm7_1` 是本系统真正的大脑。它自己有一路下视红外相机，同时通过两条 4 Mbps 专线接收 Core3 和 Core4 的轨迹，把三路候选做统一几何变换后交给目标连续性仲裁，再由 `beaconNavigator` 整形为一份运动计划。

`cm7_0` 只做搬运：把 Core0 的状态收进来、把计划送出去，通过 RS-485 向底盘发命令，通过 UART 向 Core0 发 MOTION 帧。它不做任何规划决策，因此 Core1 的两个核之间也只需要单向共享内存快照。

Core1 不直接控制任何执行器。它输出的是速度意图，飞机和车各自解释。

### Core2：麦轮底盘

`cm7_0` 独占四路电机 PWM 与方向脚、四路编码器、电流采样 ADC、底盘 IMU、IPS114 和蜂鸣。电流环 500 µs 一次，速度环四分频到 2 ms，编码器采样与运动学更新都在速度环那一拍。`cm7_1` 只负责 RS-485 与 LoRa 的字节接收，通过共享内存把命令交给控制核。

底盘有三套运行模式：模式 1 与模式 2 跟随 RS-485 的计划，模式 3 使用本地 LoRa 人工遥控。失链时不保留最后一条命令，按当前安全状态转入本地兜底或停机。

### Core3 / Core4：观察板

两块板硬件相同，代码结构相同，只有安装几何与参数集独立。`cm7_0` 独占专线 UART、wire codec 和核间桥，`cm7_1` 独占相机、检测、tracker、参数 WorkFlash、KVM、屏幕和 RGB。

观察板只发布视觉事实和交互状态。它们没有 LAUNCH、ESTOP、系统模式或任何运动输出能力，即使视觉结果异常也不会让飞机或车动起来。

### CoreT3：图像录制

`coreT3_cyt4bb7` 采集 MT9V03X 的 188×120 gray8 原始帧，经 WiFi SPI 用逐飞助手摄像头协议发到 PC。它同时是 `openMorph` 视觉库的主副本。CoreT3 不参与生产控制，参数、菜单、安全状态机一概没有。

### 各核模块与公开入口

| 核 | 主要模块 | 关键公开入口 |
| --- | --- | --- |
| Core0 cm7_0 | `flight/`、`sensor/`、`comm/crossCoreLink` | `pidFlightControllerInit/Tick`、`altitudeHoldUpdate`、`flightSequenceStep`、`modeFlightSafetyTick`、`motorStopAll` |
| Core0 cm7_1 | `vision/`、`app/menu*`、`app/menuPersistence` | `imageInit/imageProcess`、`menuInit/menuPitTick/menuTick` |
| Core1 cm7_0 | `comm/crossCoreLink`、`comm/chassisLink`、`app/core1MotionTxFence` | `crossCoreLinkPoll`、`chassisLinkPoll` |
| Core1 cm7_1 | `vision/`、`planning/`、`comm/observerLinkCore1Endpoint`、`app/core1KvmRouter` | `beaconTargetContinuityStep`、`beaconNavigatorStep`、`core0PoseSupervisorUpdate` |
| Core2 cm7_0 | `control/`、`app/chassisMenu*` | `chassisApplicationStep`、`motorControl*`、`chassisParamsApply` |
| Core2 cm7_1 | `comm/chassisLink`、`comm/loraRemote`、`comm/loraNavControl` | `chassisLinkRxIrqHandler`、`loraRemotePoll` |
| Core3/4 cm7_0 | `comm/core3Link*`、`comm/core3CoreDataTransfer` | `core3LinkPoll`、`coreDataWrite/Read*` |
| Core3/4 cm7_1 | `vision/`、`app/core3VisionPipeline`、`app/core3KvmCore3` | `core3VisionPipelineStep`、`core3MenuTick` |

跨核调用的规则只有一条：调用方拿到的永远是 facade、DTO 或协议请求，不持有 owner 的内部 context，也不直接写可变全局。`motor.c`、`IMU.c`、`PID.c` 在六块板上同名，语义各不相同——Core0 的 `motor.c` 是四旋翼百分比油门，Core2 的是单轮底盘控制，两者不能互相套用。

## 控制闭环怎么串起来

赛题只有一个物理目标：地面信标。三路相机从不同视角看同一片场地，谁先看到就由谁提供轨迹，规划层把它们合成一份运动计划，计划同时驱动飞机和车。飞机的动力学是姿态，车的动力学是轮速，两者接收同一份速度意图，各自用不同的闭环执行。

### 飞控

姿态用四级级联，全部由同一个 1 ms 节拍分频得到。`PID_FLIGHT_CASCADE_DIV = 3`，相邻两级之间正好三倍关系：

| 环 | 周期 | 输入 → 输出 |
| --- | --- | --- |
| 角速度内环 | 1 ms | 角速度误差 → 三轴控制量 |
| 姿态角环 | 3 ms | 角度误差 → 目标角速度 |
| 偏航角环 | 3 ms | 偏航角误差 → 目标偏航角速度 |
| 水平速度环 | 9 ms | 速度误差 → 目标姿态角 |
| 位置环 | 27 ms | 位置误差 → 目标速度 |

同一到期拍里严格按「位置目标 → 速度内环 → 姿态角环」的顺序执行，避免用上一拍的旧参考算本拍输出。

```mermaid
flowchart LR
    IMU["IMU660RA"] --> AHRS["Mahony 六轴融合"]
    AHRS --> ANG["姿态角环 3 ms"]
    PLAN["MOTION 前馈<br/>速度指令微分"] --> ANG
    ANG --> RATE["角速度内环 1 ms"]
    IMU --> RATE
    RATE --> MIX["混控"]
    ALT["ToF 测高 + 光流测速"] --> AHL["定高环"]
    AHL --> MIX
    MIX --> ESC["四路 ESC"]
    ESC --> BODY["机体"]
    BODY --> IMU
```

默认增益：角度环 Kp 5.5（俯仰与横滚相同，无积分无微分），角速度环 Kp 3.8 / Ki 0.009 / Kd 14，积分限幅 5.5，偏航角速度环 Kp 15。基准油门 19%，允许区间 1%–85%。这些是源码默认值，实际飞行值存在板端 Flash 里，两者可以不同。

高度与水平速度都来自传感器。ToF 是双模块：VL53L1X 单点，33 ms 采样、33 ms 测距预算；VL53L8CX 是 8×8 分区阵列，60 Hz，轮询周期 8 ms，至少 6 个分区有效才算一次合格测距，单分区偏离中位数超过 120 mm 或 18% 会被剔除。硬量程 30–4000 mm，健康超时 200 ms，初始化超时 3000 ms，单拍高度变化超过 4000 mm/s 或小于 50 mm 视为无效。机体倾斜超过约 37°（`cos < 0.80`）时测距不可信，直接作废。

光流模块走 UART，19200 8N1，14 字节定长帧，给出双轴位移与积分时间。`velocityEstimator` 用卡尔曼滤波把光流位移与 IMU 去重力后的水平加速度融合：每 1 ms 用 IMU 做一次预测，收到光流帧时做一次校正。预测与校正分离的好处是光流帧率不稳时速度估计仍然连续。

车端的运动指令经 `motionFeedforwardDiff` 微分得到加速度前馈，并入俯仰与横滚目标角。这一项让飞机在车加速时提前倾斜，而不是等视觉误差累积后再反应。缓降时前馈历史会被撤销，避免旧加速度继续推动姿态。

`modeFlight` 独占姿态保护、PID 生命周期与停桨，`altitudeHold` 独占 ToF 失效保护。两者都不允许被上层直接改写内部状态。

### 起降状态机

起降由 `flightSequenceCoordinator` 统一管理，阶段是 `IDLE → WAIT → RAMP → CRUISE → DESCENDING → LANDED`。

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> WAIT: K5_LAUNCH 且发车门全开
    WAIT --> RAMP: 姿态安全 + ToF 健康
    RAMP --> CRUISE: 到达目标高度
    CRUISE --> DESCENDING: K5_STANDBY / 链路失效 / ToF failsafe
    RAMP --> DESCENDING: 高度异常
    DESCENDING --> LANDED: 触地
    LANDED --> IDLE: 复位
    WAIT --> IDLE: K5_STANDBY
```

它不是简单的状态机。每个外部事实——Core1 链路、视觉资格、ToF 健康、底盘姿态、LoRa 模式——各自保留独立的 `valid` / `age` / `seq`，Policy 只能读，不能把它们合成一个总 `valid`。这样做的原因是不同事实的失效速度差两个数量级：链路 600 ms 判失联，视觉 3 s 判陈旧，ToF 200 ms 判不健康，合成之后就没法区分「短暂抖动」和「真的坏了」。

触发位是一张掩码表，每个位对应一个明确的外部事件：

| 触发 | 含义 |
| --- | --- |
| `K5_LAUNCH` / `K5_STANDBY` | 按键发起起飞或待机 |
| `LORA_MODE3` / `LORA_MODE2` | 车端切到人工模式，飞机跟随缓降或保持 |
| `CORE1_LOST` / `CORE2_LOST` | 必要链路失效 |
| `REQUIRED_VISION_FAULT` | 任一必需视觉来源失效 |
| `TOF_FAILSAFE` | ToF 连续失效 |
| `CORE2_ATTITUDE_FAULT` | 底盘上报明确的姿态数值故障 |
| `POLICY_CUSTOM0..3` | 现场策略自定义位 |

拦截用 `CLAMP_*` 掩码：`SAFETY_STATE`、`TOF_RAMP`、`LANDING`、`POLICY_INVALID`、`REQUIRED_LINK`。任一被置位时按掩码拦发车或强制进缓降，而不是跳过安全状态机直接改输出。

进入 `CRUISE` 后 ToF 短时 `HOLD` 只冻结最后定高油门，水平控制与追灯继续；连续失效达到 3 s 才进 `RAMP`，撤销 `altReached`、归零运动并走既有缓降链。这样一次瞬时遮挡不会把飞机按下去。

姿态保护、必要链路缓降、人工缓降和 ToF failsafe 都会把原因锁存到 Core0 屏幕。K5 第一次只确认原因，第二次才允许重新发车。

### 三视野信标视觉

三块板的视觉流程相同，参数与安装几何各自独立。

```mermaid
flowchart LR
    CAM["MT9V03X 188×120"] --> BIN["二值化 / Canny"]
    BIN --> CC["连通域"]
    CC --> SEL["形状筛选"]
    SEL --> TRK["beaconTrack<br/>跨帧关联"]
    TRK --> GEO["按本板安装几何<br/>换算到车体系"]
    GEO --> TX["上送 Core1"]
```

检测有两种实现，可在参数里切换。BinaryCC 走固定阈值二值化（默认 40 / 255）加连通域，速度快，适合光照稳定的场地。Legacy Canny 走自适应阈值边缘检测（默认 150 / 200，阈值下限 5、上限 500）加轮廓几何，抗逆光更好但更吃算力。默认是 Legacy Canny。

相机曝光默认 300，可调范围 1–2000，步长 1 / 10。

所有通过过滤的候选全部进入 tracker，不在检测器和 tracker 之间做近中心去重。这一条对三个核必须一致，否则同一盏灯在不同板上会得到不同的轨迹身份，跨源接管时会误判成换灯。

tracker 维护跨帧身份，输出带 `trackId` 的轨迹。观察板最多同时发布 32 条轨迹，超出部分标记 `truncated`。边界上的目标用一条 18 字节的拒绝记录单独上报（状态字 bit12），不占普通轨迹配额，也不参与 `freshTotal` 统计——它是给连续性层判断「灯跑出视野」用的，不是候选。

### 目标连续性

三路来源（下视 C1、后向 C3、前向 C4）进入 `beaconTargetContinuity` 后做统一几何变换，然后按以下顺序仲裁：

1. 已锁定的 `source / session / trackId` 仍合格时硬保持，不因为别的来源报了更近的目标就换。
2. 精确身份消失后，立即用上一目标在车体系下的预测位置对**全部来源**重新评分，任一 fresh 候选同拍以满比例接管。
3. 只有全部来源都没有候选时才执行 EdgeHold 衰减，衰减到超时后转 `SEARCH`。

合法接管不插人工零帧。这是整个设计里最容易被写错的地方：如果换源时先输出一拍零速度再输出新速度，执行器会经历一次瞬停，飞机表现为点头，车表现为顿挫。所以只有协议、配置、标定、链路、相机或 pose 这类**安全身份**边沿才允许归零屏障，正常的目标切换不允许。

```mermaid
flowchart TB
    IN["三来源候选池<br/>C1 下视 / C3 后向 / C4 前向"] --> LOCK{"已锁定身份<br/>仍合格?"}
    LOCK -->|是| KEEP["硬保持<br/>不换源"]
    LOCK -->|否| SCORE["全来源按上一目标<br/>车体系预测位置评分"]
    SCORE --> ANY{"有 fresh 候选?"}
    ANY -->|是| TAKE["满比例接管<br/>不插零帧"]
    ANY -->|否| HOLD["EdgeHold 衰减"]
    HOLD -->|恢复| TAKE
    HOLD -->|超时| SEARCH["SEARCH<br/>纯 wz 旋转"]
    SEARCH -->|任一 fresh| TAKE
```

### 运动规划

规划层 `beaconNavigator` 把已资格化的连续性候选整形为一份 plan，状态是 `IDLE / TRACK / STARTUP_FORWARD / SEARCH`。

- `STARTUP_FORWARD` 用于起步，按 `planningFirstBeaconForwardSpeed` 把车带出静止，避免起步瞬间比例项过大。
- `TRACK` 用比例控制产生 vx / vy / wz。死区有迟滞（`planningDeadzoneEnterPx` / `planningDeadzoneExitPx`），加减速有限幅（`planningVxSlewPerS` 等），每个轴还配了跟踪微分器（`planningTdRvx` / `planningTdN`）求导，避免目标阶跃直接打到轮子上。
- `SEARCH` 在全部来源丢失时输出纯角速度旋转搜索（`planningSearchWz`），不前进。

三路来源各有自己的增益与符号：下视用 `planningKpVx/KpVy`，Core3 用 `core3PlanningKpVx/KpVy/KpWz`，Core4 用 `core4PlanningKpVx/KpVy/KpWz`。分开标定是因为三块板的安装角不同，同一个像素误差在不同视角下对应的实际位移不一样。

输出限幅分两层：规划器自己按 `planningVxMax/Min` 等钳一次，Core1 派发前再检查三轴绝对值是否小于 200。Core2 收到后还会拒绝任一分量大于 100 的命令。三道闸门看起来冗余，但它们各自守的是不同的事——规划器守物理合理性，派发守协议合法域，执行端守自己不被异常输入打坏。

### 底盘

```mermaid
flowchart LR
    RS["RS-485 运动命令"] --> GATE["链路 / 模式 / 有限数<br/>新鲜度 / 运行状态门"]
    LORA["LoRa 人工指令"] --> GATE
    GATE --> INV["麦轮逆解"]
    INV --> PID["四路速度环"]
    PID --> PWM["PWM + 方向脚"]
    PWM --> WH["车轮"]
    WH --> ENC["编码器"]
    ENC --> PID
```

底盘几何：轮半径 0.05 m，轴距 0.169 m，轮距 0.21 m，编码器 2385 脉冲/转。逆解把 (vx, vy, wz) 换成四轮线速度，再按最大轮速统一归一化——这一条保证斜向运动和旋转同时要求时不会因为某个轮子超速而失真。

编码器极性 FL `+1`、FR `−1`、BL `+1`、BR `−1`，写在 `configChassisPolarity.h`。BL/BR 的极性和编码器是伤人风险点，改动前必须核对实线。

角速度语义统一：命令里 `wz == 0` 表示锁存当前航向并主动保持，`wz != 0` 表示解除航向参考并按角速度旋转。不使用 epsilon，也不额外加 wire 字段。

模式 1 与模式 2 跟随 RS-485，模式 3 使用本地 LoRa 人工遥控。链路中断时按当前安全状态转入本地兜底或停机，不会保留最后一条运动命令继续跑。电流采样用于堵转与过流判断。

| 模式 | 命令来源 | 失链行为 |
| --- | --- | --- |
| 1 | RS-485 跟随 | 转本地兜底 |
| 2 | RS-485 跟随，飞机侧同步进入缓降 | 转本地兜底 |
| 3 | 本地 LoRa 人工遥控 | 停机 |

模式 2 的切换请求来自底盘的真实按键组合：连续新帧跨 200 ms 确认后置位约 700 ms，覆盖至少三次 Core1 到 Core0 的 200 ms STATUS 发布机会。Core1 必须先排空本拍应答并更新该事实，再向 Core0 发布 STATUS，否则飞机拿到的会是上一拍的旧模式。

底盘姿态异常**不**锁底盘。明确的数值或估算故障会通过独立的 telemetry 位上报 Core1，再由 Core0 决定地面禁起飞或飞行中缓降。这样做的理由是底盘自己并不知道飞机在不在飞，锁车可能让飞机失去追随目标，反而更危险。

## 有线链路

| 链路 | 端点 | 速率 | 介质 |
| --- | --- | --- | --- |
| Core0 ↔ Core1 | Core0 cm7_0 UART2/P10 ↔ Core1 cm7_0 UART1/P04 | 4 Mbps | 板内短线 |
| Core1 ↔ Core2 | Core1 cm7_0 UART4/P14_0、P14_1，DIR=P14_4 | 1 Mbps | THVD1450 RS-485，A/B 总线 |
| Core1 ↔ Core3 | Core1 cm7_1 UART5/P02 ↔ Core3 cm7_0 UART5/P02 | 4 Mbps | 专线 |
| Core1 ↔ Core4 | Core1 cm7_1 UART6/P03 ↔ Core4 cm7_0 UART5/P02 | 4 Mbps | 专线 |

四条链路都是定长帧加 CRC32，帧头错位时在下一帧重新同步。RX 中断只搬字节进环形缓冲，解析、状态转换、显示和发送全部在前台——这是硬约束，任何在 ISR 里做解码的写法都会让 4 Mbps 的链路抖动传到控制环。

主要帧长：Core0→Core1 的 STATUS 14 字节、MOTION 22 字节、C0POSE 16 字节，Core1→Core2 的命令 15 字节。

超时与新鲜度是分层的：

- Core0 侧 600 ms 收不到合法 STATUS 判 Core1 失联，进入受控缓降并锁存原因。
- MOTION 300 ms 无新帧即无效并喂零。
- 视觉帧陈旧 3 s 归零；目标丢失但帧仍新鲜时最多 3 s 使用外推误差找回，随后归零悬停。
- 观察板 600 ms 超时进入离线栅栏，重绑后必须重新取得配置、健康与完整规划快照，旧事实不能直接恢复。

MOTION 受双门约束：Core1 的派发门决定发不发，Core0 的消费门决定用不用。两道门都要求有限数、新鲜序列和合法范围，任一侧失败都归零。

协议字段级定义由各自的 `*Protocol.h` 持有，[docs/protocols](docs/protocols/README.md) 解释语义、超时和失效条件。

## 核内共享内存

每块双核板上，`cm7_0` 与 `cm7_1` 之间的共享区是固定地址的 DTO，不是 owner 的内部对象。调用方只能通过 `coreDataTransfer` facade 读写，不能直接碰全局变量。

| 板 | 地址 | 方向 | 语义 |
| --- | --- | --- | --- |
| Core0 | `0x28001000` | cm7_1 → cm7_0 | 视觉观测 |
| Core0 | `0x28001100` | cm7_0 → cm7_1 | 飞行快照 64 B |
| Core0 | `0x28001200` | cm7_1 → cm7_0 | 参数/命令事务 456 B |
| Core1 | `0x28001020` | cm7_0 → cm7_1 | Core0 位姿，位置与朝向独立标志 |
| Core1 | `0x28001100` | cm7_1 → cm7_0 | plan 64 B |
| Core2 | `0x28001000` | cm7_1 → cm7_0 | 通信到控制 64 B |
| Core2 | `0x28001100` | cm7_0 → cm7_1 | 控制到通信 40 B |
| Core3/4 | `0x28001000` | cm7_0 → cm7_1 | 链路状态与配置 |
| Core3/4 | `0x28001400` | cm7_0 → cm7_1 | KVM 下行队列 4 槽 |
| Core3/4 | `0x28001800` | cm7_1 → cm7_0 | KVM 上行 ACK 4 槽 |
| Core3/4 | `0x28002000` | cm7_1 → cm7_0 | 视觉、规划、健康 |

发布代数不统一，必须按下表选对应入口：

- **generation + confirm 事务**：写方先置 BUSY，写完 Clean DCache，再置 READY 并更新尾序号；读方前后各读一次序号，一致才接受。
- **两次读取比较**：用于小结构，读方连读两次比对，不引入写方握手。
- **普通快照**：一次 memcpy 加 cache 维护，适用于单向、低频、可容忍偶发重读的区域。

TryRead 失败不得把 last-good 快照伪装成全零。读碰撞、非法 wire、旧序号和配置不一致都必须当作「这一拍没数据」，而不是「数据是零」。

参数邮箱是唯一有双向请求/响应语义的区域：request 在 `0x28001C00`、response 在 `0x28001E00`，每半区 0x200 字节，最大数据 448 B。帧里带 magic、ABI、producer boot generation、sequence、transaction ID、offset、CRC、operation、slot、target 和状态。

## 目录结构

```
core0_cyt4bb7/            主飞控板：飞控 + 车标视觉 + 菜单
  libraries/              逐飞 CYT4BB 库（本板实际用到的设备）
  project/
    code/
      app/                调度、菜单、参数同步服务
      comm/               板间链路、跨核链路、参数邮箱
      config/             引脚、飞控参数、时序分频
      flight/             IMU、Mahony、PID、混控、定高、起降协调
      sensor/             ToF 阵列、光流、速度估计
      util/               滤波、CRC、施密特、参数槽
      vision/             图像、二值连通域、Canny、轮廓
    user/                 两个核的入口与中断向量
    iar/project_config/   两个 EWP
core1_cyt4bb7/            副板：下视信标 + 连续性 + 规划 + 总线主站
core2_cyt4bb7/            底盘板：麦轮、编码器、电流、LoRa
core3_cyt4bb7/            后向观察板
core4_cyt4bb7/            前向观察板
coreT3_cyt4bb7/           原始图像录制板与 openMorph 视觉库
docs/                     架构、协议、引脚、参数、构建、诊断
tools/                    主机侧测试、视觉回放、麦轮仿真、现场诊断
hardware/                 硬件登记
third_party/              依赖锁定清单
```

六块板各自带一份 `libraries/`，不是共享一份。原因是每块板的 `zf_common_headfile.h` 只包含本板实际用到的设备头，把六份合成一份会让没接的设备也参与编译。库文件之间的同名副本关系登记在 [docs/LIBRARY_VERSIONS.md](docs/LIBRARY_VERSIONS.md)。

每个板目录下都有 `PROJECT.md`（owner 与公开 API）、`ARCHITECTURE.md`（核内时序）、`INTERACTION.md`（跨板交互），改代码前先读这三个。

## 参数与持久化

五块生产板各有一套参数，存在各自的 Flash 槽里。存储模型是「五槽库 + 独立 runtime」：

| 页面 | 用途 |
| --- | --- |
| 0–9 | 库槽 1–5，双银行 |
| 10–11 | 库槽 selector journal |
| 12–13 | Core1 协调事务日志 |
| 14–15 | runtime 双银行 |
| 16–17 | runtime selector journal |

启动只从 runtime 恢复，库槽不会自行覆盖 runtime。空库槽保持 `EMPTY`，不会自动写入源码默认值。

写入流程是两阶段提交：先写非当前 bank，执行 DCache Clean、尾部填充和写后回读，再用 CRC 校验通过的 selector 提交。selector 或数据损坏时按已记录的事务状态恢复或 fail-closed，不把读取碰撞解释成空数据。

跨板 SAVE/LOAD 由 Core1 协调，五块板同时参与：

- `SAVE`：锁定五板 live 快照，分别写入同号库槽，runtime 不变。
- `LOAD`：先验证五板槽完整一致，再提交五板 runtime，并调用各板既有 apply facade。
- `INSPECT_LIBRARY`：只读检查，复用五板 `READ_META`，不进入锁定、prepare、commit、apply 或恢复日志。

槽状态五个取值：`FULL` 表示五板同号槽均有效且 transaction 一致，`EMPTY` 表示五板均空，混合是 `PARTIAL`，损坏或身份不一致是 `INVALID`，链路或读取失败是 `UNAVAILABLE`。`INVALID` 槽禁止 LOAD，但允许 SAVE 写入另一银行覆盖修复。

当前 blob 版本：

| 目标 | 版本 | 逻辑尺寸 | owner |
| --- | --- | --- | --- |
| Core0 | v42 | 参数 420 B，blob 648 B | cm7_1 `menuPersistence` |
| Core1 | v48 | 参数 324 B，blob 340 B | cm7_1 `visionParamsPersistence` |
| Core2 | v9 | 参数 160 B，blob 176 B | cm7_0 `chassisParamsPersistence` |
| Core3 | v8 `C3VP` | blob 38 B | cm7_1 `core3VisionParamsPersistence` |
| Core4 | v2 `C4VP` | blob 38 B | cm7_1 `core4VisionParamsPersistence` |

Core1 v48 引入了 schema epoch，页 18/19 存双副本。两份都缺失或版本不匹配时先擦除并确认页 0–17 为空，再建立 v48 默认 runtime，因此 v47 及更早的库槽和未完成事务会被明确丢弃，不会留下表面有效但实际不可 LOAD 的槽。

PC 侧通过 Core1 下载器 UART0 读取，1 Mbps、COBS、协议 v2，能力位 `READ | LIBRARY_RUNTIME_SPLIT = 0x05`，不宣告写能力。工具在 `tools/param_sync/`，一次导出五槽加 runtime 共六套 CSV。

源码默认值同步只改本地源码，不经串口写 Flash。默认值进板端仍需重新编译烧录；已有合法 runtime 会继续作为启动源。机制说明见 [docs/PARAMS_PERSISTENCE.md](docs/PARAMS_PERSISTENCE.md)。

关键参数分几组，默认值在各自 `config/` 头里：

| 组 | 位置 | 说明 |
| --- | --- | --- |
| 飞控增益 | `core0/config/configFlightControlDefaults.h` | 角度环、角速度环、偏航环增益，基准油门与上下限 |
| 飞控时序 | `core0/config/configFlightTiming.h` | 1/3/9/27 ms 级联分频 |
| 定高 | `core0/config/configAltitudeTof.h` | 采样周期、分区有效数、离群门限、健康超时 |
| 车标视觉 | `core0/config/configVision.h` | 检测模式、阈值、曝光、目标尺寸 |
| 信标视觉 | `core1/config/configBeaconDetect.h` | 检测模式、二值/Canny 阈值、曝光、尺寸筛选 |
| 规划 | `core1` 视觉参数 blob | 三来源增益与符号、限幅、加减速、死区、TD、搜索角速度 |
| 底盘几何 | `core2/config/configChassisPhysical.h` | 轮半径、轴距、轮距、编码器分辨率 |
| 底盘极性 | `core2/config/configChassisPolarity.h` | 四轮编码器方向与电机方向 |
| 底盘 PID | `core2/config/configChassisPidDefaults.h` | 速度环、电流环增益 |

改增益走菜单热应用，不重新编译；改分组结构、字段顺序或 blob 长度要同时改默认值、blob 版本、sanitize、apply 和 consumer 全链，并升版本号。

## 菜单与 KVM

五块板都有 IPS114 屏和按键，菜单共用一套模型与渲染。页面流转是 `HOME → PAGE_LIST → OPTION_LIST → EDIT`，另有从 HOME 直接进入的 `THRESH_EDIT`。

按键语义只有两种：`SHORT` 在稳定释放后形成，`LONG` 达到安全时长即形成。不预发短按，也不跨断链、初始化或反馈页重放陈旧事件。ACK 表示业务动作已提交，不等待 LCD 绘制完成。

颜色只有一个维度：外框绿表示本屏是实际 KVM owner，外框红表示其他核是 owner，外框黄表示无 owner、待确认、资格失效或必要链路不成立。同一普通事实只由一个元件表达，只有安全与失链这类事实允许屏幕、RGB、蜂鸣冗余。

输入根 owner 在 Core0。Core1/Core3/Core4 通过 route / session / lease / event / ACK 契约接收语义按键，也就是 KVM。

观察板链路在线**不等于** KVM 有权限。Core1 还要求协议兼容与 KVM/MENU_STATUS 双能力，失配时同一拍撤销 route、lease 和 owner，在途事件以 `NO_LEASE` 终结，不得伪装成 peer restart。恢复完整 HELLO 后旧缓存和租约不复活，必须收到新的 CONTROL 才能重新取得 owner。

`desiredTarget` 从一块板切到另一块合法核心时，旧目标立即中止当前页并回 HOME：复位页面、选项、滚动和阈值选择，结束反馈并丢弃残留按键。不自动保存，不擦 Flash，已热应用的 RAM 值和已完成保存保持不变。

## 编译与烧录

需要 IAR Embedded Workbench for Arm 9.40.1，对应命令行 `IarBuild.exe` 9.2.2.10770。`core*_cyt4bb7/libraries/sdk/` 是 Infineon 官方 SDK，不在仓库内，按 [third_party/README.md](third_party/README.md) 恢复依赖后再编译：

```powershell
pwsh -File tools/bootstrap_deps.ps1
```

脚本只接受哈希匹配的本地包，不覆盖已有且内容不同的文件。

仓库共 6 个目标、12 个 EWP。Core3/Core4 的每个 EWP 额外有 Release 配置，因此是 16 个「EWP × 配置」构建单元。

| 目标 | cm7_0 | cm7_1 | 配置 |
| --- | --- | --- | --- |
| Core0 | `core0_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp` | 同目录 `cyt4bb7_cm_7_1.ewp` | Debug |
| Core1 | `core1_cyt4bb7/project/iar/project_config/` | 同目录 | Debug |
| Core2 | `core2_cyt4bb7/project/iar/project_config/` | 同目录 | Debug |
| Core3 | `core3_cyt4bb7/project/iar/project_config/` | 同目录 | Debug、Release |
| Core4 | `core4_cyt4bb7/project/iar/project_config/` | 同目录 | Debug、Release |
| CoreT3 | `coreT3_cyt4bb7/project/iar/project_config/` | 同目录 | Debug |

`cm7_1` 工程带 `cm7_0` 的前置构建关系，所以 9 个顶层 `-make` 入口就能覆盖全部 16 个构建单元。

每块 CYT4BB7 的两个核一起下载，不单独交付某一个核。烧录顺序是 Core3、Core4、Core2、Core1、Core0，CoreT3 单独处理。

上电前拆桨、底盘架空、动力电源断开。首次烧录或参数版本变化时按各目标 `PROJECT.md` 执行 Flash 初始化或恢复默认，再重新上电确认参数载入成功。启动后先看屏幕和状态灯是否正常、有无失联锁存、传感器数据是否有限且方向正确，再接动力负载验证急停与执行器零输出。完整流程见 [docs/BUILD_AND_FLASH.md](docs/BUILD_AND_FLASH.md)。

## 主机侧测试与工具

`tools/tests/` 下有 49 个 C 用例和 9 个 `run_*.ps1` 驱动脚本，另有 12 个源码级静态检查脚本。用例直接编译目标源码，用 `tools/tests/fakes/` 里的桩头文件替代逐飞驱动，因此不需要硬件，gcc 与 clang 都能跑。

覆盖范围包括：起降状态机与自定义策略、三来源目标连续性、位姿依赖规划、观察板链路协议、参数槽存储、参数同步网关、KVM 序列、共享内存事务、底盘航向控制与参数版本迁移。

| 任务 | 入口 |
| --- | --- |
| 主机侧回归 | `tools/tests/` |
| 视觉回放 | `tools/vision_sim/` |
| 麦轮运动学仿真 | `tools/mecanum_sim/` |
| 光流、RS-485 现场诊断 | `tools/optical_flow_tool/`、`tools/rs485_test/` |
| 原始图像录制 | `tools/vision_frame_recorder/` |
| 参数同步读取 | `tools/param_sync/` |

视觉回放可以直接编译各核的生产视觉源码，用合成场景或录制的实拍帧跑，用来确认算法在给定输入上的输出与固件一致。回放得到的候选数不等于识别精度。

CI 做两件事：校验 12 个 EWP 的源码清单与实际文件一致（Infineon SDK 不参与），以及编译运行其中 7 组主机测试。

## 常见改动怎么做

| 想做的事 | 要改的地方 | 不能忘的事 |
| --- | --- | --- |
| 调飞行手感 | 菜单里的角度环 / 角速度环增益 | 改完先悬停确认，再进闭环；源码默认值不改也能飞，改源码要重烧 |
| 调底盘速度环 | 菜单里的速度环 / 电流环增益 | 改速度环分频后必须重新整定，分频变了等效积分时间也变了 |
| 换相机曝光或检测模式 | 各板视觉参数页 | 三块板要分别设；检测模式不一致会让跨源轨迹身份对不上 |
| 加一个飞控参数 | `flightParams` 结构 + 默认值 + sanitize + apply + blob 版本 | 五处必须同批改，漏一处就是静默读错 |
| 加一条板间帧 | 两端 `*Protocol.h` + codec + 静态断言 + 协议文档 | 两份副本必须逐字节一致；改完两端一起构建 |
| 加一路视觉来源 | 观察板 endpoint、Core1 三来源池、规划增益组 | 新来源要有独立的 sourceId、配置身份和 KVM 资格，不能复用现有 endpoint |
| 换底盘电机或编码器 | `configChassisPhysical.h`、极性头、PID 默认值 | 先架空车轮低占空比确认转向，再接负载 |
| 加一个新核的菜单页 | `menuModel.c::menuBuildPages()` + 渲染 + `INTERACTION.md` | 页面注册以模型为准，不要在渲染层判断页面 |

## 故障排查

屏幕上的状态字和提示直接对应代码里的枚举，先看屏幕再看日志。

| 现象 | 含义 | 处理 |
| --- | --- | --- |
| 标题 `IMUFAIL`、红灯 | IMU 初始化失败，已停桨挂起 | 查 IMU 供电与 SPI/IIC 连线，重新上电 |
| 标题 `PROTECT`、红灯 | 姿态越界已进保护态并停机 | 放平后按 K5 两次：第一次确认原因，第二次才允许重新发车 |
| 标题 `WAIT`、黄灯 | 跨核握手未完成或系统不在 HOME 阶段 | 等 `cm71Ready` 置位；长时间不置位查 `cm7_1` 是否卡在初始化 |
| 启动阶段显示 `TOF INIT` | ToF 在完整复位与重试中，按键被忽略 | 正常现象，3 s 截止后进入失败汇总；反复出现查 ToF 供电与 IIC |
| `CAM FAIL` | 相机初始化失败 | 查相机排线与 PCLK/VSYNC，重新上电 |
| 参数页显示 `UNAVAILABLE` | 五板里有板读不到 | 查对应链路；链路恢复后重新进页面触发一次只读检查 |
| 参数页显示 `INVALID` | 槽内容损坏或 transaction 不一致 | 该槽禁止 LOAD，用 SAVE 写入另一银行覆盖修复 |
| 参数值显示 `OVERFLOW` | 数值超出 15 字符定宽槽的可表示范围 | 缩小范围或改显示精度，不要靠取模截高位 |
| 底盘不动但链路正常 | 命令没通过运行状态门 | 看底盘屏的模式与 `FOLLOW_485` 状态；模式 3 下 RS-485 命令不生效 |
| 飞机在 `CRUISE` 掉高 | ToF 短时 HOLD 冻结了定高油门 | 连续失效到 3 s 会进 `RAMP`，属于预期行为；频繁出现查 ToF 视场遮挡 |
| KVM 切不过去 | 目标板缺 KVM/MENU_STATUS 能力或租约失效 | 看边框颜色：黄表示无 owner；确认协议 major/minor 与能力位 |

## 安全

这是一个竞赛原型，不是经过认证的飞行器或车辆系统。首次构建、烧录和上电应由熟悉嵌入式与动力设备的人完成。

改动执行器相关代码前先读 [SAFETY.md](SAFETY.md)。BL/BR 编码器与极性是伤人风险点，修改前核对 `configChassisPolarity.h`、实线与低功率测试。

调试飞机时先拆桨，测试底盘时让车轮离地并固定车体。保留可直接断开动力电源的物理手段，不把软件停机或无线链路当作唯一急停。

已知边界见 [KNOWN_LIMITATIONS.md](KNOWN_LIMITATIONS.md)。

## 许可

工程自有固件源码以 GPL-3.0-or-later 发布，第三方组件与逐飞库的许可分别见 [LICENSES](LICENSES/) 与 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
