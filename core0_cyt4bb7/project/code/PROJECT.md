# Core0 主控板

飞机主控板。`cm_7_0` 跑飞控、安全状态机和四旋翼输出，`cm_7_1` 跑追车视觉、菜单和参数 Flash。核内时序见 [ARCHITECTURE.md](ARCHITECTURE.md)，人机交互见 [INTERACTION.md](INTERACTION.md)。

## 事实来源

本文是 Core0 的导航入口，不复制默认值和协议字段。行为以当前源码、公开头、codec 和 IAR 工程为准。

- 运行入口：`project/user/main_cm7_0.c`、`main_cm7_1.c`、两份 ISR 文件。
- 调度：`app/core0Loop.c`、`app/core1Loop.c`。
- 公开边界：`app/*.h`、`flight/*.h`、`sensor/*.h`、`comm/*.h`、`vision/image.h`。
- 构建：`project/iar/project_config/cyt4bb7_cm_7_0.ewp`、`cyt4bb7_cm_7_1.ewp`。

## 本文不涉及

- Wire 字节、帧型和值域属于 [Core0↔Core1 UART](../../../docs/protocols/CORE0_CORE1_UART.md)。
- 共享区布局属于 [共享内存协议](../../../docs/protocols/SHARED_MEMORY.md)。
- 引脚、UART/SCB/SPI/IRQ 属于 [PINOUT](../../../docs/PINOUT.md)。
- 默认值和 Flash 布局属于 `config/` 源码，存储模型见 [PARAMS_PERSISTENCE](../../../docs/PARAMS_PERSISTENCE.md)。

## 任务路由

| 任务 | owner / facade | 运行入口 | 必读 | 验证入口 |
| --- | --- | --- | --- | --- |
| 飞控、姿态、混控、电机 | cm_7_0：`pidFlightController*`、`motor*` | `core0Loop::pitProcess0/1` | [ARCHITECTURE](ARCHITECTURE.md) | 两个 IAR EWP；源码审查与板端飞行矩阵 |
| ToF 定高与起飞/缓降 | cm_7_0：`altitudeHold*`硬失效owner；`flightSequence*`行为唯一owner | `core0Loop::whileProcess` | [SYSTEM_ARCHITECTURE](../../../docs/SYSTEM_ARCHITECTURE.md) | `tools/tests/flight_sequence_*` + 发车/断联/ToF板端矩阵 |
| 光流与水平速度 | cm_7_0：`opticalFlow*`、`velocityEstimator*` | PIT 预测 + 前台校正 | ARCHITECTURE | 源码审查、两个 IAR EWP与板端速度观测 |
| 灯板视觉 | cm_7_1：`image*`、`openMorph` public API | `core1Loop::whileProcess` | [INTERACTION](INTERACTION.md) | `tools/vision_sim/run_core0_visual_pipeline_regression.py` |
| 菜单、按键、IPS114 | cm_7_1：`menuInit/menuPitTick/menuTick` | PIT_CH2 + 前台 | [INTERACTION](INTERACTION.md) | 源码审查 + cm_7_1 IAR + 板端交互 |
| 五槽参数库、runtime与Flash读取 | cm_7_1 menu/persistence owner；cm_7_0同步consumer | `menuInit`、`Param Slots`、参数snapshot、同步邮箱 | [PARAMS_PERSISTENCE](../../../docs/PARAMS_PERSISTENCE.md) | 五槽A/B、runtime A/B、联合SAVE/LOAD、重启、坏CRC |
| Core0↔Core1 通信 | cm_7_0：`crossCoreLink*` | UART2 ISR + 前台 poll | [UART 协议](../../../docs/protocols/CORE0_CORE1_UART.md) | 两端源码审查 + 双核IAR + 板端链路 |
| 双核共享区 | `coreDataWrite/Read*` 单向 API | 两核前台 | [共享内存协议](../../../docs/protocols/SHARED_MEMORY.md) | 结构断言 + 双核 IAR |

## 目标卡

| 子核 | 当前职责 | 独占硬件 |
|---|---|---|
| `cm_7_0` | IMU、ToF、光流/KF、飞控、安全状态、四旋翼输出、Core1 板间 UART、底层断言文本 | 四路 Servo PWM、IMU、ToF、UPixels、UART2 |
| `cm_7_1` | MT9V03X 灯板视觉、IPS114、五按键、菜单、Flash 参数、视觉/参数 snapshot | 相机、屏、按键、参数 Flash |

`motor.c/h`、`IMU.c/h`、`PID.c/h` 与 Core2 同名但语义不同，禁止跨核套用。Core0 的 `motor.c` 是四旋翼百分比油门 owner；Core2 是单轮底盘控制。

## 公开 API 边界

| 能力 | 推荐公开入口 | 禁止绕过 |
|---|---|---|
| 飞控输入 | `pidFlightControllerSetGuidanceCommand`同拍批量提交；旧单项setter仅兼容 | 直接写`pidFlight`或在调用层二次仲裁 |
| 飞控生命周期 | `pidFlightControllerInit/Stop/SetEnabled/Tick` | 在别处直接写 PWM 或复制混控 |
| 电机 | owner 内 `motorSetThrottlePercent`；安全停机 `motorStopAll` | 厂商 PWM DTO、Core2 `motor` 语义 |
| 定高 | `altitudeHoldSetTargetMm/SetControlEnabled/Update/IsHealthy` | 直接访问 ToF driver 状态 |
| 起降行为 | `flightSequenceInit/ApplyParams/Step/Reset`；现场策略只改`flightSequencePolicy.c` | 调用旧时序API、在`core0Loop`解释触发/阶段/最终门 |
| 速度估计 | `velocityEstimatorPredictTick/Update/Get/IsValid` | 第二消费者再次 `opticalFlowPoll` |
| 视觉 | `imageInit/imageProcess` 和 `imageApply*`/template API | `om_*_internal.h`、DMA 临时缓冲 |
| UI | `menuInit/menuPitTick/menuTick` | 从调度层改 menu internal 状态 |
| 板间 UART | `crossCoreLinkInit/Pit1ms/Poll/RxIrqHandler` 及 getters/setters | 业务层直接拼 wire frame |
| 双核交换 | `coreDataWrite/Read*` | 直接读写共享区全局、遗漏 DCache |

`flightParams`、`pidFlight`、`imuData` 等公开头中的可见全局用于 owner 内部或观测，不是跨模块任意写入口。

## Snapshot 与失效语义

| snapshot | 方向 | 关键语义 |
|---|---|---|
| `visionToFlightStruct` | cm_7_1 → cm_7_0 | 误差、视觉速度、目标有效、`visionSeq`、`cm71Ready`；序号用于陈旧检测 |
| `flightToVisionStruct` | cm_7_0 → cm_7_1 | 姿态、高度、电机、安全态、ToF/KF、Core1链路、Core2失联、通用`requiredVisionFault`及故障来源/类别锁存 |
| `paramToFlightStruct` | cm_7_1 → cm_7_0 | 全量飞控参数、发车/待机/清空 seq、boot epoch、远程按键 |
| `visionDebugToFlightStruct` | cm_7_1 → cm_7_0 | 保留ABI名称的44B `magic+seq`业务事务快照，含独立`orientationFresh`，供Policy灯板事实与Core0 Pose取数；不连接串口调试输出 |

- 写方 `memcpy + CleanDCache`，读方 `InvalidateDCache + memcpy`；参数区跨多 cache line，不得称为硬件原子事务。
- cm_7_0 等待 `cm71Ready` 后才放行安全状态机。
- IMU 初始化失败：停桨、发布 `IMUFAIL`、挂起。相机初始化失败：屏显 `CAM FAIL`、挂起。
- 发车要求姿态安全且 ToF 健康；上电为 `DISARMED`，姿态越界进入 `PROTECTED` 并停机。姿态保护、必要链路缓降、人工缓降和ToF failsafe会锁存原因到Core0屏幕，K5第一次只ACK原因，第二次才可重新发车。
- Core1 600 ms 无合法帧判失联；MOTION 300 ms 无新帧即无效并喂零。
- Core1断联、Core2断联或Core2独立姿态故障在地面阻止发车，飞行中进入受控缓降并锁存独立原因；缓降撤销外部MOTION速度/yaw及pitch/roll微分前馈历史，保留既有Policy显式缓降控制，落地请求disarm。
- `flightSequenceFactsStruct`还按独立`valid/age/seq`携带^灯板位置和Core1信标数/寻灯/超时状态；这些只作为Policy事实，不改变既有控制wire长度。
- 视觉帧陈旧 3 s 后归零。目标丢失但帧仍新鲜时最多 3 s 使用 cm_7_1 外推误差找回，随后归零悬停。
- KF 失效先短时冻结速度环角度修正，持续无效后归零修正；ToF 不健康阻止发车。已进入CRUISE后，ToF短时HOLD只冻结最后定高油门并保持水平控制与车辆追灯，连续失效达到3s进入RAMP后才撤销`altReached`、归零运动并执行既有缓降链。
- 参数仅在非 `CLOSED_LOOP` 应用；闭环期间保留最新 pending snapshot，离开闭环后应用。命令边沿独立处理。

## 参数 owner

- 飞控默认：`config/configFlightControlDefaults.h`；ToF 默认：`config/configAltitudeTof.h`；视觉默认：`config/configVision.h`；时序：`config/configFlightTiming.h`。
- cm_7_1 启动链：`menuLoadDefaults → menuFlashLoad → applyVisionLocal → menuPushParams`。
- cm_7_0 消费链：snapshot → `flightParamsSanitize → pidFlightControllerApplyParams → altitudeHoldApplyParams → IMUApplyParams`。
- 当前源码 Flash schema 为 `menuPersistence.c::MENU_FLASH_VERSION = 42`。不要在本文复制各项默认值；修改持久化字段须沿默认、blob/version、重置策略、sanitize、apply、consumer 全链核对。

## 构建与验证

| 目标 | IAR 工程 | 宏 / 入口 |
|---|---|---|
| cm_7_0 | `project/iar/project_config/cyt4bb7_cm_7_0.ewp` | `CY_CORE_CM7_0`；`main_cm7_0.c`、`cm7_0_isr.c` |
| cm_7_1 | `project/iar/project_config/cyt4bb7_cm_7_1.ewp` | `CY_CORE_CM7_1`；`main_cm7_1.c`、`cm7_1_isr.c` |

验证入口：

- `python tools/vision_sim/run_core0_visual_pipeline_regression.py`
- `tools/vision_sim/native_binarycc/build.ps1` 与 BinaryCC 实帧 batch/eval
板端/IAR 必查：两个 EWP 均构建；ESC arming 与 IMU fail；ToF 发车门；DISARMED/CLOSED_LOOP/PROTECTED；两级断联缓降；视觉陈旧/丢失；模式2/3请求；保存/重启/旧 Flash。
