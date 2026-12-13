# Core4 前向观察板

Core4 是 CYT4BB7 双 Cortex-M7 前向红外视觉观察板：`cm7_0` 独占 Core1 专线 UART、wire codec 和核间桥，`cm7_1` 独占 MT9V03X、BinaryCC/Legacy Canny、tracker、参数/WorkFlash、KVM、IPS114 与 RGB。Core4只上报前向观察事实和显示，不直接产生运动、安全或系统模式命令；底盘运动决策仍由Core1统一仲裁。

Legacy检测通过过滤后的候选全部进入tracker，不在检测器与tracker之间做近中心候选去重；Core1与Core4保持同语义实现。

运行细节见 [ARCHITECTURE.md](ARCHITECTURE.md)，远程菜单见 [INTERACTION.md](INTERACTION.md)。

## 事实来源

- 软件行为以当前源码、公开头和调用链为准。
- Core1↔Core4 wire 以两端同源 codec 和 [Observer UART协议文档](../../../docs/protocols/CORE1_CORE3_UART.md) 为准。
- 工程选择引脚以 [`config/pinMap.h`](config/pinMap.h) 为准；MT9V03X/IPS114默认引脚以各自厂商头为准。
- 参数默认值以 `config/configCore4VisionParams.h` 为准。

相关文件：`app/core0Loop.c`、`app/core1Loop.c`、`app/core4Runtime.c`、`app/observerKvmBindingGuard.c`、`app/core4CameraService.c`、`app/core4VisionPipeline.c`、`comm/core4LinkCore4.c`、`comm/core4LinkProxy.c`、`comm/core4LinkSemantic.c`、`comm/core4CoreDataTransfer.c`、`comm/core4KvmCore4.c`、`app/core4Diagnostics.c`、`config/core4VisionParams*.c`。

## 本文不涉及

本文不定义协议字节、算法默认值、厂商驱动内部实现、Core1仲裁策略或一次性Phase历史。Core4没有逐飞助手原始图像上行；录制使用独立 CoreT3。

## 任务路由

| 任务 | owner / facade | 运行入口 | 必读 | 验证 |
| --- | --- | --- | --- | --- |
| 相机快照 | `core4CameraService*` | runtime前台 | ARCHITECTURE | 相机超时/恢复、快照耗时 |
| 视觉、tracker与发布边界 | `core4VisionPipeline*` | 每个成功快照 | ARCHITECTURE | 信标回放、边界往返、板端近邻灯 |
| Core1专线 | cm7_0 `core4LinkCore4*` | UART5 ISR + cm7_0前台 | 协议文档 | Observer V3同源codec、断线/session、严格版本不兼容 |
| 核间桥 | `core4CoreDataTransfer*`、cm7_1 `core4LinkProxy` | 两核前台 | ARCHITECTURE、共享内存文档 | ABI/map、分别复位、seq停更、cache压力 |
| KVM菜单 | `core4KvmCore4*`、`core4Menu*` | 前台，先于视觉 | INTERACTION | 源码审查 + 双端实机 |
| runtime/五槽参数库 | `core4VisionParams*`、同步owner | 启动与整机菜单请求 | [PARAMS](../../../docs/PARAMS_PERSISTENCE.md) | 旧page0/旧active迁移、runtime A/B、损坏/保存重启/整机同步 |
| IPS114/RGB | `core4Diagnostics*` | 前台dirty-slot | INTERACTION | 长短文本、状态变色、无闪烁 |

## owner 与公开 facade

| owner | 公开入口 | 边界 |
|---|---|---|
| cm7_0 `core0Loop` | `processInit/pitProcess0/whileProcess` | UART endpoint、协议与核间桥唯一编排者 |
| cm7_1 `core4Runtime` | `Init`、`Tick10msIsr`、`Process` | 感知与交互编排者，不初始化、轮询或发送UART |
| `core4CameraService` | `Init`、`SetExposure`、`TryCapture` | 唯一消费完成标志并发布应用快照 |
| `core4VisionPipeline` | `Init`、`ApplyAtFrameBoundary`、`Process`、`Invalidate`、`GetObservation/Status/Preview` | 唯一算法/tracker owner |
| cm7_0 `core4LinkCore4` | `Init/Poll/Flush*/RxIsr/GetStatus/GetStagedConfig/MarkConfigApplied/Queue*` | UART5端点和协议调度owner |
| `core4CoreDataTransfer` | 方向化快照与KVM队列facade、两核共享操作DWT计时 | 固定共享地址、DCache与一致性读取的唯一入口；只ensure/read各核DWT并维护core-local诊断，业务模块不得引用共享区或写计时状态 |
| `core4KvmCore4` | `Init/Poll/Revoke/Apply*/Take*/Complete*` | session/route/lease/去重owner |
| `core4Menu` | `Init/Tick/SubmitKey/GetView` | 无GPIO/UART；只接语义事件 |
| `core4Diagnostics` | display early/runtime init、render、RGB和cm7_1通用DWT API | IPS114/RGB唯一owner；负责cm7_1首次初始化DWT，已启用后不得由共享facade清零 |
| `core4VisionParams` | defaults/sanitize/commit/get/revision；persistence facade | 活动参数与本地Flash唯一owner |

业务开发不要直接调用 codec 拼帧，不要引用厂商 `mt9v03x_image_temp`，不要写owner内部全局。

## 输入、输出与失效语义

### 输入

- MT9V03X公开完成标志和188×120灰度帧。
- Core1 HELLO、共享视觉配置、系统控制状态、显示overlay和KVM CONTROL/EVENT。
- cm7_1本地独立`C4VP v2`参数；新板首次启动按空白Flash处理，不继承或迁移C3VP内容。

### 输出

- Core4 observation和分片规划轨迹、配置APPLIED、诊断、KVM ACK/MENU_STATUS。
- IPS114预览/HUD/菜单和共阳RGB状态。
- 不输出 `MOTION`、`LAUNCH`、`ESTOP` 或 `systemMode`。

### 失效

- 相机初始化失败：`CAMERA_FAULT`，前台1s限频重试。
- 初始化后200ms无新应用帧：进入FAULT但不重init；连续3个正常间隔帧恢复RUNNING。
- 链路、协议、capability、session、长度/值或共享配置不合格：不得声明READY或发布远端资格；规划与KVM分别按各自门控失效。
- KVM只由直接CONTROL续租；心跳、配置、诊断和CONTROL_STATUS不得续租。
- KVM运行态以`ownerSession + bindingEpoch`为身份；同session冷重绑也必须撤销旧route、序号、完成ACK和在途事件，不能依赖曾观察到中间offline快照。
- 配置只在成功捕获的帧边界真实Apply；tuple未匹配前不回APPLIED。
- DWT不可用时显示Timing Invalid，性能门保持未证实；共享操作诊断只保留内部计数，不再暴露零消费者getter，也不进入共享ABI或wire协议。

## 参数和持久化

Core4本地只保存曝光、Binary/Legacy阈值和HUD/Preview/Stats周期。Core1拥有共享DetectMode、MaxBeacons、形状/Hu/tracker参数、信标发布边界、边缘预测保持时间及两核各自四边EdgeBand，它们不进入Core4 blob。

启动顺序：`LoadDefaults → FlashLoad → Sanitize → SetInitial`。当前blob为显式字段codec `C4VP v2`：空白、历史/未来版本、异板magic及坏长度/CRC统一恢复默认并verified写回；硬件读写失败或页冲突仍显式降级。相机初始化先应用活动曝光；阈值只在前台帧边界进入算法consumer。

## 构建与验证

- IAR：`project/iar/project_config/cyt4bb7_cm_7_0.ewp` 与 `cyt4bb7_cm_7_1.ewp`，Debug/Release，器件宏 `CYT4BB7CEE`，250 MHz。cm7_0联动构建cm7_1，cm7_1不得反向递归。
- UART5 RX=`P02_0`、TX=`P02_1` 的4 Mbps业务专线由cm7_0独占；Core1端为cm7_1 UART6 P03，实线按TX→对端RX交叉连接。
- 相机保持188×120、请求50 fps，`CORE4_CAMERA_EXPECTED_FRAME_MS`与tracker周期保持20 ms；HOME预览默认40ms，与Core1的25fps显示节拍对齐。稳定50fps应用消费及相对Core1不劣化仍须板端同口径取证，不构成100/110 fps结论。
- 自动化视觉入口仅保留`tools/vision_sim/`中的信标检测、tracking和continuity回放；专线、KVM、Flash、UI和规划使用源码审查、IAR与板端证据。
- 视觉回放和构建通过不等于实机通过，验收要在板上逐项走一遍。
