# Core1 副控板

飞机副板。`cm_7_0` 负责 Core0/Core2 有线链路与安全派发，`cm_7_1` 负责下视红外视觉、Core3/Core4 两条独立观察专线、三来源目标连续性与运动规划、菜单/KVM 和状态灯。

## 事实来源

- 当前行为以 `app/` 编排、公开头、协议 codec、`config/pinMap.h`、IAR 工程和实际调用链为准。
- 核内时序与数据流由 [ARCHITECTURE.md](ARCHITECTURE.md) 解释；交互由 [INTERACTION.md](INTERACTION.md) 解释。
- 跨板拓扑见 [系统架构](../../../docs/SYSTEM_ARCHITECTURE.md)，协议见 [协议目录](../../../docs/protocols/README.md)，接线见 [引脚](../../../docs/PINOUT.md)，参数存储见 [参数持久化](../../../docs/PARAMS_PERSISTENCE.md)。

相关文件：`app/core0Loop.c`、`app/core1Loop.c`、各 owner 的公开头、`comm/*Protocol.h`、`comm/coreDataTransfer.h`、`config/pinMap.h`、`vision/visionParamsFlashSchemaInternal.h`、两份 `.ewp`。

## 本文不涉及

不在此保存 wire 字节、协议地址、完整文件清单、参数默认值副本、历史阶段流水或板端结论。Core0 飞控安全、Core2 底盘控制和 Core3 相机算法由各自 PROJECT 负责。

## 1. 任务路由

| 任务 | owner / facade | 下一份必读 | 验证入口 |
| --- | --- | --- | --- |
| Core0 状态、按键、MOTION、Core0 pose | `crossCoreLink`；`crossCoreLinkGetStatus()` | `docs/protocols/CORE0_CORE1_UART.md` | 源码/协议审查 + 双核IAR + 板端 |
| Core2 RS-485 命令、应答、失联 | `chassisLink`；`app/core0Loop.c` | `docs/protocols/CORE1_CORE2_RS485.md` | 源码/协议审查 + IAR 构建 + 板端确认 |
| Core3/Core4 UART、配置、轨迹、overlay | 两个observer facade+`observerLinkCore1Endpoint` | `docs/protocols/CORE1_CORE3_UART.md` | 三端codec/endpoint审查 + IAR + 板端 |
| 本地 MT9 图像、检测、跟踪、发布边界 | `imageProcess()`；检测/跟踪 owner | [ARCHITECTURE.md](ARCHITECTURE.md) | `tools/vision_sim/run_beacon_tracking_test.py` |
| 三来源连续性、SEARCH、最终派发 | `beaconTargetContinuity*` → `beaconNavigatorStep()` | [ARCHITECTURE.md](ARCHITECTURE.md) | 表驱动测试/派发门审查 + IAR + 板端切源 |
| KVM、远程菜单、边框 owner | `core1KvmRouter*`、`menu*` | [INTERACTION.md](INTERACTION.md) | router/UI审查 + IAR + 板端交互 |
| 共享内存 ABI / DCache | `coreDataTransfer*` | `docs/protocols/SHARED_MEMORY.md` | ABI 静态断言 + 两核 IAR 联动构建 |
| 五槽参数库、runtime、联合事务与六套导出 | `visionParamsGetActive/Commit`、只读PC `paramSyncGateway`、内部协调器；C3/C4经cm7_1 router与独立共享桥进入cm7_0 | `docs/PARAMS_PERSISTENCE.md` | 全链源码审查 + IAR + 五板串口读取/SAVE/LOAD/重启板端验证 |
| IPS114、按键、RGB/蜂鸣 | `menu*`、`rgbStatusLed`、`rgbAnimator` | [INTERACTION.md](INTERACTION.md) | renderer/router审查 + 板端交互矩阵 |
| 新增/删除 C/H 或改 IAR 编译集合 | 模块 owner + `.ewp` | 本文、[BUILD_AND_FLASH](../../../docs/BUILD_AND_FLASH.md) | Debug 配置双工程 Rebuild |

## 2. 核分工与硬件 owner

### `cm_7_0`：链路与安全派发核

- 独占 Core0 UART1/P04 和 Core2 UART4/P14 + THVD1450 方向脚。
- 聚合 Core0 发车、系统模式、安全状态、RGB/蜂鸣意图和 Core2 存活事实；不存在相机数量模式。
- 每 10ms 向 Core2 发请求；模式2还必须通过本次`altReached` episode的新epoch启动门，随后只有plan新鲜有效、运行时Dispatch开启且三轴合法时使用规划速度，其余发送零速或ESTOP。模式1/3保持原`launched && altReached`发车门。
- 把模式2规划、模式3 LoRa 应答按各自语义抄送为 Core0 MOTION；重连或静默后的首个非零值先经过零帧 rearm fence。
- 接收 Core0 KVM CONTROL/EVENT，经共享内存交给 `cm_7_1`；把 `cm_7_1` 的 KVM status 发回 Core0。
- IPS114、视觉、规划、Flash 均不属于本核。

### `cm_7_1`：感知、规划与交互核

- 独占 MT9V03X、UART5/P02 Core3专线、UART6/P03 Core4专线、IPS114和RGB LED。
- `core1Loop`是唯一编排owner：同拍只生成一份本地图像观测、一次三来源连续性决策、一次navigator输出和一份plan。
- 规划按10ms持续整形输出；tracker确认和候选资格仍由各来源的新鲜观测决定。continuity不再维护fresh恢复计数，任一合格fresh候选被选中时直接以满比例进入navigator。
- 任一已配置EdgeBand内的fresh目标可进入有界边缘预测保持；保持时间和Core1/Core3/Core4各自四边带宽由Core1菜单持久化并热重载。仅全来源无合格候选时执行EdgeHold衰减，任一来源恢复fresh候选即同拍满比例接管。目标选择仍不插入人为零拍；C3/C4跨源、同观察源同session换track及C3/C4 TRACK↔SEARCH保留yaw slew/TD，目标完整身份或导航状态变化仍关闭死区并按新误差重判。同源session变化由identity屏障全动态硬清，C3/C4→C1同拍清除yaw，平移slew/TD在普通目标交接中保持原链。
- `core1KvmRouter` 独占 route/session/epoch/lease/event/ACK 语义；观察板只有online、协议兼容且具备KVM/MENU_STATUS双能力时才有资格，失配在Ingress/Finalize同拍撤权，恢复后必须新CONTROL。菜单只消费经 router 验证的输入。
- `beaconTargetContinuity`独占三来源候选选择和SEARCH方向：冷启动在Core1/Core3/Core4全合格池内统一几何评分；已锁定的`source/session/trackId`仍合格时硬保持，精确身份消失后立即按上一目标车体系预测位置对全来源评分并满比例交接。只有全池已经决定从Core4/Core3切到Core1时，才分别把Core1内候选改选为画面`centerY`最小/最大的合格目标；不强制切源、不等待、不插零拍。仅全来源无合格候选时进入既有EdgeHold，保持窗到期仍无候选才进入SEARCH。`beaconNavigator`独占控制状态机和输出整形；`VxMin/VyMin`均正时作为最终平移最低速度椭圆半轴，椭圆内非零矢量沿原方向投影到边界，精确零保持为零。
- `core1ContinuityIdentity`独占launched、C3/C4 session与配置tuple边沿比较并武装同拍规划屏障；`core1MotionTxFence`独占Core1→Core0非零MOTION重入前的零帧栅栏；`core1NavigationDecision`保证heading超时的纯wz SEARCH不被首灯前直行覆盖；`core1TakeoffEpochIdentity`以plan producer代次与takeoff epoch元组隔离飞行episode。
- 起飞延时、位置不可控、安全重入屏障或heading失效期间，continuity禁止新目标选择；前进且与当前`source/session/trackId`匹配的边界拒绝是安全优先例外，可在任一冻结门下撤销旧owner，但不得同拍选择新目标。前三类冻结同时暂停EdgeHold与SEARCH墙钟，heading失效则令TRACK归零、保留既有EdgeHold到期墙钟并可随后进入纯`wz` SEARCH。解除屏障后按当前pose和来源profile重新投影上一目标图像位置，C1/C4额外使用当前heading，C3保持固定外参；不消费冻结期间的其它候选推进。
- Core1下视源按当前底盘heading把动态中心像素差逆旋转到`errFwd/errRight`；Core3使用固定后视外参，Core4使用固定外参后再按当前heading逆旋转。C1 TRACK只平移且规划端、派发端均强制`wz=0`；C3/C4 TRACK在径向死区外以`SignWz × KpWz × errRight`生成旋转目标，`KpWz`单位为`rad/s/px`，随后进入共用Wz Max/Min/Slew/TD链。SEARCH继续使用`SearchWz/SearchSign`，不使用来源TRACK增益。
- 64B plan由共享ABI定义并在规划端、cm7_0派发端双重校验完整运动语义：TRACK只接受C1/C3/C4，STARTUP/SEARCH只接受NONE，IDLE不得作为有效运动；SEARCH必须精确零平移、STARTUP必须精确零`vy/wz`、TRACK+C1必须精确零`wz`。未知状态/来源、非有限连续性比例或任一联合语义冲突均使整份运动意图fail-closed归零。
- `core0PoseSupervisor`每拍只读一次Core0 pose并形成FRESH/HOLD/ZERO_WAIT/WAIT_FIRST/FAULT/LINK_BYPASS snapshot；位置和heading独立更新时间，每个可信LAUNCHED episode必须等边沿后的新有效位置序号才允许运动，边沿无pose基线时首份只建栅栏，旧值仍可显示。geometry、overlay、navigator和安全链共用它。
- `takeoffMotionGate`独占模式2起飞后的DELAY/PREBEACON/NORMAL one-shot：只有新鲜Core0状态明确退出模式2或撤销`LAUNCHED`才结束episode；ToF HOLD、STATUS/链路短窗及切源/身份屏障只暂停本拍输出并保留phase/epoch，恢复后不重放PostDelay。延时期间硬锁运动；延时后无有效首灯时按持久化开关保持`LAUNCH=1`原地零速等待（默认）或以物理`+vx`直行，首个tracker-confirmed fresh TRACK接管后本架次不再退回首灯前状态。
- 发布 plan、调试快照和 KVM status；不直接访问 Core0/Core2 外部 UART。

引脚只引用 [PINOUT.md](../../../docs/PINOUT.md) 和 `config/pinMap.h`，不得在本文件复制成第二真相源。

## 3. 推荐公开 API

调用方应依赖 owner facade，不访问 `*Internal.h`、owner context、可写全局或厂商 DTO。

| 能力 | 可调用公开面 | 约束 |
|---|---|---|
| Core1 主循环 | `processInit()`、`pitProcess0()`、`whileProcess()` | 两个固件各链接自己的 loop 实现 |
| Observer endpoints | Core3 UART5/P02 与 Core4 UART6/P03 两个独立 facade/context | `observerLinkProtocol` codec 只服务endpoint，不作为业务API |
| KVM | `core1KvmRouterInit/Ingress/Finalize/GetSnapshot/GetSystemFacts/GetDisplayStateIsr` | ISR 仅允许读压缩显示字 |
| 三来源连续性 | `beaconTargetContinuityInit/Step` | 只输出一个统一候选或SEARCH事实；trackId不作跨源身份 |
| 导航 | `beaconNavigatorInit/ResetForRejoin/ApplyParams/Step/GetSnapshot` | 每规划拍只提交一条语义命令 |
| 参数 repository | `visionParamsGetActive/Commit/UpdateSharedIdentity` | Load/Save/Restore 仅启动和菜单 owner 使用 |
| 菜单 | `menuInit/SetInitHealth/PitTick/ServiceInput/RenderInputFeedback/Tick/GetStatus` | 前台输入、尾段副作用/渲染分离 |
| 共享快照 | `coreDataWrite*`、`coreDataRead*`、`coreDataTryRead*` | 一个逻辑拍只读一次，业务 owner 决定 last-good 或 fail-closed |

## 4. 输入、输出与失效语义

### 输入

- Core0：链路心跳、发车/高度/安全/系统模式、KVM路由和按键、Core0 pose。
- Core2：请求应答、遥测、模式3运动、起飞/缓降请求及独立姿态故障事实。
- Core3/Core4：各自HELLO/capability、配置ACK、诊断、轨迹快照、健康和KVM ACK/MENU_STATUS。
- 本地：MT9 完成帧、Flash 参数、10ms 轻量 tick。

### 输出

- Core2：ENABLE/ESTOP/LAUNCH、控制源、蜂鸣和模式2速度请求。
- Core0：链路事实、Core2姿态故障、模式2/3 MOTION、通用必需视觉fault source/class、KVM status。
- Core3/Core4：各自共享配置、系统事实、显示overlay、KVM CONTROL/EVENT。
- 核内：64B plan、Core0 pose、KVM ingress/status、只读调试快照。

### 必须保持的 fail-closed

- Core0 链路或 CORE0_STATUS 过期：车端 ESTOP，不沿用旧发车/模式事实。
- plan尚无last-good、producer boot generation为0或变化后尚未建立新基线、seq超过plan携带的运行时超时未前进、invalid、Dispatch=0或三轴非法：速度归零，不发新鲜非零MOTION；共享区单次读取碰撞保持同一producer代次的上一份成功plan，不合成单拍零值。
- C1/C3/C4任一相机、链路、bridge、协议、配置或标定资格故障：上报通用必需视觉fault并归零；地面禁发车，闭环中由Core0进入锁存缓降。位置pose按3s保持+3s归零后才fault；heading单独超时只令TRACK归零，不产生fault，SEARCH仍可运行。
- 合法同源换灯、SEARCH→TRACK和C1/C3/C4切源不插入零屏障；安全资格边沿才fail-closed。
- 共享快照读碰撞：UI 可在明确 freshness 窗内保持 last-good；安全和规划只能按显式超时 fail-closed。
- 规划 REJOIN 不得撤销仍满足独立契约的 KVM owner。

## 5. ISR 与并发边界

- Core3 UART5与Core4 UART6 ISR只把字节放入各自SPSC ring；parser、配置、轨迹重组、KVM和TX全在前台。
- Core0/Core2 UART ISR 只做收字节/入队或最小控制字更新；协议业务、共享区读写和发送均在前台。
- PIT_CH2 为 10ms 轻量 tick，只做计时、菜单/RGB tick 和置规划到期事实；图像、规划、Flash、屏幕和阻塞发送不得进入 ISR。
- 共享内存区域按 cache line 隔离，使用 magic/seq/generation 与 DCache Clean/Invalidate；两核必须同步相同 ABI。
- 禁止在 ISR 使用逐飞全局中断 disable/enable 包装、Flash、IPS114、浮点格式化或 owner 重入 API。

## 6. 构建与验证入口

- IAR：`project/iar/project_config/cyt4bb7_cm_7_0.eww` 或对应 `.ewp`；`cm_7_0` Debug 的 Pre-Compile Action 联动兄弟 `cm_7_1`。仓库当前没有可据此推断的 Release 证据。
- 自动化入口包括`tools/tests/run_observer_link_protocol_tests.ps1`、`run_core1_core3_pose_tests.ps1`、`run_flight_sequence_tests.ps1`、三来源连续性表驱动测试与`tools/vision_sim/run_beacon_tracking_test.py`；未覆盖的endpoint压力、Flash/KVM完整状态机仍须源码/IAR/板端证据。
- 源码/静态审查和视觉回放只能支持`CODE`结论；IAR Rebuild、串口实测、KVM响应、切源和运动安全必须单独登记，不得互相替代。
- 首次板端派发先把 `Dispatch` 置 0，验证显示、身份、模式、切源和 SEARCH，再逐轴低速放开。
