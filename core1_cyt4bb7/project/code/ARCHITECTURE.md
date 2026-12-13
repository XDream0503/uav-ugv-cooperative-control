# Core1 核内架构

解释 Core1 两个 M7 核的启动顺序、每拍顺序、状态机、数据流、参数 consumer 和并发边界。修改编排、owner、失效门或输出路径前必须读取本文件。

## 事实来源

行为以 `app/core0Loop.c`、`app/core1Loop.c`、owner 公开头、`comm/coreDataTransfer.h` 和实际调用链为准。本文件是结构说明，不覆盖源码。

相关文件：`app/core0Loop.c`、`app/core1Loop.c`、`app/core1KvmRouter.c`、`app/core1MotionTxFence.c`、`app/core1ContinuityIdentity.c`、`app/core1NavigationDecision.c`、`app/core1TakeoffEpochIdentity.c`、`comm/crossCoreLink.c`、`comm/chassisLink.c`、`comm/observerLinkCore1Endpoint.c`、`comm/core3LinkCore1.c`、`comm/core4LinkCore1.c`、`planning/beaconTargetContinuity.c`、`planning/core0PoseSupervisor.c`、`planning/beaconNavigator.c`、`vision/image.c`、`vision/visionParams.c`。

## 本文不涉及

wire 格式见 `docs/protocols/`，物理接线见 `docs/PINOUT.md`，参数存储见 `docs/PARAMS_PERSISTENCE.md`，菜单页面见 [INTERACTION.md](INTERACTION.md)。

## 1. 总体所有权

```text
Core0 UART ──> cm_7_0 链路/安全核 ──RS-485──> Core2
                   │       ▲
       KVM ingress │       │ plan/KVM status
       Core0 pose  ▼       │
              共享内存 cache-line ABI
                   │       ▲
                   ▼       │
MT9 ──> cm_7_1 感知/规划/交互核 <──UART5/P02──> Core3
          image → continuity → navigator <──UART6/P03──> Core4
                    │
              menu/KVM/RGB/IPS114
```

所有外设只有一个直接 owner。跨 owner 请求通过 facade、协议或共享快照传递，不共享可写 context。

## 2. 启动顺序

### 2.1 `cm_7_0`

1. 板级时钟、调试口和必要驱动初始化。
2. `coreDataTransferInit()` 建立核间共享区握手。
3. 初始化 `crossCoreLink`，独占 Core0 UART。
4. 初始化 THVD1450 和 `chassisLink`，保持默认接收态。
5. 注册断链调试 pack；初始化 1ms 时间基。
6. 置 ready 后进入 `whileProcess()`；未 ready 时不得派发。

### 2.2 `cm_7_1`

1. 初始化时间基和 MT9 图像链，记录 camera health；相机失败不阻塞菜单，但规划始终 invalid/zero。
2. 从 Flash 加载 `visionParams`；仅v48按当前324B参数/340B blob布局加载。页18/19保存双副本v48 schema epoch；两份均无效时先校验擦空Core1参数资产页0～17，再建立v48默认runtime，最后逐份提交、回读epoch。任一副本有效即允许按v48加载参数资产，并在启动时尽力修复另一份；单副本修复失败不吞掉健康runtime。旧runtime、五个库槽、pending/rollback及协调日志全部丢弃，不进行旧schema解码；擦除失败、参数store初始化失败或最终仍无任一有效epoch时，本次仅应用RAM默认并由全部Flash facade统一拒绝读写/事务恢复，保留未收口状态供下次启动重试。
3. 初始化彼此隔离的 Core3/Core4 observer endpoint 和 KVM router。
4. 初始化菜单、RGB、三来源连续性、pose supervisor、navigator 和调试快照。
5. 启动 PIT_CH2 10ms 轻量 tick。
6. 发布初始 plan/KVM/system facts 后进入前台循环。

初始化失败必须表现为明确 health/fail-closed 事实，不得用历史缓存伪装 ready。

## 3. 前台每拍顺序

### 3.1 `cm_7_0 whileProcess`

1. 只读一次 plan 共享区；先用非零producer boot generation隔离cm7_1重启，再按wrap-aware seq更新同代freshness时间。
2. 结合plan freshness与plan携带的`requiredVisionFault/faultSource/faultClass`，形成通用必需视觉安全事实。
3. 先排空上一条Core2请求的应答并更新模式2LoRa请求与独立姿态故障，再发布Core2链路、姿态故障和通用必需视觉事实并轮询`crossCoreLink`；禁止把已到队列的清零事实延后一拍。
4. Core0 失链时撤销 MOTION 发送身份和模式2非零状态。
5. 每 10ms 生成一次 Core2 请求：先构造安全 cmd/sys facts，再经过 plan 派发门选择零速或规划速度。
6. 模式2非零规划同时抄送 Core0 MOTION；退出、失效或非零转零只发送一次显式零边沿。
7. 将步骤3冻结的模式3运动应答转发Core0；模式2LoRa缓降只通过独立STATUS事实发布。
8. UART0正常运行字节流仅用于COBS v2只读Flash网关，底层断言/异常文本仍保留；项目级周期浮点调试实现与调用链已删除。

同一拍禁止多次读取 plan 并拼接出跨时刻事实。

### 3.2 `cm_7_1 whileProcess`

顺序是安全契约：

1. 分别调用`core3LinkCore1Poll()`与`core4LinkCore1Poll()`推进两条专线状态机。
2. `core1KvmRouterIngress()`：读取已验证的 route/event，必要时本地注入或准备转发。
3. 分别冲刷C3/C4控制lane；两个endpoint的session、配置、ring和队列不得共用。
4. 读取一次聚合 system facts，发布三摄永久全开所需的系统身份。
5. `menuServiceInput()`：只提交输入状态机，不访问 Flash/IPS114。
6. `core1KvmRouterFinalize()`：菜单提交后裁决消费结果和终态 ACK。
7. 轻量 dirty feedback；不周期清屏。
8. 若有 MT9 新帧，执行一次 `imageProcess()` 并递增本地 observation 身份。
9. 10ms规划到期时只读一次Core0 pose，经pose supervisor形成统一snapshot，再执行三来源合格候选池→目标连续性→navigator→dispatch gate；漏拍不追赶。
10. 写一份plan，分别发布C3/C4 control status/view overlay和本地调试快照；Core0 pose不受活动相机源、SEARCH/STARTUP/BARRIER阶段影响。三个画面分别使用自己的pose偏移；位置有效即可显示十字，heading有效或处于保持窗时才发布方向线。
11. 重视觉后再次 `DrainRx()`，避免 RX ring 因显示/视觉负载积压。
12. 再次 Finalize/FlushControl，随后 `menuTick()` 执行 Flash、反馈和 IPS114 尾段副作用，最后 `FlushTx()`。

ACK 表示业务动作已提交，不等待同步屏幕绘制。

## 4. 数据流

### 4.1 本地视觉

```text
MT9 完成帧
  → imageProcess
  → DetectMode 对应检测器
  → beaconTrack
  → 本地 observation(session/revision/hash/mode/seq/tracks)
  → 三来源合格候选池
```

只有真实完成的新图像帧才能推进本地 observation seq。重复前台读取或停帧不得续鲜。四边施密特门优先于tracker边缘预测：Enter外新检测不建轨迹；已经普通发布的轨迹连续2帧越过Exit后立即退休，并发布一帧只含原`trackId`的边界拒绝事实；重新进入必须分配新ID并重新满足`ConfirmHits`。拒绝记录不计confirmed/fresh/HUD，也不参与候选。EdgeBand只处理普通遮挡与非边界丢失，Core1正式默认`L/R/T/B=0/0/18/0`，Core3为`0/0/0/14`，Core4为`0/0/14/0`；四边带宽和保持时间均由Core1参数owner热重载并同步，扩大带宽不复活已退休track。

### 4.2 Core3/Core4 远端视觉

```text
UART5或UART6 ISR入各自ring
  → 各自endpoint前台parser/重组
  → HELLO/capability + config ACK + planning snapshot
  → identity/completeness/numeric/freshness检查
  → 远端 observation
  → 三来源合格候选池
```

远端observation的资格是复合事实：物理在线只是必要条件，不等于协议、配置、标定数值或规划可用。C3/C4永久必需，各自资格独立。

### 4.3 规划输出

```text
三来源 observation + 各自profile + pose supervisor snapshot
  → 先完成profile/track/有限数/几何资格化
  → beaconTargetContinuity选择唯一候选或SEARCH方向
  → navigator: source Kp / Max / slew / optional TD / final Min
  → 最终派发门
  → plan共享区
  → cm_7_0模式/freshness/数值门
  ├─ RS-485 → Core2
  └─ MOTION → Core0前馈
```

不得从HUD、overlay或调试DTO旁路continuity/navigator/plan派发。

### 4.4 KVM

```text
Core0 route/control/event
  → cm_7_0 crossCoreLink
  → kvmIngress共享区
  → cm_7_1 core1KvmRouter
  ├─ Core1 menuKeyRemote
  ├─ Core3 KVM queue
  └─ Core4 KVM queue
  → 本地消费或对应观察板ACK/MENU_STATUS
  → kvmStatus共享区
  → cm_7_0 → Core0
```

KVM 和规划是正交 owner：规划 REJOIN 只清规划事实，不能撤销仍有效的 KVM lease。

## 5. 状态机与关键门

### 5.1 Core0/Core2 链路安全

- Core0 alive 与 CORE0_STATUS valid 分开计算；收到其它 UART 帧不能让旧系统状态续鲜。
- Core0状态无效时发送 ESTOP。模式1/3仍以`launched && altReached`置LAUNCH；模式2还要求新鲜plan携带相对本episode baseline已变化的`(producerBootGeneration,takeoffMotionEpoch)`元组、`motionUnlocked=1`、Dispatch和合法三轴，旧架次共享区不能解锁新架次，cm7_1重启后的epoch数值碰撞也不会永久闭锁。只有明确退出模式2或`launched=0`才结束episode并重建baseline；STATUS/链路短窗及飞行中`altReached`暂时撤销只立即归零并保留元组身份。
- Core2 alive 只由已识别且语义兼容的业务应答更新；未知/短帧不得续命。
- 模式1和未知模式发送零速；模式2消费 plan；模式3让 Core2 本地 LoRa 控制并中转有效运动应答。

### 5.2 三来源目标连续性

- 三摄永久全开。每个候选必须先通过本源profile、track、有限数、边界、freshness和统一几何转换，非法Core1候选不能屏蔽合法C3/C4。
- Core1/Core3/Core4所有视觉/几何合格候选进入同一候选池。无历史目标时按车体系误差距离统一评分；当前`source/session/trackId`仍为fresh合格候选时先硬保持，不因其它目标更近或来自Core1而切换。精确身份消失后立即对全来源按历史车体系预测位置统一评分并同拍交接，不再优先原来源或等待EdgeHold；全池结果若从Core4切到Core1，则在合格Core1候选中改选`centerY`最小者，从Core3切到Core1则改选`centerY`最大者，`centerY`相同时按既有session/trackId确定顺序。该规则不强制来源切换。只有全来源均无合格候选时才执行既有EdgeHold预测保持，保持窗到期仍无候选则进入SEARCH。合格必须同时满足fresh、tracker-confirmed、有效trackId、有限数、合法几何且未被边界/profile拒绝。只有当前规划推进门开放时，候选池才推进owner；匹配边界拒绝在冻结门内仅即时撤销旧owner，推进门开放时才允许同拍评分其它来源。
- `trackId`只提供同一来源/session内的精确连续身份，不声称跨源物理同灯身份；评分完全相同时先保持当前来源，再按Core1、Core3、Core4、session、trackId确定稳定顺序。现有协议没有跨相机全局灯ID，也没有跨源几何匹配最大距离，因此身份消失后的交接只能选择当前合格池中与历史预测最近者；多灯几何重合或交叉仍需板端证据。
- `qualifiedCount`是目标推进/heading门前的视觉与几何诊断计数，统计三来源完成profile、有限数和几何转换后的全部候选，不代表TRACK或派发资格。observer声明`truncated`时只使用已完整重组并逐项合格的保留子集，不整源丢弃。
- 未发车且运行时、必需链路、标定与heading均健康时，Core1 HOME使用独立的display continuity完整运行候选锁定、历史位置评分、EdgeHold、恢复和SEARCH状态；它只写自身显示历史，不写正式规划continuity，也不进入navigator、plan或跨核派发。显示资格失效或进入发车状态时清空该独立历史；Core1本地图像只标红本源显示目标，C3/C4目标不做跨画幅像素投影。
- 精确身份消失后，只要任一来源存在fresh合格候选，就立即按历史位置统一评分并以`intentScale=1`同拍接管；原来源的其它track也与跨源候选共同评分。若统一评分选中Core1且上一owner为Core4/Core3，只在Core1候选内部应用最上/最下规则；若统一评分仍选中原观察来源的新track，不强制切到Core1。仅在全来源均无候选且原来源profile仍可用时进入EdgeHold，无候选保持窗到期后进入SEARCH。若前进的新snapshot携带与当前`source/session/trackId`完全匹配的边界拒绝，continuity保存上一观察来源后清旧目标、trend和EdgeHold；冻结拍不选择owner，下一开放拍仍可使用该来源语义，任一新owner成立后即清除。非owner、旧session、重复或倒退snapshot的拒绝不撤权。EdgeHold后任一fresh候选同拍恢复满比例，不再累计三次新观测。合法换灯、C3/C4跨源及C3/C4 TRACK↔SEARCH不插人工零帧并保留yaw slew/TD；目标完整身份或导航状态变化仍关闭死区Schmitt并按新误差重判。同一观察源session变化由identity屏障全动态硬清，C3/C4→C1同拍清yaw，普通目标交接的平移slew/TD连续。
- Core0链路安全重入、观察板session重建、配置身份失效、新飞行episode或DetectMode边沿同拍重置连续性并置零屏障，旧趋势、目标和`searchTimedOut`不得跨身份残留。`core1ContinuityIdentity`集中比较launched、C3/C4 session和各自配置tuple，边沿同拍清continuity并武装plan barrier。

### 5.3 navigator

- `beaconTargetContinuity`独占active target预选，navigator只消费已经统一几何化的唯一`beaconControlCandidate`，不得二次选择track。
- Core1下视几何使用当前heading的逆旋转：`errFwd=cos(h)dx+sin(h)dy`、`errRight=-sin(h)dx+cos(h)dy`。Core3按固定后视外参形成控制误差，Core4先形成固定外参误差再按当前heading逆旋转。C1 TRACK的yaw在命令、输出、slew和TD四层均精确清零；C3/C4在径向死区外分别计算`sourceWzSign × sourceKpWz × errRight`，其中`KpWz`单位为`rad/s/px`，再复用`intentScale → WzMax → Slew → TD → WzMin`。现有全局heading有效性门仍覆盖C3，heading失效时禁止新目标推进并令全部TRACK归零。
- Core0位置与heading资格正交：位置决定FRESH/HOLD/ZERO_WAIT/WAIT_FIRST/FAULT和`motionPermitted`；heading单独锁存并共用`PoseHoldMs`。
- heading fresh或保持期内，TRACK使用最后有效heading；超过保持期清除heading有效性并使所有TRACK归零，但不产生pose fault或缓降。SEARCH仍可输出纯`wz`，且即使从未建立历史owner，已成立SEARCH也优先于`STARTUP_FORWARD`。恢复时使用当拍heading、当前位置和当前候选重算，不重放旧命令。规划端与cm7_0均校验`valid/state/sourceId/运动轴`联合语义：IDLE不得有效派发，SEARCH仅允许`wz`，STARTUP仅允许`vx`，TRACK+C1禁止`wz`；未知组合或越权轴使整份计划归零。
- continuity把目标推进资格与SEARCH计时资格分开：起飞延时、位置`motionPermitted=0`、安全重入屏障和heading失效均禁止新目标选择；前进且匹配当前`source/session/trackId`的边界拒绝是安全优先例外，可在任一冻结门下撤销旧owner，但不能借此同拍接管其它候选。前三类冻结同时暂停EdgeHold及SEARCH墙钟；heading失效令TRACK立即归零但不冻结既有EdgeHold到期墙钟，期限到达后可进入纯`wz` SEARCH。已成立或无owner的SEARCH继续按真实可输出时间计时；恢复首拍只使用当前session、pose、heading和profile，冻结期间出现的其它候选不能暗中换owner。
- 每次可信LAUNCHED首态或`0→1`都以当前pose身份建立本架次栅栏；边沿同拍pose只刷新显示，边沿无可读pose身份时之后首份也只建栅栏。后续首个wrap-aware前进且位置有效的新序号才解除`WAIT_FIRST`。未解锁时last-good位置/heading继续按各自保持窗供显示，但`motionPermitted=0`，所有模式均无限保持`WAIT_FIRST`且不产生pose fault；飞行中pose epoch变化重新开始同一首次资格门。可信STATUS空窗只进入LINK_BYPASS，不伪造下降沿。解锁后位置失效仍沿用`PoseHoldMs`保持、固定3s归零、再置pose fault。
- Core1/C3/C4显示分别使用原始位置加各自pose偏移；位置有效即可画十字，heading有效或保持时才画方向线。C3/C4方向直接沿用已经过全局`HeadSign/HeadOff`处理的Core0 raw heading。跨来源目标投影使用与控制正向变换配对的逆变换：C3只做固定后视外参逆变换且不依赖heading，C4先撤销heading再撤销固定外参；同源selected始终直接使用原始像素。有限离屏中心可参与控制，但三块屏幕均不钳边。
- 控制顺序固定：误差/死区与source-specific平移P及观察源横向像素yaw P形成目标 → `intentScale` → 逐轴Max → slew → 可选TD → 最终逐轴Max → 平移椭圆下限 → `WzMin`标量下限。`VxMin/VyMin`均正时作为椭圆半轴，最终非零平移矢量位于椭圆内就沿原方向径向投影到边界；边界上或外部不变，精确零不按历史方向重启。仅一个Min为正时回退旧逐轴Min，两者均零时关闭平移下限；半轴防御性钳到对应Max，任一轴Max为0仍只禁用该轴。SEARCH强制`vx/vy`精确零，仅`wz`依次走Max、slew、可选TD、最终Max和`WzMin`。三轴slew由Core1 `Plan Limit`持久化并热重载；参数修改不清动态状态。C3/C4跨源、同观察源同session换track及C3/C4 TRACK↔SEARCH保留yaw动态；同源session、安全屏障和非法输入全动态硬清，STARTUP仅清yaw并保留既有FirstGo vx语义，C3/C4→C1同拍清yaw；完整目标身份或导航状态变化仍关闭死区Schmitt并按新目标重新判定。
- EdgeHold固定tracker最后提供的预测点，每个规划拍按当前pose和来源profile重算控制误差；C1/C4额外使用当前heading，C3保持固定后视外参。全来源无候选时输出按经过时间从100%线性衰减至0；profile失效立即结束保持。三轴仍经过Max、slew和可选TD，Core1 yaw始终为0。
- 任一来源恢复fresh后目标坐标立即生效并以`intentScale=1`满比例接管，不从EdgeHold衰减比例渐进恢复。`targetAdvanceAllowed=0`仍冻结目标选择，不能在冻结期间暗中换owner。
- 位置`motionPermitted=0`时所有输出归零；仅heading超时不影响SEARCH。SEARCH不读取灯板位置、目标中心或heading。
- SEARCH 的 `vx/vy` 始终强制为精确零，`wz` 使用`planningWzSign × searchDirection × SearchWz`并走Max、slew、可选TD和最终`WzMin`；SEARCH不使用TRACK的位置死区或平移Min。
- SEARCH只由“三来源任一fresh候选出现”或`SearchTo`超时结束；超时后锁停，不由已删除的旧规划模块重启。新目标、Search 0→1及有效config/session/DetectMode边沿可重新武装下一次episode。
- 无效命令、屏障或 rejoin 必须复位输出资格，不能只在 plan 尾部盖零而保留可瞬时复活的旧控制状态。
- Core1→Core0非零MOTION由`core1MotionTxFence`集中生成；启动、300ms静默、Core0状态重建、plan producer代次变化或物理失链后，第一次请求只能发布零fence，下一拍才允许真实非零。

### 5.4 模式2起飞后运动门

- `takeoffMotionGate`状态为INACTIVE、DELAY、PREBEACON、NORMAL；新鲜Core0状态首次明确`模式2 && LAUNCHED && altReached`时启动新epoch。`altReached`表示本架次已经获得CRUISE资格且尚未进入RAMP/正式缓降，不代表每拍ToF健康。
- 只有新鲜Core0状态明确退出模式2或`LAUNCHED=0`才结束episode。STATUS/物理链路短窗、ToF HOLD、目标/来源切换、配置身份屏障、C3/C4 observer短窗和REJOIN只令当前拍`runtimePermitted=0`，保留phase/epoch；NORMAL恢复后下一拍继续，DELAY则暂停剩余计时而不是从完整PostDelay重启。
- DELAY期间三来源tracker继续运行；continuity可读取不代表派发资格的诊断候选数，禁止新目标选择并冻结EdgeHold与SEARCH计时，但前进且匹配的边界拒绝仍可安全撤销旧owner；navigator走安全barrier，plan、Core2 LAUNCH和Core0 MOTION均不可派发。延时参数只在DELAY热生效，解锁后调大不会重新上锁。
- 延时到期只认可当拍仍为TRACK、非零trackId、fresh且带VALID标志的目标；延时内曾出现但到期已消失的目标不锁存。
- 无合格目标时进入线值3 `STARTUP_FORWARD`：`FirstGo=0`（默认）保持`LAUNCH=1`但三轴直接硬零，绕过全部输出整形，保证平移椭圆下限不抬升静止输出；`FirstGo=1`使用物理`+vx`和既有Max→slew→TD→最终Max→平移椭圆下限链。首个fresh VALID TRACK同拍接管；首次接管后即使丢灯，也只走当前EdgeHold/SEARCH路径，不退回首灯前等待/直行。
- standalone、rejoin、身份/配置屏障和必要链路失效仍按拍fail-closed归零，但不重建episode或重放PostDelay；退出模式2、`LAUNCHED=0`或新架次才复位生命周期。RAMP通过撤销`altReached`立即锁闭运动，随后撤销发车结束episode。

### 5.5 KVM router

- Core0 是 route authority；Core1 router 是 lease/event/ACK 语义 owner。
- route session、epoch、target session 和 lease 必须同时有效。
- Core3/Core4各自必须双向声明KVM与MENU_STATUS capability。
- endpoint资格统一为`online && protocolCompatible && KVM/MENU_STATUS双capability`。当前session错major/minor、无效HELLO或缺能力时立即清旧CONTROL/EVENT、ACK和MENU缓存；router在Ingress与Finalize同拍撤销route/lease/owner，在途事件以`NO_LEASE`结束，保留desired target/session诊断且不置peer restart。完整HELLO恢复后旧缓存和租约不复活，必须收到新的上游CONTROL。
- event 使用 expected sequence；重复只重放终态 ACK，不重复副作用；gap、旧序列、错身份均拒绝。
- ACK后的MENU_STATUS只有在`lastEventSeq`按半范围回绕规则等于或前进到`completedSeq`时才取代因果HOME/menu快照；`UINT32_MAX → 1`期间的旧状态不得提前清除因果事实。
- 任一观察板重启或route/lease/session失效时，只取消该endpoint在途事件并撤销owner，不跨重启自动重放，也不污染另一endpoint。

## 6. 共享内存与并发

| 区域语义 | 方向 | consumer策略 |
|---|---|---|
| Core0状态/按键/padding位 | `cm_7_0 → cm_7_1` | 每拍聚合一次；padding位恒0且无业务语义，安全按显式超时 |
| Core0 pose | `cm_7_0 → cm_7_1` | 每拍只读一次；位置/heading独立保持，三块屏幕分别消费自己的偏移 |
| KVM ingress | `cm_7_0 → cm_7_1` | latest control 不得覆盖未消费 event |
| KVM status | `cm_7_1 → cm_7_0` | 短读碰撞可保留上一好快照，超租约失效 |
| plan | `cm_7_1 → cm_7_0` | magic + producer boot generation + wrap-aware seq + last-good；读碰撞只保持同代缓存，按plan携带的运行时超时停更后归零 |
| debug | `cm_7_1 → cm_7_0` | 纯观测，不参与控制 |

共享ABI固定大小由头文件静态断言保证。修改字段必须同时更新两核编译集合、协议文档、IAR联动构建和板端证据；禁止把跨核DTO直接暴露为业务owner context。

## 7. 参数 consumer

Core1 cm7_0独占下载器UART0 1 Mbps和COBS v2只读参数网关。UART0 ISR一次搬空驱动本拍暂存的最多16字节并只写SPSC ring；ring溢出后继续排空驱动暂存，前台丢弃当前候选直至下一分隔符再重同步。网关只接受HELLO、读取五核runtime meta/chunk及结束会话，不包含板端写入、槽位、prepare/commit/activate/rollback或恢复状态机。

Core3/Core4读取由cm7_1 `paramSyncObserverRouter`经各自UART endpoint和两条独立共享桥进入cm7_0；Core2读取复用RS-485参数低优先级窗口。真实目标在线、协议能力、boot/session、序号、超时、长度与CRC仍是数据完整性门，但网关不读取plan、飞行状态、模式、姿态、停车或运动事实。五核mask只表示一次完整导出所需的读取目标在线情况。正常发车和Core1到Core2控制链与参数网关完全解耦。

| 参数族 | owner / consumer | 热重载要求 |
|---|---|---|
| 检测/曝光/二值化 | image/检测器 | 下一帧使用新窄配置 |
| 跟踪/关联/目标连续性 | tracker/continuity | 影响身份或缓存语义时 fence/reset |
| 三来源中心、pose偏置、几何/sign | continuity/navigator/C3/C4 overlay | C3/C4配置identity独立更新；对应远端未ACK前锁派发 |
| 三来源独立增益、限幅、死区、slew、平移最低速度椭圆、`WzMin`、三轴TD开关/参数、SEARCH | navigator | 通过`ApplyParams`缓存窄配置，不读可写全局；TD切换无扰交接 |
| Dispatch、plan timeout、C3/C4 freshness | continuity + plan consumer | Dispatch是意图，不越过安全门 |

持久化版本、blob尺寸、错版策略和 consumer 清单只在 `docs/PARAMS_PERSISTENCE.md` 维护；默认值链接 `config/configBeacon*.h` 符号。

## 8. 修改影响检查

- 改 Core0/Core2/observer wire：同步对应协议文档、所有受影响的 codec 和 endpoint，两端一起构建，再上板确认。
- 改共享结构：同步两核、ABI断言、`SHARED_MEMORY.md`、IAR联动构建。
- 改continuity/navigator：覆盖C1/C3/C4各0/1/多候选、source/identity边沿、零屏障、停帧、重启、Dispatch=0和非法数值。
- 改 KVM：覆盖双向 capability、route/epoch/session、租约、重复/gap事件、重启、HOME状态与正交 REJOIN。
- 改参数：检查 default → load/migrate → active repository → ApplyParams → consumer → menu显示/保存全链。
- 改 ISR：证明只做有界搬运/计时，不引入Flash、显示、parser、阻塞发送或全局中断嵌套。
