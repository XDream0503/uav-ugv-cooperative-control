# Core0 核内架构

记录 Core0 双核启动、每拍顺序、状态机、数据流、参数 consumer 和并发边界。

## 事实来源

调度顺序以 `app/core0Loop.c`、`app/core1Loop.c` 及 `project/user/*isr.c` 为准；模块行为以对应公开头和实现为准。

相关文件：`app/`、`flight/`、`sensor/`、`comm/`、`vision/`、`project/user/` 与两个 IAR EWP。

## 本文不涉及

Wire 布局和共享区地址见 [protocols](../../../docs/protocols/README.md)，物理引脚见 [PINOUT](../../../docs/PINOUT.md)，参数默认值见 `config/` 源码。

## 双核职责

```text
cm_7_1 视觉/UI/Flash                           cm_7_0 飞控/安全/执行器
MT9V03X -> image/openMorph -> vision snapshot -> 视觉位置/偏航环
按键 -> menu -> params/command snapshot ------> 参数 apply / 安全状态机
IPS114 <- flight snapshot <-------------------- 姿态/高度/KF/电机/链路
vision debug snapshot ------------------------> Core0 Pose / UART0 观测
```

cm_7_0 是电机、IMU、ToF、光流/KF 和板间 UART owner。cm_7_1 是相机、屏、按键、Flash 和视觉管线 owner。任何所有权迁移必须同时处理初始化、ISR、内部状态和 facade，不能只移动调用点。

## 启动顺序

### cm_7_0

1. 加载飞控编译期默认，启动 PIT_CH0；`initReady` 前该 ISR 只累计启动毫秒数。
2. 首先初始化电机；四路PWM先进入950us停机脉宽，ESC arming 阻塞期间持续向 cm_7_1 发布进度。
3. arming完成后初始化ToF；每轮经LPN控制脚（代码沿用XSHUT宏名）完整复位并发布 `TOF INIT`，成功或默认3s尝试截止后继续。
4. 初始化 IMU；失败则停桨、发布 `IMUFAIL` 后挂起。
5. 初始化飞控、`flightSequenceCoordinator`、光流、KF、调试管理器和 Core1 板间 UART，发布最终启动健康状态。
6. 启动 PIT_CH1；置 `initReady` 后 PIT_CH0 才进入正常飞控节拍，主循环持续调用 `whileProcess`。

### cm_7_1

1. 初始化相机/视觉；失败则 IPS114 显示 `CAM FAIL` 后挂起。
2. `menuInit` 接管屏、按键和 Flash：默认 → Flash load → 视觉本地 apply → 参数 snapshot。
3. 发布 `cm71Ready`。
4. 使用 PIT_CH2 10 ms；CH0/CH1 属 cm_7_0 的同片定时资源，不得复用。

两核没有“固定谁先启动”的运行假设。cm_7_0 只有确认 `cm71Ready` 后才运行安全状态机；cm_7_1 通过 `cm70Ready/safetyState` 依次驱动 arming UI 与 ToF 初始化文字。ToF 超时会进入启动失败汇总并保持发车门关闭，但不阻止其余模块初始化。

## 周期调度

### cm_7_0 PIT_CH0，1 ms

`IMUUpdate → KF IMU预测 → ToF看门狗/轮询计时 → loop/视觉年龄计时 → 安全状态机 → UART链路计时`

本 ISR 不做 UART 发送、屏幕、Flash、DCache snapshot、ToF 总线轮询或视觉处理。

### cm_7_0 PIT_CH1，1 ms

调用 `pidFlightControllerTick`：

- 角速度环、混控、电机输出：1 ms。
- pitch/roll 角度环与 yaw 角度环：3 ms。
- 水平速度环：9 ms。
- 视觉位置环：27 ms。

同一到期拍的承重顺序是“视觉位置目标 → 速度环角度修正 → 姿态角环 → 角速度环 → 混控输出”。

### cm_7_0 前台

严格顺序：

1. 排空板间UART并完成双核ready/参数/命令snapshot。
2. 采集安全、ToF、视觉、^灯板、信标、MOTION、KF与链路的正交Facts。
3. 每拍只调用一次`flightSequenceStep`；它解释K5/模式2/3/断联触发，推进起飞与提交式缓降，设置高度目标/控制门并在`altitudeHoldUpdate`后完成ToF最终钳制。
4. 更新KF，随后用`pidFlightControllerSetGuidanceCommand`一次提交Coordinator的最终视觉、速度与角度前馈。
5. 机械发布flight snapshot、Core0状态、系统模式、RGB/蜂鸣和`altReached`。
6. 完成前台诊断与状态维护；不发送项目级周期浮点调试流。

参数apply必须先于`flightSequenceStep`；Coordinator内部固定执行“最终目标/控制门→`altitudeHoldUpdate`→fresh failsafe钳制”，调用层不得拆开或追加第二次仲裁。

### cm_7_1

- PIT_CH2 10 ms：按键扫描、菜单节拍、目标丢失冻结计时。
- 前台：有新帧时 `imageProcess → publishVisionError → publishVisionDebug`；随后始终执行 `menuTick`，保证无新帧时 UI 仍响应。

## 控制与安全状态

安全状态为 `DISARMED / CLOSED_LOOP / PROTECTED`：

- 上电停桨进入 `DISARMED`。
- launch 只有在姿态安全且 ToF 健康时进入 `CLOSED_LOOP`。
- `modeFlight`只接受arm/disarm/protect并发布真实转换事件序号；模式1/2自动起飞、模式3armed-idle和车端阶段请求均由Coordinator解释。
- `CLOSED_LOOP` 姿态越界立即停机并进入 `PROTECTED`。
- `PROTECTED` 扶正后仍须新的 launch 才重新初始化闭环。
- standby或缓降落地disarm高于launch，执行stop并回`DISARMED`；Coordinator看到接受事件后复位本架次Policy状态。
- 默认缓降目标按200mm/s下降并钳制到0；目标到0只表示继续以零高度目标闭环下降，不表示已经落地。仅当ToF健康且实测高度`<=100mm`时，Policy才进入`LANDED`，下一拍请求disarm；ToF不健康时不使用残留高度触发touchdown，仍走既有`3s HOLD -> 2%/s油门偏移斜坡 -> disarm`失效链。

`flightSequenceCoordinator`是起飞、缓升、巡航、缓降、阶段门、位置源、RGB/蜂鸣和`altReached`的唯一owner；`modeFlight`仍独占姿态保护/PID生命周期/停桨，`altitudeHold`仍独占ToF failsafe。默认缓升/缓降轨迹位于`flightSequencePolicy.c`的两个`static inline`函数，现场可改高度、机体系前/右速度和偏航角速度，但不能写原始姿态、油门、电机或PID内部量。

为保持当前HEAD逐拍兼容，默认Policy缓升的本地位置命令为零且不排他接管，旧链在非巡航阶段已有的外部MOTION角度/yaw前馈仍保留，速度目标仍只在CRUISE启用。现场把`localPositionValid`置1后，本地机体系命令会排他覆盖普通视觉/MOTION；direct-disarm、PROTECTED与ToF RAMP仍同拍硬归零。

Policy自定义触发必须同时发布`triggerSources/triggerEventSeq/triggerEventValid/primaryReason`；同一动作持续为高或reset后重现同一事件token都不会重放。自定义来源使用`FLIGHT_SEQUENCE_TRIGGER_POLICY_CUSTOM*`，不得伪装成K5或LoRa来源。

## 数据流与降级

### 视觉

cm_7_1 只有在检测器锁定且目标未丢失时发布 `visionTargetValid=1`。死区内位置误差归零但 valid 保持；目标丢失时先冻结最后误差，之后沿最后视向外推，yaw 和视觉速度归零。

cm_7_0 用 `visionSeq` 判新鲜：

- 新鲜且有效：正常位置/偏航闭环。
- 新鲜、曾有效且丢失未满 3 s：消费外推 X/Y 找回，yaw 为零。
- 从未有效、丢失超时、帧陈旧、起飞/缓降门关闭：误差归零。

板间C0POSE由cm_7_0从44B vision debug事务快照构造，wire仍为16B。位置资格只依赖跟踪/丢失与合法x/y；heading资格只依赖`orientationFresh`、朝向保护状态与合法yaw/置信度，两侧无效各自清零。`orientationFresh`复用原padding字节并定义为已有可信朝向基线且本帧未被拒绝，DTO地址、大小和DCache事务不变。

### 水平速度与 MOTION

光流 UART ISR 只喂解析器；`velocityEstimatorUpdate` 是光流样本的唯一前台消费者。KF 输出为机体水平航向系前向/右向 m/s。

MOTION 有两层前馈：vx/vy 直接形成速度目标；vx/vy 的新帧微分形成 pitch/roll 角度前馈；wz 直通 yaw，并可按相对转心偏置形成圆周速度。Core1 cm7_0启动身份先于8位wire序号裁决：STATUS必须先满足`LINK_OK`、保留位、故障tuple及信标tuple语义，非法帧不得绑定并立即fail-closed；在线绑定期间其它session一律拒绝，只有STATUS超时形成离线栅栏后，语义合法的非零session才可重绑，允许单板冷启动回到低值或同值。重绑立即撤销旧STATUS/MOTION基线，首个非零MOTION必须先经过同session显式零fence；重复/旧零帧不能带活历史非零运动。首帧、旧帧和超时重连均重锚定，避免指令微分冲击。300 ms 无 MOTION 后全部喂零。

KF 无效时速度环短时冻结最后角度修正，持续无效后归零，姿态/定高仍继续。

### ToF 与链路

ToF facade 负责姿态补偿、范围/时间域门控、无效冻结、速度滤波和链路健康。ToF 不健康阻止 launch。已进入CRUISE后，失效不足3s处于HOLD：定高冻结最后油门，光流速度估计使用最后可信高度维持短窗尺度，`altReached`、视觉位置环、MOTION速度/角度前馈和车辆追灯资格继续保持；起飞前HOLD仍不能提前放行。连续失效达到3s进入RAMP后才撤销`altReached`、归零水平运动并执行固定斜率缓降。

Core1 600ms无合法帧判失联。Core1失联、其报告Core2失联或STATUS bit7报告Core2姿态故障均在地面阻止发车，飞行中按该优先级进入锁存缓降；缓降撤销外部MOTION速度/yaw与pitch/roll微分前馈历史，但保留既有Policy显式缓降控制。Core1 STATUS bit3始终表示通用`requiredVisionFault`，并携带首因source/class；C1/C3/C4任一相机停帧、链路、bridge、协议、配置或标定等必需视觉故障立即阻止发车，闭环中进入既有锁存缓降。仅“当前架次尚未首次取得合格Core0位置”例外：所有模式保持定高并无限等待，不产生pose fault，Core1位姿依赖规划和水平追踪输出锁零；本架次一旦取得过位置，后续丢失仍按3秒保持、3秒归零后进入故障。模式3既有LoRa人工运动链不消费该规划门并保持原语义。heading单独超时也不属于视觉故障：只令TRACK归零，SEARCH仍可输出纯`wz`。

Core1 STATUS业务事实另有600 ms专属新鲜度和wrap-aware序列门，心跳、KVM或MOTION不能替其续鲜。stale后的非前进M2低帧只重锚wire身份，不刷新业务新鲜度、本地业务序号或M2低电平基线；只有随后前进的真实低STATUS才使M2请求事实有效。信标、Core2与通用必需视觉故障事实使用独立STATUS有效性，不依赖M2基线；信标语义序号只在`valid/count/searching/timeout`元组变化时递增。模式2/3 LoRa请求绑定当前系统模式，启动、模式边沿、超时或重连后必须先连续收到400 ms新鲜低电平且Core2未失联，随后新鲜高电平才可形成一次请求；陈旧或失联安全零不能重新武装。人工缓降一旦在正确模式和闭环飞行阶段形成，不再依赖HOME、独立运行或其它链路全正常；这些事实只能约束起飞，不能吞掉飞行中的人工缓降。

故障原因由cm_7_0首次触发锁存。ToF失效的3 s冻结阶段只报告健康异常，进入固定斜率RAMP后才锁存`LAND_TOF_FAILSAFE`。

## 参数消费

cm7_1 Flash owner统一管理page0～9五槽双银行、page10/11库槽selector、page14/15 runtime双银行和page16/17 runtime selector；page12/13保留给Core1协调日志。启动只恢复runtime，空库槽不写默认值。跨核参数邮箱提供库槽/runtime读取及五板SAVE/LOAD内部事务；PC公开面保持只读，且事务不检查飞行模式、停车、姿态或运动状态。Flash读写仍只在前台owner执行，ISR只搬运字节；selector和blob必须通过magic、版本、长度与CRC校验。

cm_7_1 是参数编辑与 Flash owner：

`config defaults → menu working copy → Flash v42 load → sanitize/local apply → paramToFlight snapshot`

cm_7_0 是飞控 consumer：

`snapshot → flightParamsSanitize → pidFlightControllerApplyParams → altitudeHoldApplyParams → IMUApplyParams`

闭环中只登记最新pending snapshot，离开闭环后才apply；launch/standby/clear使用独立seq边沿。视觉参数在cm_7_1前台即时apply，飞控参数经共享区下发。PC只读网关不会发布参数snapshot或改变本板runtime。

## 并发边界

- ISR/前台共享标志、计时和控制 snapshot 使用 `volatile`；多字段一致读取使用短 PRIMASK 临界区或 owner getter。
- `velocityEstimatorGet/IsValid` 的 getter 含短临界区，只能在前台调用，禁止进入控制 ISR。
- 共享内存写方 Clean、读方 Invalidate；各方向独立 cache line。参数区使用generation事务；跨两行的`flightToVision`使用独立32B odd/even generation marker按`busy → payload → committed`发布，菜单只在前后marker为同一非零偶数时接受快照；单拍碰撞与600ms以内停更保留last-good，generation连续600ms未前进后仅把快照标记不可用、标题转黄并禁止发车，不伪造全传感器故障；同generation不会恢复，只有新generation恢复可用。跨两行的`visionDebug`以`magic` BUSY/READY提交并用前后`seq`确认，碰撞沿consumer last-good自然超时；首次一致帧及cm7_1 boot变化后的首帧只建立会话seq基线，不把`__no_init`历史READY当作新事实。灯板控制事实使用饱和年龄，陈旧后只能由后续新提交seq恢复，系统tick完整回绕不会令旧事实复活。
- UART RX ISR 只取字节/解析/入队；发送与业务处理在前台。
- MT9V03X 公共图像由 ISR 更新；`image.c` 使用私有快照和有界 seqlock 重试，禁止为整帧复制关闭全局中断。
- Flash、IPS114、ToF 总线和阻塞 UART 发送不得进入 ISR。
