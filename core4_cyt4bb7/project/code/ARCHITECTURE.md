# Core4 运行架构

说明 Core4 的启动、调度、状态机、视觉/专线/KVM数据流、参数consumer和并发边界。

## 事实来源

当前源码调用链优先。协议字节和参数格式由根协议/持久化文档持有。

相关文件：`app/core0Loop.c`、`app/core1Loop.c`、`app/core4Runtime.c`、`app/observerKvmBindingGuard.c`、`core4CameraService.c`、`core4VisionPipeline.c`、`core4Diagnostics.c`、`comm/core4LinkCore4.c`、`core4LinkProxy.c`、`core4LinkSemantic.c`、`core4CoreDataTransfer.c`、`core4KvmCore4.c`。

## 本文不涉及

不定义Core1三来源连续性、wire布局、默认引脚或菜单按键表。

## 分核与启动顺序

`cm7_0`先生成非零boot generation、清理本方向KVM ingress、初始化UART5 endpoint并发布链路快照，最后启动PIT_CH0 10ms。`cm7_1`按下列顺序启动：

1. `core4DiagnosticsDisplayInitEarly`：先让屏幕和方向可用。
2. 参数默认→CYT4 WorkFlash版本/长度/CRC校验→非当前或损坏blob恢复默认并verified写回→sanitize→活动参数初值。
3. 初始化菜单、DWT和RGB；DWT失败只降级观测，不伪报0us。
4. 初始化视觉pipeline和显式workspace。
5. 初始化核间link proxy、生成本核boot generation、清理本方向KVM egress，再初始化KVM。
6. 初始化相机；失败登记fault并进入限频重试。
7. 渲染HOME或3秒非阻塞故障清单。
8. 最后启动PIT_CH2 10ms，保证首次ISR前全部owner状态就绪。

## 调度

### ISR

- cm7_0 PIT_CH0：只累加链路核单写者tick。
- cm7_1 PIT_CH2：只调用 `core4RuntimeTick10msIsr`，累加感知核单写者tick并置提示位。
- cm7_0 UART5 RX：只调用 `core4LinkCore4RxIsr` 搬字节到端点SPSC ring。
- 相机IRQ：保持厂商驱动owner。
- ISR不复制整帧、不解析协议、不显示、不写Flash、不printf。

### 前台单轮

1. cm7_0轮询UART endpoint、解析协议，把online/protocol/config/control/overlay水平事实发布到共享快照；cm7_1的同名link facade只读取核间快照与KVM队列。
2. 更新本地 LINK_WAIT/STANDALONE/REJOIN 阶段。
3. 菜单tick和KVM CONTROL/EVENT处理。
4. 逻辑提交后立即flush ACK/MENU_STATUS。
5. 尝试消费相机完成帧。
6. 菜单revision变化时优先局部渲染。
7. 新帧执行配置帧边界Apply、视觉、tracker和轨迹投影。
8. 使用本epoch剩余预算flush数据TX。
9. 更新相机超时、FPS/耗时、参数状态、RGB和周期HUD/预览。

调度真相是tick无符号差值；`tickDue`仅提示，读清竞态不能导致时间丢失。

## 状态机

### 相机

| 状态 | 进入 | 行为 | 退出 |
|---|---|---|---|
| BOOT | 上电 | owner初始化 | init完成 |
| CAMERA_STARTING | 相机init成功 | 等首个应用快照 | 首帧→RUNNING；超时→FAULT |
| RUNNING | 正常消费 | 视觉/显示/链路 | 200ms无帧→FAULT |
| CAMERA_FAULT | init失败或帧超时 | 红快闪；未init时1s重试 | init成功等首帧；已init时连续3帧恢复 |

黑场/遮挡仍是有效帧，不能当作无帧。

### 链路阶段

- 初始最多2s为 LINK_WAIT；仍未ready进入STANDALONE，继续本板视觉和预览。
- 从STANDALONE恢复后需Core1 ready稳定2s，进入REJOIN并建立短规划屏障。
- 规划重入屏障不得撤销正交的有效KVM租约或在途ACK。

## 相机快照

`core4CameraServiceTryCapture` 保存 `CPUSS->unCM7_1_SYSTEM_INT_CTL[tcpwm_0_interrupts_59_IRQn]` 的完整原值，只清系统中断路由valid位，清finish flag并把公开 `mt9v03x_image` 按`dst[i]=src[22559-i]`复制到应用私有188×120缓冲，统一完成与旧Core1相同的180°采集方向归一化，再恢复完整原值。该私有快照同时供检测、tracker、规划坐标、HOME原图和阈值预览使用；下游不得再次旋转。UART5位于cm7_0，不与该快照临界区共享CPU中断入口。

- 禁止全局关/开中断；禁止使用逐飞计数式interrupt helper。
- 禁止引用绝对放置的 `mt9v03x_image_temp`。
- IRQ恢复后才运行视觉和显示。
- `appFrameSeq`、frameAge、FPS和漏帧估算是应用消费口径，不是硬件帧号或曝光时刻。

## 视觉与配置

Core4用同一应用快照运行 BinaryCC 或 Legacy Canny，再进入时间一致性tracker。四边施密特门优先于tracker边缘预测：Enter外新检测不建轨迹；已普通发布轨迹连续2帧越过Exit后退休并产生一帧只含trackId的拒绝事实；重新进入分配新ID并重新满足`ConfirmHits`。拒绝记录优先发送、不占普通`MaxBeacons`、不计confirmed/fresh/HUD，pending拒绝在分片发送层锁存到完整发出。EdgeBand只保留普通遮挡与非边界丢失，Core1正式下发默认`L/R/T/B=0/0/14/0`。pipeline是算法模式、detector输出、tracker和observation的唯一owner。

远端配置资格要求：online、协议兼容、非零owner session且存在合法staged config。共享配置与本地四阈值只在新帧边界组合Apply；模式真实变化会reset detector/tracker，重复tuple不重复清轨迹。匹配tuple真实生效后才标记APPLIED。

共享workspace显式复用大缓冲；visit map常驻，BFS与Canny中间区按阶段union复用。不得把协议 `MaxBeacons` 当内部对象容量。

对Core1只发布规划轨迹和真实HEALTH；本地独立观察可继续显示，但不能绕过Core1的三来源连续性和最终派发门。HEALTH由cm7_1以非零`healthSeq`发布到共享区，cm7_0只在序号变化且物理发送入队成功后更新本地消费基线，并在前台经observer链发送；HEALTH、vision ready与planning不再回写零消费者确认字段。APPLIED以`appliedConsumedSeq`背压同owner的未消费tuple；owner变化时允许新owner真实tuple覆盖旧pending，避免跨session死锁。

## 核间共享、专线与KVM

固定共享区全部经`core4CoreDataTransfer` facade访问，32字节cache-line对齐且互不重叠：cm7_0→cm7_1发布链路事实，cm7_1→cm7_0发布vision/APPLIED/规划事实；KVM CONTROL/EVENT与ACK/MENU_STATUS分别走独立SPSC队列，每队列有4个有效slot。快照携带ABI version/payload bytes，发布端Clean，读取端先探测首个32B header，boot/seq变化时才Invalidate并双读完整DTO；vision变化按dirty合并，空闲50ms heartbeat，cm7_0链路快照每10ms tick至多发布一次。ABI v4链路快照增加单调`bindingEpoch`，每次合格HELLO在离线栅栏后重绑都递增，即使冷启动session数值与旧值相同也能形成明确核间边界。队列以producer boot epoch、单调head/tail和逐slot sequence/commit发布，producer复位不写consumer tail、不清slot。物理绑定边沿时，cm7_0清pending并重置ingress、把egress consumer同步到当前单调head；cm7_1同步ingress、撤销本地KVM队列和旧APPLIED背压身份，不重置同代egress producer head。读取碰撞保留调用方last-good，不伪造全零事实。同boot publish seq停更600ms时cm7_0撤销vision资格并暂停wire前台Poll/Flush和KVM搬运，让Core1按Observer V3时序失链；恢复后沿用原UART session。只有boot generation真实变化才重建endpoint/session。boot generation使用每核独立的保留计数器及反码校验。facade在两核分别维护core-local诊断快照，累计操作样本数、总/最大DWT周期及无效计时样本；DWT不可用或运行中停走时显式记invalid，不伪报0周期，共享DTO和wire不承载该诊断。

当前共享ABI为v7：v6的全局参数状态/请求保持不变，新增`paramGlobalStateConsumedSeq`，使cm7_0保留终态直到cm7_1明确消费；v5的边界拒绝可靠egress事件同样保持不变。单个拒绝事件仍携带同tuple的多个拒绝trackId；cm7_0先消费事件，再将其合入同tuple且序号不早于拒绝帧的最新真实planning快照，避免latest覆盖或倒退序号丢失，并保留该最新帧的完整fresh候选。

UART5速率由协议权威与编译门持有，RX进入cm7_0端点有界SPSC ring；前台每轮解析和TX均有字节/信用上限，避免无界突发。只有cm7_0 UART owner写串口；cm7_1的视觉、菜单、参数和显示不得直接访问UART，也不跨核复制整幅图像。

KVM资格只依赖：链路online、协议兼容、KVM+MENU_STATUS capability和直接CONTROL租约。EVENT还必须匹配本机session、route session/epoch和target=4；同boot session去重，终态ACK可重放。CONTROL_STATUS中的`desiredTarget`与`ownerTarget`分别占用独立字节，只门控规划/系统观测，不续租KVM。`observerKvmBindingGuard`同时观察`ownerSession`与`bindingEpoch`；任一变化均清Runtime pending，已有身份发生变化时还必须Revoke旧route/expectedSeq/完成ACK，即使cm7_1未采到中间offline快照也不能跨binding继承KVM状态。

## 显示与诊断

`core4Diagnostics`独占IPS114/RGB，并负责cm7_1通用DWT首次初始化与换算API；`core4CoreDataTransfer`只在各核ensure/read DWT以维护core-local共享操作诊断，cm7_1已启用计数器时不得清零：

- HOME保持相机/原始预览，即使专线未ready也不阻塞到等待页。
- HUD、菜单和预览使用dirty-slot/独立画幅周期；状态内不周期清屏。
- overlay只绘制落在Core4画幅内的中心、死区和pose；Core0位置有效即可按原始位置加Core4独立偏移绘制十字，方向有效时才绘制经Core4标定变换的方向线。pose显示不依赖`CenterSrc`、活动相机源或导航阶段；方向无效不抑制位置十字，离屏事实不钳边，跨相机Shadow不显示。
- 外框、分割线和目标十字有明确像素owner，避免重叠擦写。
- RGB只表达相机、链路、活动源和屏障事实，不改变控制。

## 参数consumer

C4VP v2 payload保持不变，外层page0～9/page10～11为五槽参数库及selector，page12/13保留，page14/15/page16/17为独立runtime及selector。启动只加载runtime；升级旧五槽时保留全部库并复制旧active，合法旧page0同时导入runtime和库槽1。菜单只以上电后真实保留boot generation和单调sequence上送整机请求，Flash owner仅执行Core1协调的前台事务；状态身份不匹配、协调器重启或链路重新绑定会明确取消本地请求，禁止重连后重放。参数事务不恢复安全停车门或默认值写入入口；mutation lock同时包含RAM staging、库/runtime selector的持久pending，以及selector未就绪/读取不确定状态，复位恢复或存储事实重新确定前只允许菜单只读导航。活动参数revision变化后，菜单在锁释放时整包刷新编辑工作副本，避免单字段编辑覆盖LOAD所得其它字段。外部发起事务时槽位页显示全局BUSY，SAVE/LOAD任意终态后重新INSPECT并刷新摘要，不生成本板成功反馈。Core1物理端点在clear/rebind/protocol fail/timeout边沿清除该peer排队请求，只有当前online、协议兼容且声明参数能力的绑定可被消费。库selector存在合法last-good时可修复损坏的新记录；无合法selector时可从逐槽已验证数据页重建。独立runtime selector损坏仍fail-closed，不以旧记录替代当前运行事实；同步邮箱和低优先级路由不得进入ISR。

| 字段 | consumer | 生效 |
|---|---|---|
| Exposure | camera service setter | 前台revision变化时 |
| Binary/Legacy阈值 | vision pipeline | 下一成功帧边界 |
| HUD/Preview/Stats周期 | runtime/diagnostics | 活动参数revision后 |

Flash只在启动或前台菜单动作访问；ISR永不访问Flash。

## 安全不变量

- Core4发送白名单不包含运动、安全和系统模式命令。
- 协议/APPLIED/control事实不足时fail-closed，不伪报online、READY或有效目标。
- KVM、规划、相机和显示是正交有效域；一个域的证据不能证明另一个域。
- 任何性能结论必须带DWT有效、时钟、样本和板端条件。
