# 核内共享内存

五块双核板上 `cm7_0` 与 `cm7_1` 之间的 DTO 区域和发布规则。地址、结构大小和 cache-line 隔离由各目标 `project/code/comm/coreDataTransfer.h` 的静态断言守护。

## 共同规则

- 区域是 DTO，不是 owner context；调用方只经 `coreDataTransfer` facade 读写。
- 发布代数不是全局统一模板：事务区使用 generation/confirm 提交，部分状态区使用两次读取比较，其余区是一次 memcpy + cache 维护的普通快照；必须按下表选择对应读写入口。
- TryRead 失败不得把 last-good 快照伪装成全零或失链。
- DCache 操作只在允许的前台边界进行；ISR 不做大块复制或 cache 维护。
- 地址、结构大小和 cache-line 隔离由公开头静态断言守护；修改结构必须同时核对链接脚本与 map。

## 当前区域

| 板 | 地址 | 方向 | 语义 | 发布代数 | 大小契约 |
|---|---:|---|---|---|---:|
| Core0 | `0x28001000` | cm7_1→cm7_0 | vision observation | 普通快照 | 以头文件为准 |
| Core0 | `0x28001100` | cm7_0→cm7_1 | flight snapshot | 普通快照 | 64B |
| Core0 | `0x28001140` | cm7_0→cm7_1 | KVM status | 两次读取比较 | 32B |
| Core0 | `0x28001160` | cm7_0→cm7_1 | 全局参数协调state | magic + 双读一致 | 32B |
| Core0 | `0x28001180` | cm7_1→cm7_0 | 本板菜单全局参数request | magic + boot/sequence + 双读一致 | 32B |
| Core0 | `0x28001200` | cm7_1→cm7_0 | 参数/命令事务 | generation事务 | 456B DTO，含420B参数 |
| Core0 | `0x28001400` | cm7_1→cm7_0 | ^灯板Policy/Pose/调试快照；原padding字节偏移26现为`orientationFresh` | `magic` BUSY/READY + 前后`seq`事务；首帧仅建会话基线，consumer last-good使用饱和年龄 | 44B不变，≤128B断言 |
| Core1 | `0x28001000` | cm7_0→cm7_1 | Core0/key/altReached | 两次读取比较 | 32B单cache-line；尾部仅为padding |
| Core1 | `0x28001020` | cm7_0→cm7_1 | Core0 pose；位置/heading独立flag与时间线 | 普通快照 | 32B不变；本架次位置资格为consumer私有状态 |
| Core1 | `0x28001040` | cm7_1→cm7_0 | KVM status | 两次读取比较 | 32B |
| Core1 | `0x28001060` | cm7_0→cm7_1 | KVM ingress | 两次读取比较 | 32B |
| Core1 | `0x28001080` | cm7_1→cm7_0 | 本板菜单全局参数request | magic + boot/sequence + 双读一致 | 32B |
| Core1 | `0x280010A0` | cm7_0→cm7_1 | 全局参数协调state | magic + 双读一致 | 32B |
| Core1 | `0x280010C0` | cm7_1→cm7_0 | Core3参数路由资格、peer session与待协调request | magic + producer boot/publish sequence + 双读一致；首帧只建基线 | 32B独立cache-line |
| Core1 | `0x280010E0` | cm7_1→cm7_0 | Core4参数路由资格、peer session与待协调request | magic + producer boot/publish sequence + 双读一致；首帧只建基线 | 32B独立cache-line |
| Core1 | `0x28001100` | cm7_1→cm7_0 | plan + motionUnlocked/startupPhase/takeoffMotionEpoch + beaconSearching/searchTimedOut + producer boot generation | generation事务；先按非零producer代次隔离重启，再按wrap-aware seq更新last-good | 64B |
| Core1 | `0x28001200` | cm7_1→cm7_0 | beacon debug | 普通快照 | ≤128B |
| Core2 | `0x28001000` | cm7_1→cm7_0 | comm-to-control | generation + publishConfirm事务 | 64B |
| Core2 | `0x28001100` | cm7_0→cm7_1 | control-to-comm | generation + publishConfirm事务 | 40B |
| Core3 | `0x28001000` | cm7_0→cm7_1 | 链路状态、staged config与APPLIED消费确认 | ABI v8/bytes + boot generation + binding epoch + begin/end generation + 双读一致 | ≤0x400 |
| Core3 | `0x28001400` | cm7_0→cm7_1 | KVM CONTROL/EVENT SPSC | producer boot epoch；独立head/tail cache line；4个有效槽；slot sequence/commit | 0x240 |
| Core3 | `0x28001800` | cm7_1→cm7_0 | KVM ACK/MENU_STATUS SPSC | producer boot epoch；独立head/tail cache line；4个有效槽；slot sequence/commit | 0x240 |
| Core3 | `0x28002000` | cm7_1→cm7_0 | vision ready、APPLIED、planning、HEALTH latest、全局参数请求与state消费确认 | ABI v7/bytes + boot generation + begin/end generation + 双读一致 | ≤0x1000 |
| Core4 | `0x28001000` | cm7_0→cm7_1 | 链路状态、staged config与APPLIED消费确认 | ABI v8/bytes + C4 magic + boot generation + binding epoch + begin/end generation + 双读一致 | ≤0x400 |
| Core4 | `0x28001400` | cm7_0→cm7_1 | KVM CONTROL/EVENT SPSC | producer boot epoch；独立head/tail cache line；4个有效槽；slot sequence/commit | 0x240 |
| Core4 | `0x28001800` | cm7_1→cm7_0 | KVM ACK/MENU_STATUS SPSC | producer boot epoch；独立head/tail cache line；4个有效槽；slot sequence/commit | 0x240 |
| Core4 | `0x28002000` | cm7_1→cm7_0 | vision ready、APPLIED、planning、HEALTH latest、全局参数请求与state消费确认 | ABI v7/bytes + C4 magic + boot generation + begin/end generation + 双读一致 | ≤0x1000 |

表中数字只用于布局导航；变更裁决必须回到对应 `coreDataTransfer.h` 的宏与静态断言。

Core0～Core4各自保留统一参数owner双向邮箱：request=`0x28001C00`、response=`0x28001E00`，每半区`0x200`字节，总区域`0x400`字节，最大数据448B。帧含magic、ABI、producer boot generation、sequence、transaction ID、offset、CRC、operation、slot、target与状态；发布端Clean，读取端Invalidate并双读一致性确认。读取碰撞保留等待/重试，不能伪造成合法全零参数；地址、cache-line对齐和与下一共享区不重叠由静态断言约束。

菜单请求和全局协调状态不复用大块owner邮箱：Core0/Core1使用上表独立32B cache-line，Core2在既有双向DTO内发布，Core3/Core4在各自link/vision latest snapshot内增加request/state及独立序号。12B request携带origin boot/sequence、action和slot；28B state携带coordinator boot/sequence、原请求身份、transaction、phase、失败核心、ready mask和flags。action 3为板端只读`INSPECT_LIBRARY`：Core1复用五板`READ_META`顺序读取，不进入锁定、prepare、commit、apply或恢复日志；终态`transactionId`仅在该action下解释为槽摘要，bit0～4为同transaction有效mask、bit5～9为空mask、bit10～14为损坏或transaction不一致mask，结构尺寸与链路帧长不变。consumer必须同时检查新鲜度与boot身份；碰撞或陈旧时保留last-good显示，但安全门按未ready处理。

Core1的两条Observer参数桥严格分源：cm7_1 `paramSyncObserverRouter`分别消费Core3/Core4 endpoint状态与请求，再写入`0x280010C0/0x280010E0`；cm7_0 gateway只读这两条桥，禁止直接调用cm7_1 UART owner。cm7_1在全局state先见同boot基线、再见前进sequence后才向远端宣告READY，state停更300ms即撤销；桥以不慢于50ms的heartbeat推进publish sequence。cm7_0同样先以首帧建立producer boot/peer session基线，只有后续wrap-aware前进帧才接受READY或request，停更600ms、boot/session变化、非法flags或双读碰撞均撤销当前资格且不得重放旧request。普通参数邮箱和Observer桥在初始化时也读取保留request/response作为序号基线，只有同boot前进序号或明确的新boot事实可进入事务，读取碰撞继续保留last-good而不伪造零值。

参数邮箱承载库槽/runtime读取以及协调器内部的PREPARE、COMMIT、ACTIVATE、ABORT、FINISH、DECIDE和RECOVERY请求；PC公开协议仍为只读。producer boot、sequence、offset、长度、CRC和事务身份用于关联及完整性校验。板端缓存一致性、真实重启和读取时延尚未在实机上测量。

Core0的`orientationFresh`定义为`orientBaselineValid && orientRejectFrameCount == 0`，只复用既有44B DTO中的一个padding字节；地址、结构大小、`magic/seq`提交顺序和DCache Clean/Invalidate范围均不变。Core1的飞行episode位置资格不写入32B pose DTO或公开监督器snapshot，而由consumer以可信LAUNCHED边沿、pose epoch和wrap-aware序列私有维护；共享区读碰撞继续保留last-good，不能凭空解锁资格。

Core3/Core4的producer复位只发布新epoch和head，不写consumer独占tail，也不清共享slot；consumer先探测32B header，只有boot generation或publish seq变化才双读完整DTO，再接受同方向generation并同步自己的tail。旧epoch、错ABI、错payload长度、错slot sequence或commit均拒收。ABI v8包含全局参数request/state及既有vision、link、planning、HEALTH、KVM和APPLIED方向与地址；版本门阻止新旧双核混刷。cm7_0链路快照的`bindingEpoch`仍在每次物理observer离线栅栏后的合格HELLO重绑时递增。绑定边沿时，cm7_0清本地pending、重置自己生产的ingress并把egress consumer tail同步到当前单调head；cm7_1同步ingress consumer、清本地pending/KVM队列并撤销旧APPLIED背压身份，但不重置同一producer generation的egress head，避免`head-tail`无符号下溢使队列永久判满。旧owner事件不能越过新绑定。vision事实按dirty合并并以50ms空闲heartbeat维持新鲜度，link事实每10ms tick至多发布一次。vision ready、planning与HEALTH使用各自非零序号的latest-value发布，cm7_0只在序号变化且物理发送入队成功后更新本地消费基线；APPLIED保留独立`appliedConsumedSeq`背压。同generation停更600ms时cm7_0暂停wire前台与KVM搬运。600ms窗口仍须板端复核。

规划latest仍用于高频状态，但一次性边界拒绝另经既有cm7_1→cm7_0 egress可靠队列发送紧凑事件；单个112B slot可携带同一配置身份下最多44个拒绝trackId，cm7_1以1024个拒绝ID的本地backlog在共享队列满时保留并合并同tuple后续拒绝，再按44个ID分批推入共享四槽。该容量覆盖50fps、600ms新鲜度窗口内三个错相轨迹组每帧产生一批、每批32个ID的960个最坏输入；绑定、session或共享新鲜度变化时清除旧pending。cm7_0先消费可靠事件，再把全部待发拒绝合入同tuple且序号不早于拒绝帧的最新真实planning快照；因此即使共享latest已从拒绝帧N跳到普通帧N+1，wire仍以N+1的前进序号发送拒绝及N+1完整fresh候选，不会构造倒退帧，也不裁剪同拍接管候选。若32条wire容量已满，拒绝优先替换普通记录并置`truncated=1`，剩余拒绝随下一前进快照继续发送；若UART active占用且latest无法完整保留上一批拒绝，入队返回失败，上游不确认planning seq并在下一循环重试，禁止覆盖尚未发送的拒绝。该事件不改变四个共享区地址、vision DTO尺寸、112B slot或DCache事务。
