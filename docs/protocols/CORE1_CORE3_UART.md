# Core1 ↔ Core3/Core4 Observer UART

Core1 与两块观察板之间的两条专线，各 4 Mbps，协议 major 3 / minor 2。三端 `observerLinkProtocol.h/.c` 必须保持一致。

## 契约

- Core1 `cm_7_1`独占两个彼此隔离的endpoint：UART5/P02绑定source3/Core3，UART6/P03绑定source4/Core4。Core3/Core4各由`cm7_0`独占UART5/P02；两条实线均按TX→对端RX交叉。RX ISR只入各自环形缓冲，解析、配置、KVM和发送均在前台。
- 业务速率由 `OBSERVER_LINK_UART_BAUDRATE` 定义为 4 Mbps。每条链路独立维护session、sequence、freshness、配置身份、分片重组、诊断、TX预算和KVM队列。
- 消息族包括 HELLO、心跳、诊断、配置快照/ACK、KVM、规划轨迹分片、控制状态、健康状态和视图overlay；普通`TRACK_FRAGMENT`已删除。
- 规划轨迹的`retainedCount`包含普通轨迹和一次性边界拒绝记录；`confirmedTotal/freshTotal/freshLeft/freshRight`排除拒绝记录。拒绝使用18字节记录状态字bit12，只允许`trackId + BORDER_REJECTED`，其它字段必须为0，且不占普通`MaxBeacons`配额。拒绝优先进入最多32条的快照，并在观察板发送队列中锁存到完整分片发出；`truncated`表示仍有记录未保留。Core1完整重组后按普通记录数复核`MaxBeacons`，缺片、tuple不一致、重复ID、非法组合或非法数量均拒收。
- HELLO 的major/minor、capability、session、source和role先建立兼容身份；major不是3、minor不是2、source/role与endpoint不符或capability缺失时严格fail-closed，不保留旧minor兼容。在线绑定期间其它session一律拒绝，不能用数值更大的延迟HELLO抢占当前peer。600ms超时进入离线栅栏时先清协议、配置、健康、规划、KVM和`packetSeq`业务基线；此后只有身份完全合格的HELLO才能用任意非零session重新绑定，因此单板冷启动回到低值或同值不会永久互拒。重绑后必须重新取得精确CONFIG/APPLIED、fresh HEALTH和完整fresh PLANNING，Core1现有安全重入屏障保持归零，旧业务事实不能直接恢复。绑定态内`packetSeq`必须非零且wrap-aware前进，重复或旧包不能续鲜链路或业务事实。真实单板掉电重连时序及整机恢复仍需板端证据，不以Host或IAR结果代替。
- Core1 是共享视觉配置owner。每个endpoint发送“公共算法配置+本观察板profile”，配置身份显式包含本endpoint的`sourceId`与`profileVersion=1`；观察板只能接受自身source、stage并在帧边界apply，再用精确revision/hash/DetectMode/APPLIED tuple回应。revision按非零32位wrap-aware顺序演进，C3/C4配置身份不能互相续鲜。
- KVM的`desiredTarget`与`ownerTarget`为两个独立`uint8_t`，Core3=3、Core4=4、NONE=`0xFF`，不得用位域复用二者。
- Core1仅把`online && protocolCompatible && KVM/MENU_STATUS双capability`视为观察板KVM资格。当前session的错误major/minor、无效HELLO或能力缺失会立即清除该endpoint旧CONTROL/EVENT、ACK和MENU缓存；transport可继续显示online供诊断，但router必须在Ingress和Finalize同拍撤销route、lease与owner，在途事件以`NO_LEASE`终结且不得伪装成peer restart。恢复完整HELLO后仍保留desired target和诊断身份，但旧缓存/租约不复活，必须收到新的上游CONTROL才可重新取得owner。
- view overlay中的Core0位置和方向有效性相互独立：Core1按目标观察板给原始位置加独立PoseOffset，映射结果必须同时位于`X=0..187、Y=0..119`才携带POSE，任一轴越界即隐藏且不钳边；只有方向有效时才携带方向，保持态显式标记HOLD。C3/C4方向直接编码Core0经过全局`HeadSign/HeadOff`后的raw heading，不使用观察相机的`mountYaw/mirror/FwdSign/RightSign`控制外参。配置中的死区半径必须满足`ExitRadius <= EnterRadius`，仅`ExitRadius > EnterRadius`非法。`sourceFrameSeq`只约束SELECTED目标与视觉帧身份，无SELECTED时不能抑制pose/中心叠加。
- 规划快照在发送期间冻结；分片不完整、重复冲突、身份变化、超时、非法数值或未标定时不得进入三来源continuity/派发。
- KVM 的 CONTROL/EVENT/ACK/MENU_STATUS 与规划事实正交；ACK 表示业务动作已提交，不等待 LCD 完成绘制。
- Core3/Core4核内对边沿消息使用双向独立有界SPSC队列；链路/配置/控制/overlay与vision/APPLIED/轨迹使用分方向快照。物理owner session变化是独立队列边界：cm7_0清本地pending并重置ingress producer、把egress consumer同步到当前单调head；cm7_1只同步ingress consumer并撤销本地KVM队列，不重置同一producer generation下的egress head。任一核重启或共享publish seq超时均撤销对应资格，不把读碰撞伪造成合法全零事实。
- Core3/Core4不拥有LAUNCH、ESTOP、systemMode或运动输出。

## 修改入口与门

| 任务 | 必读/验证 |
|---|---|
| wire/capability | 三端 `observerLinkProtocol.h/.c`、静态断言和IAR联动构建 |
| endpoint/session/config | `observerLinkCore1Endpoint`、C3/C4 facade、源码审查和三板链路证据 |
| KVM | `core1KvmRouter`、`core3KvmCore3`、`core4KvmCore4`及三板交互证据 |
| 规划轨迹 | `beaconTargetContinuity`、三来源geometry、planning reassembly源码与板端完整快照证据 |
| 物理端点 | [PINOUT](../PINOUT.md) |

字段布局和长度以协议头静态断言与两端codec源码为准，不在本文维护第二份数字表。

## 参数库与runtime扩展

Observer HELLO能力包含参数同步能力位。Core1在链路已绑定且能力匹配时发送低优先级库槽/runtime读取、只读`INSPECT_LIBRARY`及五板SAVE/LOAD协调请求；不检查整机停车或运行状态。3.2参数分片头携带owner `payloadCrc32`，Core1要求同一响应的总长、CRC、target、owner boot和sequence一致，旧快照不得完成新读取。

Core3/Core4菜单恢复`Param Slots`只读导航与联合SAVE/LOAD入口，不提供整机恢复默认值动作。真实4 Mbps双链并发、物理重启和读取期间Flash变化尚未在实机上验证。
