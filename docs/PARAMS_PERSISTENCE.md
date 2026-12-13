# 参数持久化

每块板的参数存储由同一个 owner 管理：live RAM、独立 runtime 和库槽 1～5。本文说明存储布局、五板联合 SAVE/LOAD 事务、Core1 的 PC 读取网关以及源码默认值的同步边界。具体字段和默认值以各板参数头为准，不在本文复制。

## 存储模型

每板参数存储由同一owner管理：live RAM、独立runtime和库槽1～5。启动只从runtime恢复；库槽不会自行覆盖runtime。空库槽保持`EMPTY`，不会自动写入源码默认值。

| 页面 | 用途 |
|---|---|
| 0～9 | 库槽1～5双银行 |
| 10～11 | 库槽selector journal |
| 12～13 | Core1协调事务日志保留区 |
| 14～15 | runtime双银行 |
| 16～17 | runtime selector journal |

数据先写非当前bank，执行DCache Clean、尾部填充和写后回读，再以CRC校验后的selector提交。selector或数据损坏时按已记录的事务状态恢复或fail-closed，不把读取碰撞解释成空数据。除Core1 v48一次性schema epoch重建外，历史有效库槽与runtime记录继续沿用各核既有规则；Flash首次为空时只初始化runtime默认值，五个库槽仍为空。

Core1 v48不再提供旧schema适配层。页18/19保存带CRC的双副本v48 schema epoch；两份均缺失或版本不匹配时，Core1先擦除并逐页确认参数资产页0～17为空，再建立v48默认runtime，最后逐份提交并回读epoch。因此v47及更早runtime、五个库槽、pending/rollback状态和页12～13协调日志均被明确丢弃，不会留下旧事务锁或表面有效但不可LOAD的槽。任一副本有效时不擦参数资产、正常加载v48 runtime，并在启动时尽力修复另一份；单副本修复失败仍使用健康runtime，下次启动继续补齐。两份epoch都损坏才执行默认重建。擦除失败、参数store初始化失败或最终仍无有效epoch时，本次只应用sanitize后的RAM默认，所有公开Flash读写与事务facade统一返回失败，下一次启动重新执行。v48首次引入时由2026-08-16 23:27:11读取的完整Core1 v46 runtime按字段名、类型和raw bytes固化131项旧参数，当时新增的C3/C4 KpWz为0、SignWz为C3 +1/C4 -1；当前源码默认、默认重建及Restore Defaults使用KpWz 0.025。合法已保存v48 runtime或库槽仍按原值加载并覆盖当前默认，本次控制律修复不升版本也不自动把0改成0.025；需要恢复观察源旋转时应在`C3 Gain/C4 Gain`逐项设置0.025并Save，以保留其它已整定参数。页20～21保持未使用。其它核的版本和启动行为不变。

## 五板联合SAVE/LOAD

Core1协调器接受Core0～Core4任一菜单发起的同号槽事务：

- `SAVE`：锁定五板live快照，分别写入同号库槽；现有runtime不变。
- `LOAD`：先验证五板槽完整一致，再提交五板runtime，并调用各板既有apply facade；Core2只有在安全停车态完成控制器重初始化后才返回APPLY成功。

事务仍检查五板可达、身份稳定、槽号1～5、Flash owner健康及无并发事务；协调器不预先检查停车、系统模式、姿态、发车状态或运动量。Core2若尚未进入参数安全应用态则保持APPLY待完成，协调超时按既有ABORT回滚，不能把“已排队”报告为LOAD成功；重启恢复FINISH及ABORT回滚同样只在安全态提交运行参数，并等待控制器重建完成后才finalize、解锁和应答。参数READY和mutation状态不门控发车、派发、Core2电机或蜂鸣；mutation锁只阻止参数编辑、本地Flash写和重复槽操作。

各板`Param Slots`页面统一为固定8行布局：标题、反相槽选择、五板槽状态、事务状态、隔离行和三行键位提示。`FULL`要求五板同号库槽均有效且具有一致的非零transaction；五板均空为`EMPTY`，有效/空混合为`PARTIAL`，损坏、transaction为0/全1或身份不一致为`INVALID`，链路、身份或读取失败为`UNAVAILABLE`。`TASK READY/IDLE`只表示协调器空闲，不表示槽位内容。页面进入、换槽和任意来源SAVE/LOAD结束后各触发一次只读`INSPECT_LIBRARY`，renderer只消费缓存结果并按脏行刷新，不周期清屏或轮询Flash。Core1～Core4菜单以活动参数revision刷新编辑工作副本，避免LOAD后首次编辑把未编辑字段覆盖为旧值。

K2/K3选择槽1～5，K1长按继续冻结五板当前live RAM并联合保存到库槽，runtime不变；各owner先按既有安全范围生成确定性的sanitize副本再编码，不以包含结构填充字节的整块`memcmp`拒绝合法live快照。K4短按联合载入，K5返回，K4长按无动作。`INVALID`槽禁止LOAD，但允许SAVE写入另一银行并以新selector覆盖修复。成功终态只在发起板反馈300ms：SAVE绿屏、LOAD红屏，均显示动作和槽号并吞键至物理释放；失败保留在槽页`FAIL Cx Ex`行，不弹全屏。事务期间仍允许只读导航，锁进入/退出边沿丢弃旧按键；复位后只要库槽或runtime仍有持久化pending，参数修改与本地Flash写继续保持锁定，直到匹配的FINISH或ABORT完成。

Core1页12～13协调日志仅在普通Flash读失败时保持fail-closed；若扫描确认存在magic已提交但字段/CRC损坏的日志记录，则保留扫描到的最新有效决策并重建日志；没有有效决策时重建为NONE。库槽/runtime selector中的pending身份不会被擦除，无有效决策时后续恢复按现有规则选择ABORT，因此日志损坏不会永久锁死SAVE，同时不会把损坏槽视为可LOAD。

若页12～13保存的是结构与CRC均有效、但属于旧事务的ABORT或FINISH决策，新板端SAVE在INTENT阶段不会用新事务身份覆盖它。Core1 owner会把旧决策的operation、transaction、target mask和slot返回给网关；网关暂停本次请求，按旧身份完成一次ABORT或FINISH清理，再以原请求的新transaction自动重试SAVE。旧ABORT的参与mask即使不含Core1，清理路由也必须追加Core1并最后执行，用于消费页12～13的协调日志。每次请求最多执行一次冲突恢复，且只有该次旧事务清理成功才触发重试；正常SAVE自身的FINISH不会再次启动SAVE。旧事务清理失败或重试后仍冲突时保持失败，不把清理成功误报为SAVE成功。

页10～11库槽selector日志采用相同的可恢复边界：真实Flash读取失败仍保持fail-closed；若仅存在一条损坏的已提交记录但扫描到独立有效的last-good selector，则擦除并用last-good重建selector日志，不触碰页0～9库槽数据或页14～17 runtime。若没有任何selector记录通过校验，则从五个槽的双银行中逐槽恢复可独立通过blob校验的数据，无法恢复的槽保持EMPTY；恢复目录的generation从1重新开始、transaction为0，下一次五板SAVE会写入统一的新事务身份。这样损坏selector不会令owner永久未初始化，INVALID槽仍禁止LOAD但可由SAVE覆盖。

旧版`transactionId=0` activation-only编码只保留用于识别和清理历史pending，不再是当前五板LOAD入口，也不作为可用的槽位激活能力；当前LOAD始终使用非零事务身份和runtime PREPARE/COMMIT/APPLY链。

## Core1读取网关

PC连接Core1下载器UART0，1 Mbps、COBS、协议v2。HELLO能力为`READ | LIBRARY_RUNTIME_SPLIT = 0x05`，不宣告PC写能力。

HELLO无应答时仅对幂等请求使用同一session、新sequence最多重试3次；收到合法但暂不可用的ACK后，在同一session内最多等待8秒恢复。协议错误、非法ACK、能力不匹配、boot变化或串口异常立即失败。

- 消息5～8分别读取库槽meta/chunk。
- 消息17～20分别读取runtime meta/chunk。
- 每个库槽独立读取五板；完整一致生成CSV，EMPTY、PARTIAL、CRC/schema/事务不一致或单核超时生成诊断JSON，并继续后续槽。
- runtime完整时生成第六套CSV，异常时生成独立诊断。

工具界面显示“完整套数/6”，通过临时目录和完成标记原子发布采集结果。PC业务动作仅保留“读取五槽与runtime并导出”和“将选定CSV同步到源码默认值”；没有板端写槽、载入或恢复默认控件。

Runtime META保留已提交来源身份：`sourceSlot=0`表示非库槽来源，`1～5`表示最后由对应库槽LOAD；`transactionId`保留该次提交身份。二者均不是reserved。PC读取只要求`sourceSlot`在0～5范围、可读会话中`pending=0`以及真正的reserved字段为0，不因合法库槽来源或非零transaction拒绝runtime。

读取和板端菜单事务均不产生控制安全门。真实链路丢失、执行器急停、姿态/数值安全门仍由各自owner独立处理。

## 当前blob版本

| 目标 | 当前版本 | 逻辑尺寸 | owner |
|---|---:|---:|---|
| Core0 | v42 | 参数420B；blob648B | cm7_1 `menuPersistence` |
| Core1 | v48 | 参数324B；blob340B | cm7_1 `visionParamsPersistence`；页18/19双epoch均无效时清空页0～17并重建默认runtime，旧库槽与事务一并丢弃 |
| Core2 | v9 | 参数160B；blob176B | cm7_0 `chassisParamsPersistence` |
| Core3 | v8 `C3VP` | blob38B；物理10词 | cm7_1 `core3VisionParamsPersistence` |
| Core4 | v2 `C4VP` | blob38B；物理10词 | cm7_1 `core4VisionParamsPersistence` |

源码默认值同步只修改本地源码，不经串口写Flash。默认值进入板端仍需重新构建并烧录；已有合法runtime会继续作为启动源。

历史错版决策见 [ADR-003](architecture/decisions/ADR-003-flash-version-mismatch-policy.md)。
