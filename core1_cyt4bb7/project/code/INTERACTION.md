# Core1 交互约定

描述 Core1 的 KVM、远程按键、菜单页面、HOME 显示、RGB 和蜂鸣交互。实现 UI、按键或远程操控前读取本文件。

## 事实来源

菜单注册和交互以 `app/menuModel.c::menuBuildPages()`、`app/menuInput.c`、`app/menuRender.c`、`app/core1KvmRouter.c`、`app/rgbStatusLed.c`、`app/rgbAnimator.c` 的当前实现为准。跨核 UI 通则见 [MENU_UI_CONVENTION.md](../../../docs/MENU_UI_CONVENTION.md)。

相关文件：上述实现文件及其公开头、`config/configDisplay.h`、`vision/visionParams.h`、Core0及C3/C4 observer KVM codec。

## 本文不涉及

协议位域和 wire 长度见 [protocols](../../../docs/protocols/README.md)，参数默认值和范围见 `config/` 源码与 [PARAMS_PERSISTENCE.md](../../../docs/PARAMS_PERSISTENCE.md)，规划算法见 `planning/` 源码。

## 1. KVM 与输入 owner

- Core1没有本地物理按键。Core0是route authority，远程目标可为Core0、Core1、Core3、Core4。
- Core1 的 `core1KvmRouter` 是本机 route/session/epoch/lease/event/ACK 唯一语义 owner；菜单不得直接消费未校验共享字节。
- 输入owner只有在目标、boot session、route identity和租约全部有效时成立。Core3/Core4还必须同时`online`、`protocolCompatible`并具备KVM与MENU_STATUS双向能力，peer session/ACK/lease不得共用。
- Core1目标事件由router注入`menuKeyRemote`；Core3/Core4目标事件路由到各自专线。ACK表示业务动作已提交，不等待同步绘屏。
- `eventSeq`保留0为非法值并按32位wrap-aware顺序推进，`UINT32_MAX`后的下一合法值为1；重复event不重复执行，只回放已有终态ACK，gap、旧序列、错身份或失效租约必须拒绝，Core1与C3/C4必须使用同一排序规则。
- KVM 与规划正交：规划 REJOIN、轨迹过期或 CONTROL_STATUS 短暂失效不得撤销健康输入 owner。
- 共享快照短暂读碰撞不得制造一拍 NONE；可保持上一份好状态到明确租约/freshness 到期。
- 有效`desiredTarget`从Core1切到Core0/Core3/Core4时，Core1旧页面立即回HOME并清除页面、选项、滚动、阈值选择、保存反馈和残留按键。该动作不保存或擦除Flash，已热应用RAM参数继续有效；无效快照、`NONE`、owner/租约短窗和规划来源切换不触发回页。
- 当前session发生major/minor错误、无效HELLO或能力缺失时，旧CONTROL/EVENT、ACK和MENU缓存立即失效，router同拍撤销route、lease和owner，在途事件以`NO_LEASE`结束；desired target与session仍保留供诊断，不显示成peer restart。恢复完整HELLO后也不能恢复旧边框owner，必须等待新的上游CONTROL建立新租约。

正常边框颜色表达实际 owner，而非 desired target：

| owner | 颜色 |
|---|---|
| Core0 | 白 |
| Core1 | 绿 |
| Core3 | 蓝 |
| Core4 | 品红 |
| NONE | 黄 |

desired 与 owner 不一致时使用呼吸提示；目标无效只插短红缺口，不把一次瞬态改写成持续安全状态。

## 2. 按键语义

Core1沿用全仓 K1–K5 菜单语义，实际事件由 Core0 KVM 输入：

| 场景 | K1/K2 | K3/K4 | K5 |
|---|---|---|---|
| HOME | 按现有发车页规则移动焦点或无操作 | 进入页面列表/导航 | 进入菜单 |
| 页面列表 | 上/下选择页面 | 翻页或返回 | 进入所选页 |
| 普通参数页 | 上/下选择项 | 减/增当前值 | 短按返回；长按执行页面定义动作 |
| 阈值编辑器 | 选择 Lo/Hi/Exp 槽 | 减/增当前槽 | 长按保存并显示反馈 |

具体按键映射以 `menuInput.c` 为准。维护要求：

- PRESS/RELEASE/LONG 只能由输入状态机解释，router 不直接改参数。
- 撤销或超时生成的 RELEASE 不得冒充已消费事件。
- 普通页和阈值编辑即时热重载；Flash保存、恢复默认、清屏和反馈在前台尾段执行。
- 页面返回必须复位滚动窗口，避免沿用上个页面的不可见选择索引。
- KVM切走清理必须先丢弃全部锁存按键，再允许HOME消费新事件，禁止旧页面按键穿透。

## 3. 页面路由

菜单`Param Slots`页面统一显示反相槽选择行、五板整机槽状态和事务状态：`FULL`仅表示五板同号槽均有效且非零transaction一致，`EMPTY`表示五板均空，混合状态为`PARTIAL`，损坏或身份不一致为`INVALID`，链路/读取失败为`UNAVAILABLE`；`TASK READY`只表示协调器空闲。进入页面、换槽及SAVE/LOAD结束后触发一次只读检查，不在渲染热路径轮询Flash。K2/K3选择槽1～5，K1长按把五板live RAM联合保存到库槽且不改runtime，并可覆盖修复`INVALID`槽；K4短按只载入完整`FULL`槽到runtime，K5返回；K4长按无动作。SAVE成功仅发起板绿屏300ms，LOAD成功仅发起板红屏300ms，保持期吞键至释放。PC经Core1下载器UART0仍只读五个库槽和runtime，共计六套，不提供板端写槽、载入或恢复默认控件。

页面名称和顺序由 `menuBuildPages()` 单点注册。Core1当前交互分为以下职责组：

| 页面组 | 交互职责 | 参数 owner |
|---|---|---|
| `Bin/Cam` 与阈值编辑 | DetectMode、二值/Legacy检测、曝光与阈值 | image/检测器 |
| `Track` / C1/C3/C4 Border与目标门 | 三路关联、确认、独立发布施密特门、共享EdgeHold与三来源EdgeBand | tracker/continuity |
| C1/C3/C4 Gain与`Plan Limit/Shape` | 三来源独立平移增益；C3/C4另以`SignWz × KpWz × errRight`生成TRACK旋转，C1 TRACK固定`wz=0`；共用限幅、三轴slew、死区、平移最低速度椭圆、`WzMin`、SEARCH和输出整形 | navigator |
| `Plan Pose` | Core0RawPose动态中心及C1/C3/C4独立偏移 | pose supervisor/geometry |
| `Plan Sign` | C1/C3/C4分开的误差和Vx/Vy极性，C3/C4 Gain页各自编辑`SignWz`；`SearchSign`继续独立 | geometry/navigator |
| `Plan TD` | 三轴TD参数及Vx/Vy/Wz独立启用开关；在允许连续的目标/来源/导航状态边界内保留整形状态 | navigator |
| `Plan Disp` | Dispatch、plan timeout、SEARCH开关/超时、`UnlockMs`起飞后解锁延时、`FirstGo`首灯前模式与`FirstVx`前向速度 | takeoff gate + navigator + `cm_7_0` plan consumer |
| C3/C4 Profile | 两观察板独立中心、尺度、安装yaw、镜像、误差极性和fresh门 | observer profile/continuity |

约束：

- C1/C3/C4永久全开且均为必需视觉；不存在CamMode或SINGLE/DUAL菜单。
- `Dispatch` 是运行时持久化意图，但不能越过模式、屏障、identity、freshness、标定和数值门。
- `UnlockMs`以整数毫秒显示，短/长步长100/500ms；`FirstGo=0`（默认）表示延时后保持`LAUNCH=1`、三轴严格零速等待首灯，且不应用最低速度限幅，`FirstGo=1`保留按`FirstVx`直行的原模式；`FirstVx`显示两位小数，短/长步长0.05/0.20m/s。这些参数仅由Core1本地规划消费，不改变Core3共享配置身份。
- `C1 Gain`只编辑Vx/Vy；`C3 Gain`、`C4 Gain`分别增加`KpWz`和`SignWz`。`KpWz`单位为`rad/s/px`，范围0.0～5.0，短按0.001、长按0.010、固定显示3位；当前默认均为0.025，方向默认C3 `+1`、C4 `-1`。合法已保存v48 runtime仍优先于编译默认且不会自动迁移；旧runtime若保存为0，需在两页分别改为0.025并Save。`Plan Limit`仍沿用`VxMin/VyMin`名称、范围和步长：两者均正时分别作为平移最低速度椭圆半轴，仅一个为正时回退旧逐轴Min，两者均零时关闭平移下限；`WzMin`同时服务观察源TRACK与SEARCH。保存后立即热重载并按v48布局持久化。
- C3只应用自己的固定后视`Profile`外参，默认保持旧整机已验证的误差和平移极性，几何不消费Core0 heading数值；C4应用自己的固定外参后再按Core0 heading逆旋转。两源丢灯后的SEARCH方向使用各自控制误差的`errRight`，SEARCH输出增益和方向仍由独立参数控制。C3仍服从现有全局heading有效性门，heading失效时不输出TRACK。
- 相机Exposure细调/粗调为1/10，与Core0、Core3相机曝光入口保持一致。
- 任一来源变换参数、协议、配置身份、链路、相机或freshness不合格时统一归零并上报来源/类别；正常无灯和KVM失败不属于视觉故障。
- 普通项的小数位按当前值与细调步长共同推导；需要固定业务精度的项使用页面显式精度，整数/枚举项不显示伪小数。修改页名、顺序、步长或显示精度时，同步本文件和跨核 UI 通则；参数值不复制到本文。

## 4. HOME 发车页

### 4.1 布局

- IPS114使用`IPS114_PORTAIT_180`，与Core0一致、与Core3/Core4相反；逻辑画布为240×135。
- 左侧 camera viewport 显示 Core1 灰度图；离屏规划中心、死区和pose标记不绘制，不得钳到viewport边缘形成假标记。
- 左侧图下显示 `Src`、`ErrX`、`ErrY`，不得被图像覆盖。
- 右侧显示信标数、Core0/Core2与C1/C3/C4健康、目标来源、KVM owner、pose stage、fault source/class及`VX/VY/WZ`。
- 图像与文本之间只由 renderer owner 绘制约定边框/分隔线；禁止多个组件重画同一像素。

### 4.2 叠加层

- 实际规划中心：青色十字。
- 信标发布边界：黄色外框表示退出边界，青色内框表示进入边界；目标标注绘制在双框上层。
- 每条非零EdgeBand使用品红线显示其阈值；该线与Enter/Exit发布边框解耦，随新图像帧或参数变化重绘，位于灰度图之上、目标标注之下。
- Core0 pose：v48默认PoseOffset取自2026-08-16最新完整runtime，为C1 `5/-4`、C3 `46/-115`、C4 `-11.5/100`；位置映射仍需落在图像画幅内才绘制十字，不钳边，不受当前规划中心源、活动相机源或导航阶段影响；方向有效时再绘制方向线，实时与保持使用不同颜色。
- Core1四边EdgeBand与发布Enter/Exit默认全部为0，等效关闭本地边缘保持区和发布施密特边界；该默认不改变Core3/Core4独立边界，也不改变共享保持时长。
- 非选中已确认信标：黄色标记。
- continuity当前目标：fresh与EdgeHold保持使用不同颜色，品红只表示保持态。
- 未发车且运行时、链路、标定与heading事实健康时，HOME以独立display continuity完整呈现正式目标锁定行为：全来源统一首次评分、精确身份硬保持、精确身份消失后的全来源即时交接、仅全来源无候选时的EdgeHold及SEARCH均与正式算法一致。任一fresh候选均满比例接管；本地Core1当前目标以红色十字显示、EdgeHold为品红，其余候选为黄色；Core3/Core4为当前目标时本地画幅不伪造红标。显示状态不写正式规划continuity、不产生规划或派发输出；显示资格失效或进入发车状态时清空。
- 不显示跨相机投影目标；两块相机画幅不具备像素级对齐条件。

### 4.3 控制摘要

HOME必须区分：

- 当前C1/C3/C4 owner、三来源候选与唯一连续性目标。
- 三来源全空先EdgeHold，超时才进入仅wz的SEARCH；任一fresh候选同拍满比例接管，超时后归零。
- `NONE`、零输出屏障 `BAR`、仅OBSERVER_TRACK适用的远端派发锁 `RDL`。
- NONE/SEARCH/LOCK时HOME用紧凑槽显示Search开关、active/timeout、剩余时间、本地/远端usable、navigator/plan/Dispatch以及RX年龄，避免把“已进入SEARCH”和“已真实派发”混为一谈。
- 模式2的DELAY/PREBEACON/NORMAL属于单次飞行episode；PREBEACON在HOME以中性`1ST`显示，实际静止/直行由`FirstGo`决定。ToF HOLD、STATUS/链路短窗或切源/身份屏障可以让本拍归零，但不得让HOME表现为新一轮PostDelay。只有退出模式2、撤销发车或新架次才重建该生命周期。
- desired target 与实际 KVM owner。
- 物理链路丢失与协议/配置/标定不兼容。

不得只显示“在线”来代表可规划、可派发或可KVM。

### 4.4 刷新纪律

- HOME遥测、图像、按键dirty使用独立节拍；相机采集FPS不得由屏幕预览节拍反向修改。
- 按键引发的选择/数值dirty应同拍轻量反馈；Flash、清屏和完整渲染在尾段。
- 静态标题、背景、边框和滚动槽只在失效时重绘；禁止周期清屏或逐像素重画大结构。
- IPS114写入仅在 `cm_7_1` 前台，禁止进入ISR。

## 5. RGB 状态

RGB由 `cm_7_1 rgbStatusLed` 独占，`rgbAnimator`只提供起飞编排亮度意图。安全优先级高于正常KVM颜色：

1. 本地相机/初始化故障与飞控 IMUFAIL。
2. 必需链路失效。
3. PROTECT。
4. 初始化等待/ARMING。
5. 起飞编排动画。
6. 正常 KVM owner 颜色。

交互含义：

- 从未建立的必需链路：红慢闪；曾连接后断开：红快闪。
- 起飞等待：白色闪烁逐渐加快至常亮。
- 起飞爬升：白色常亮逐渐熄灭。
- 断联警告：红色高频闪。
- 高优先状态消失后恢复原KVM职责，不修改飞控安全状态或路由事实。

LED为共阳极、低电平点亮且有限亮约束；物理极性和PWM通道只在 `pinMap.h`/PINOUT 维护。

## 6. 蜂鸣

- Core1不拥有独立业务蜂鸣器；Core0给出的蜂鸣意图由 `cm_7_0` 原样按协议语义中转给 Core2。
- UI或规划不得私自把显示告警转换成新的蜂鸣安全语义。
- 蜂鸣码、系统模式和发车门必须来自同一份已验证 Core0状态快照；状态过期时不得沿用旧码。
- 具体意图枚举和传输字段见相应协议文档，不在本文件复制。

## 7. 交互变更验证

交互修改先审查router、menu、renderer和共享快照调用链，再集中构建受影响IAR配置；自动化UI Host回归已删除。

板端必须另验：

- Core0/Core1/Core3/Core4目标切换、route/epoch/session变化、租约到期和重复/gap事件。
- owner边框、desired呼吸、短红缺口与规划 REJOIN 正交性。
- 所有页面进入/返回、滚动窗口、普通编辑、阈值编辑、保存/恢复反馈。
- HOME在无图、停帧、Core3/Core4任一失链、配置不兼容、BAR/LOCK下的显示区分。
- RGB安全优先级、起飞动画恢复和Core2蜂鸣中转。
- 重视觉和频繁按键下无闪烁、无越界、无UART溢出、无规划漏拍放大。

源码审查和 IAR 构建通过只说明代码和工程没问题，实机交互要另外在板上逐项走一遍。
