# Core0 交互说明

记录 Core0 当前按键、页面、显示与反馈行为。参数默认、范围和持久化迁移不在本文复制。

## 事实来源

页面注册以 `app/menuModel.c::menuBuildPages()` 为准；按键以 `app/menuInput.c` 为准；显示以 `app/menuRender.c` 为准；菜单调度以 `app/menu.c` 为准。

相关文件：`app/menu.h`、`menu.c`、`menuInput.c`、`menuModel.c`、`menuRender.c`、`menuKey.c`。

## 本文不涉及

飞行状态机属于 `flight/` 源码，参数默认值和钳位属于 `config/`、`params` 源码，Flash schema 见 [PARAMS_PERSISTENCE](../../../docs/PARAMS_PERSISTENCE.md)，协议位域见 [protocols](../../../docs/protocols/README.md)。

## 页面状态

菜单状态为：`HOME → PAGE_LIST → OPTION_LIST → EDIT`，另有从 HOME 进入的 `THRESH_EDIT`。开机先在 ESC arming 阶段显示进度，arming完成后在ToF完整复位与初始化重试阶段显示 `TOF INIT`；两个阶段均忽略按键，完成后进入 HOME。ToF 默认 3 s 尝试截止后继续启动并进入现有失败汇总，发车门保持关闭。

HOME 显示当前图像/检测结果、飞控状态、姿态、高度、水平速度、ToF、Core1/Core2 链路和本地/远程按键目标。KF 速度无效时速度值使用失效颜色提示，不代表光流 UART 一定无帧。

cm7_0飞控快照的单拍读写碰撞保留上一份一致快照，不会把页面瞬时刷成全传感器丢失；只有已确认的发布generation连续600ms未前进才转为黄色未就绪并按断联语义禁止发车，新generation到达后自动恢复。

已进入CRUISE后，ToF短时失效会继续显示ALT/ToF告警，但HOLD阶段只冻结定高油门，水平控制和车辆追灯仍运行；只有连续失效达到3s进入RAMP后才撤销运动资格并显示缓降故障原因。

## HOME 按键

| 按键 | 短按 | 长按 |
|---|---|---|
| K1 | 进入页面列表 | 直达 Core1 操控目标 |
| K2 | 触发当前检测模式的视觉标定；成功后由前台保存 | 直达 Core3，并在 owner 建立后自动进入阈值编辑页 |
| K3 | 进入 Core0 阈值编辑页 | 直达 Core4，并在 owner 建立后自动进入阈值编辑页 |
| K4 | 保存全部参数到本板runtime，绿色反馈 | 以源码默认覆盖本板runtime并热应用，红色反馈 |
| K5 | 请求发车 | `CLOSED_LOOP` 时请求回待机并停桨 |

发车前会检查 Core1 在线且 Core2 未报告断联；失败时拒绝发车并显示红色反馈。ToF/姿态等最终发车门由 cm_7_0 安全状态机再次裁决。

飞行中姿态保护、必要链路触发缓降、模式2/3人工缓降或ToF进入固定斜率RAMP会在Core0屏幕锁存故障原因页。故障页首次进入时清屏并绘制静态布局；稳态只在原因或安全状态变化时定宽更新槽位，不受100 ms LCD节拍驱动整页重画。动态reason与state槽使用8×16字体，source槽使用6×8字体和8像素清除区；每个槽更新时独立恢复字体，避免`SRC`与`STATE`重叠或状态残字。该页期间只有K5有效：短按在释放沿确认，按住达到1秒也确认；输入扫描在判定前不得被页面逻辑清零。第一次K5只确认原因、清屏并重建HOME，不触发发车。ACK后全部残留键必须物理释放才可重新计时，同一持续故障不会再次弹出；回到HOME后下一次独立K5才按正常发车门处理。

模式3中 K5 短按只进入 armed-idle，四路维持 `Thr Min`；后续起飞或缓降由车端组合键请求按起飞阶段解释。待起飞请求仍要求完整链路就绪；已经飞行后的模式2/3组合键缓降只依赖请求自身新鲜度、正确模式与闭环状态，不受KVM操控对象或Core3等其它链路瞬态影响。请求只在当前系统模式分支消费，每个高电平只消费一次；模式边沿会清除重装资格，随后必须连续400ms收到真实新鲜低电平且Core2在线，才重新武装。缓降期间车端锁定、视觉位置闭环关闭，落地后回 `DISARMED`。

上述触发、灯音和到顶门统一由`flightSequenceCoordinator`输出。现场需要改变起降行为时只编辑`flightSequencePolicy.c`；Policy可直接读取^灯板位置、信标数量、是否寻灯及寻灯超时等独立事实，不需要修改菜单、ISR或PID。新增触发需同时填写自定义来源、稳定事件序号和首因；持续高电平及reset后的同一陈旧事件不会被重复消费。

## 远程操控

- 只在 Core0 HOME 用长按选择远程目标：K1 直达 Core1，K2 直达 Core3，K3 直达 Core4。
- K2/K3 选定远程目标后，必须等 route accepted、lease valid 且 active target 匹配，才自动发送一次既有 K3 短按事件；该事件与实体按键共用序号、在途锁和终态 ACK，不在 owner 建立前抢发。
- 远程目标位于HOME时K1长按直接返回Core0；进入远程子页后K1长按按键会转发给目标。子页先返回远程HOME，再以K1长按退出远程目标。其余K1..K5短按/长按编码后，经共享内存交给cm_7_0，再由板间UART转发对应目标。
- HOME 边框/标签指示当前操控目标及远端链路状态；远程模式不进入本地 Core0 子菜单。
- 启动/故障汇总、反馈保持、路由切换/重建、ACK在途窗口、freshness失效和自动进入阈值页等边界都把实体键丢弃到真实释放，持续按住K5不能跨过边界重新累计并触发发车；释放后必须以一次全新的按压开始下一动作。

## 菜单导航

| 页面 | K1 | K2 | K3 | K4 | K5 |
|---|---|---|---|---|---|
| 页面列表 | 进入选项 | 下移 | 上移 | 回 HOME | 保存并回 HOME |
| 选项列表 | 进入编辑 | 下移 | 上移 | 回页面列表 | 保存并回 HOME |
| 参数编辑 | 加大步 | 加小步 | 减小步 | 减大步 | 确认并回选项列表 |
| 阈值编辑 | 加大步 | 加小步 | 减小步 | 减大步 | 短按切换 Low/High/Exposure；长按保存回 HOME |

从二级列表返回页面列表时必须按当前页索引重新夹紧滚动窗口，保证当前页仍可见。

## 当前 16 个参数页

菜单`Param Slots`页面统一显示反相槽选择行、五板整机槽状态和事务状态：`FULL`仅表示五板同号槽均有效且非零transaction一致，`EMPTY`表示五板均空，混合状态为`PARTIAL`，损坏或身份不一致为`INVALID`，链路/读取失败为`UNAVAILABLE`；`TASK READY`只表示协调器空闲。进入页面、换槽及SAVE/LOAD结束后触发一次只读检查，不在渲染热路径轮询Flash。K2/K3选择槽1～5，K1长按把五板live RAM联合保存到库槽且不改runtime，并可覆盖修复`INVALID`槽；K4短按只载入完整`FULL`槽到runtime，K5返回；K4长按无动作。SAVE成功仅发起板绿屏300ms，LOAD成功仅发起板红屏300ms，保持期吞键至释放。

| 页 | 交互职责 |
|---|---|
| `Vision/Cam` | `DetectMode`、目标中心/朝向、误差极性、Legacy Canny 阈值、曝光 |
| `BinaryCC` | BinaryCC 阈值、面积、亮度、几何/Hu/朝向筛选 |
| `Vision Track` | 朝向保护、轮廓门、死区、丢失冻结与外推 |
| `Throttle` | 基准/上下限油门与姿态基准 |
| `Angle PID` | pitch/roll 角度环与角速度目标限幅 |
| `Vision Comp` | 视觉误差姿态补偿 |
| `Rate PID PR` | pitch/roll 角速度环、控制限幅与前馈 |
| `Yaw Rate` | yaw 角速度环和 gyro LPF |
| `Pos Loop` | 视觉位置外环与速度/角度限幅 |
| `Pos Vel` | 水平速度内环 |
| `Yaw Angle` | 灯板朝向角度环 |

HOME图像中，可信朝向使用红线；目标仍有效但朝向基线暂时失效时，最后方向改用灰线，且控制侧yaw误差保持归零；目标丢失后不绘制方向线。
| `Alt Gain` | 定高位置/速度双环与输出限幅 |
| `Alt Config` | 高度目标、有效距离、超时、滤波和 ToF 创新门 |
| `Posture` | 姿态和角速度安全阈值 |
| `FF/Switch` | MOTION 速度/角度/yaw 前馈、圆周偏置、视觉位置开关 |
| `System` | 空地系统模式 |

`DetectMode` 在 BinaryCC 与 Legacy Canny 间切换；当前默认由 `configVision.h::VISION_DETECT_MODE_DEFAULT` 决定。页面中的 `isVision` 项在 cm_7_1 前台本地应用；飞控项通过参数 snapshot 发往 cm_7_0，闭环时延迟到离开闭环后应用。

## 显示与反馈约束

- IPS114使用`IPS114_PORTAIT_180`，与Core1一致、与Core3/Core4相反；逻辑画布为240×135。
- HOME 固定文字只在 dirty/状态变化后重画，避免周期空刷闪烁。
- 图像、分割线、状态文字的坐标按闭区间核对，禁止覆盖相邻区域。
- 保存为绿色反馈，恢复默认/发车拒绝为红色反馈；反馈保持数百毫秒后回当前页面。
- 参数列表使用15字符定宽显示，小数位同时覆盖当前值可辨识精度与细调步长；整数网格值不显示伪小数，非网格整定值不丢失有效小数，槽宽不足时只缩减小数位。HOME 仪表使用业务短格式。
- Legacy Canny 与 BinaryCC 的 Low/High 在普通菜单和阈值编辑页共用细调/粗调 `1/10`，避免两条入口调节分辨率不一致。
- RGB 与蜂鸣的跨板编排由 Core0 状态经 Core1/Core2 执行，不由 IPS114 菜单直接驱动。
