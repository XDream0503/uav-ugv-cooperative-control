# Core2 交互

记录 Core2 当前板载菜单、LoRa、显示、蜂鸣和调参交互。架构与owner见 [PROJECT.md](PROJECT.md) 和 [ARCHITECTURE.md](ARCHITECTURE.md)。

## 事实来源

交互真相来自 `chassisMenu*`、`menuKey*`、`loraRemote*`、`loraNavControl*`、`buzzer*` 和 `core0Loop.c`。默认值仍以配置头为准。

相关文件：`app/chassisMenu*.c`、`app/menuKey.c`、`app/buzzer.c`、`app/lightStrip.c`、`comm/loraRemote.c`、`comm/loraNavControl.c`。

## 本文不涉及

协议位见 [protocols](../../../docs/protocols/README.md)，控制参数默认值见 `config/chassisParams*.c`，物理接线见 [PINOUT](../../../docs/PINOUT.md)。

## 生产态板载菜单

菜单`Param Slots`页面统一显示反相槽选择行、五板整机槽状态和事务状态：`FULL`仅表示五板同号槽均有效且非零transaction一致，`EMPTY`表示五板均空，混合状态为`PARTIAL`，损坏或身份不一致为`INVALID`，链路/读取失败为`UNAVAILABLE`；`TASK READY`只表示协调器空闲。进入页面、换槽及SAVE/LOAD结束后触发一次只读检查，不在20ms渲染热路径轮询Flash。K2/K3选择槽1～5，K1长按把五板live RAM联合保存到库槽且不改runtime，并可覆盖修复`INVALID`槽；K4短按只载入完整`FULL`槽到runtime，K5返回；K4长按无动作。SAVE成功仅发起板绿屏300ms，LOAD成功仅发起板红屏300ms，保持期吞键至释放。事务期间允许只读导航，禁止参数编辑、本地Flash写和重复槽操作；锁边沿丢弃旧按键。

五键由1ms扫描、10ms消抖，前台消费短按/长按。IPS114和按键均由 `cm_7_0` 所有。

菜单、亮度、失控解锁和本板runtime保存不受上位机读取影响。路由或页面状态切换时仍把现存按压丢弃到物理释放，旧按键不能跨界重放。

### 状态表

| 页面 | K1 | K2 | K3 | K4 | K5 |
|---|---|---|---|---|---|
| WAIT_RS485 | 吞键 | 亮度− | 亮度+ | 吞键 | 吞键 |
| HOME | 短按保存本板runtime；长按以源码默认覆盖本板runtime并热应用 | 亮度− | 亮度+ | 进入页列表 | 短按保存；长按清失控锁 |
| PAGE_LIST | 返回HOME | 上一页 | 下一页 | 进入选项 | 保存并回HOME |
| OPTION_LIST | 返回页表 | 上一项 | 下一项 | 进入编辑 | 保存并回HOME |
| EDIT | 大减 | 小减 | 小增 | 大增 | 返回选项 |

上电进入 WAIT_RS485。Core1 RS-485与Core0转告状态均在线，或系统已进入MODE4时，迁移到HOME。等待页只允许调亮度，不能绕过发车或进入参数页。

HOME显示真实 `carRunState`：WAIT、485、LoRa或M4；不显示旧Flash字段 `controlSource`。左侧`YAWrad`显示六轴姿态解算的`wrapPi(yaw)`，单位为rad、范围为`[-pi,+pi]`；应用快照无效、姿态不健康或IMU序号停更超时时显示`--`，不以角速度或陈旧角度代替。显示新鲜度与运动授权正交，yaw控制关闭时仍会撤销停更数据的显示资格。参数页分为控制、LoRa/NAV和灯条等owner模型；页项以当前源码页表为准。

`Heading`页提供`Heading Kp`和`Heading Wlim`，单位分别为`s^-1`和`rad/s`，默认9.0与1.0。编辑后先进入pending，只在安全停止态重建控制器；应用参数本身不会重锁航向。

保存成功绿屏、runtime恢复源码默认红屏、清失控锁黄屏，反馈300ms且吞键。PID类编辑触发控制器reinit，车辆必须静止；reinit不会清除失控锁。亮度立即生效。

## LoRa驾驶与NAV

LoRa只在 `LORA_LINKED` 或 `MODE4` 驱动车辆；`FOLLOW_485` 中不能因遥控输入切换控制源。

| 输入 | `LORA_LINKED` | `MODE4` | `FOLLOW_485`调试 |
|---|---|---|---|
| 双摇杆 | 本地运动，仍受飞机LAUNCH门 | 本地运动，受本地解锁门 | 不驱动车 |
| S3+S4保持 | 新帧连续确认200ms后向Core0请求起飞/缓降 | 新帧连续确认30ms后切换本地锁定/解锁 | 新帧连续确认200ms后仅上送模式2缓降请求，不切源 |
| S4单按 | 开始/结束轨迹录制 | 同左 | 不驱动车 |
| S3单按 | 开始/停止回放 | 同左 | 不驱动车 |

组合键只由真实新LoRa帧推进，至少需要3个连续新帧；上电、重连、模式变化或一次触发后，必须先由连续全松新帧重新武装。联机确认后请求电平保持约700ms，以覆盖至少三次Core1到Core0的200ms STATUS发布机会；接收端每个高电平只消费一次。联机时请求的解释由Core0飞行阶段决定；Core2不得自行产生起飞或缓降语义。

LoRa超时立即软停。手动、录制、回放和FOLLOW_485统一执行“精确零`wz`锁向、非零`wz`旋转”；回放在录制基准轮速和去旋转模态后的编码器纠偏上叠加当前yaw闭环。累计编码器误差超限仍进入ERROR并停机，故障期间不消费后续回放帧，也不自动续播；运行期姿态故障只清yaw闭环修正并上报飞机，不中断合法底盘命令或要求重新授权。

## RS-485跟随

`FOLLOW_485` 没有本地驾驶交互。只有 Core1 命令同时满足：链路活、无ESTOP、ENABLE、LAUNCH，才允许运动。任何门失败同拍停车。

Core1是半双工总线主，每次命令只允许Core2回一帧。等待页、HOME和蜂鸣只观察该事实，不能改变总线主从关系。

## 蜂鸣与灯条

`buzzer` 是 BEEP_PIN 唯一owner，优先级：失控常鸣 > WARN > 本机初始化故障 > LoRa/NAV事件音 > 普通系统pattern。

参数读取不参与底盘运行或蜂鸣仲裁；电机仍只由真实链路、ENABLE、ESTOP、LAUNCH、重入屏障、姿态和数值安全门控制。

- WAIT_LINK：周期等待提示。
- MODE4：可辨别的本地LoRa兜底提示，不等同WARN。
- 飞机起飞/巡航/告警：由Core0意图经Core1转发。
- 失控锁：最高优先持续提示，直到人工清锁或复位。

^灯条亮度只在WAIT/HOME以10为步长快调；当前生产菜单不挂载Light页，也不挂载独立 `lightStripKeyScan`。参数页小数位同时覆盖当前值可辨识精度与细调步长，整数网格值不显示伪小数。光流补光灯已改为固定硬件调光，不再由固件初始化或调节。

## 调参固件

`CORE2_BUILD_TUNE` 下无生产菜单，编译期选择子模式：

| 模式 | 行为 | 板载键 |
|---|---|---|
| CASCADE | 速度→电流→PWM，仅选中轮 | K2/K3/K4/K5选FL/FR/BL/BR；K1回默认轮 |
| LORA_TEST | 只观察遥控和传感器，不控电机 | 空置 |
| CURRENT | 电流单环，仅选中轮 | 同CASCADE |
| OPEN_LOOP | 直接受限占空比，仅选中轮 | 同CASCADE |

调参状态仅在IPS114本地显示，不再发送项目级周期浮点串口流；LoRa业务UART保持独立。所有驱动型调参均需架空轮、限幅、急停准备，并仍经过失控保护。

## 复验清单

1. WAIT页不能进入菜单；全链在线或MODE4后正确进HOME。
2. HOME源显示跟随四态，断线/恢复自动更新。
3. 保存、runtime恢复源码默认、重启和坏blob行为一致；反馈期不穿透按键。
4. FOLLOW_485逐项断开ESTOP/ENABLE/LAUNCH门，车辆均立即停。
5. LoRa锁/解锁、超时、录制、回放、误差超限逐项验证。
6. 人工制造受控饱和前先架空轮；确认失控锁不会被reinit清除，K5长按先全停再解锁。
