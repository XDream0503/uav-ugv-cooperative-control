# Core4 交互

记录 Core4 的远程KVM菜单、HOME/HUD、阈值编辑、显示和RGB语义。Core4没有本地按键。

## 事实来源

当前 `core4Menu*`、`core4KvmCore4*`、`core4Diagnostics*` 与runtime编排为准。

相关文件：`app/core4Menu.c`、`app/core4Diagnostics.c`、`comm/core4KvmCore4.c`、`app/core4Runtime.c`。

## 本文不涉及

不定义Core1实体按键扫描、KVM wire字段、视觉参数默认值或Core1仲裁UI。

## KVM资格

Core1 HELLO必须声明KVM和MENU_STATUS capability，且Core4持有匹配session/route/target的直接CONTROL租约。心跳、配置、诊断和CONTROL_STATUS都不能续租。

不合格EVENT不进入菜单。断链会中止编辑并回HOME，不触发Flash保存；当前RAM热调值保留到重启或后续编辑。有效`desiredTarget`从Core4切到另一合法核心时也立即回HOME，复位页面/选项/滚动/阈值选择并结束保存反馈；`NONE`、owner短窗、租约失效和临时读失败不单独触发，已完成保存和RAM热应用不回滚。

## 页面与按键

`Param Slots`页统一显示反相槽选择行、五板整机槽状态和事务状态：`FULL`仅表示五板同号槽均有效且非零transaction一致，`EMPTY`表示五板均空，混合状态为`PARTIAL`，损坏或身份不一致为`INVALID`，链路/读取失败为`UNAVAILABLE`；`TASK READY`只表示协调器空闲。进入页面、换槽及SAVE/LOAD结束后触发一次只读检查，行缓存仅在显示语义变化时重绘。K2/K3选择库槽；K1长按保存五核live RAM到同号库槽且不改runtime，并可覆盖修复`INVALID`槽；K4短按只载入完整`FULL`槽到五核runtime并按各owner既有时机apply；K5短按返回，K4长按无动作。SAVE成功仅发起板绿屏300ms，LOAD成功仅发起板红屏300ms，保持期拒绝按键。Core4只上送带boot/sequence的请求，不直接写本板Flash。

Core4使用Core1转发的五键语义：

### HOME

| 输入 | 动作 |
|---|---|
| K3短按 | 进入当前DetectMode的阈值双图编辑 |
| 其它 | 无动作 |

### 阈值双图

左侧原图，右侧当前模式检测预览。

| 输入 | 动作 |
|---|---|
| K1/K2短按 | 当前项大增/小增 |
| K3/K4短按 | 当前项小减/大减 |
| K5短按 | 在Low、High、Exposure间循环 |
| K5长按 | 保存并回HOME |

Binary模式编辑Binary Lo/Hi；Legacy模式编辑Canny Lo/Hi。KVM只开放当前模式的Low、High和Exposure，不开放HUD、Preview、Stats周期，也不提供恢复默认/擦除入口。所有值先commit/sanitize；阈值在下一成功帧边界进入算法，Exposure由相机setter应用。

## 保存反馈

- 保存verified成功：绿屏。
- 保存失败：红屏。
- 反馈保持300ms，期间吞键，避免一次事件穿透到下一页面。
- 写后读回未通过不能显示成功。
- K5长按只保存Core4本板C4VP v2参数并返回Core4 HOME；不读取、迁移或覆盖其它观察板参数。

## HOME/HUD

HOME始终是单板视觉调试入口，不因专线未ready切到阻塞等待页。灰度原图使用相机owner在快照阶段按旧Core1语义完成180°归一化后的应用帧；文字、菜单、底盘pose和其它overlay继续使用当前LCD逻辑方向，不再补偿旋转。它显示：

- 相机状态、原始预览、应用FPS、frame age。
- Core1链路、协议、配置APPLIED、KVM owner。
- 永久必需视觉的RUN/SAFE、NAV、控制类`CLS`、Core0/Core2链路、READY/LOCK/BARRIER；不显示相机数量模式。
- 本地/活动灯数、活动源、目标、errX/errY、overlay和错误计数。

Core4不显示或生成 `vx/vy/wz`。只有Core4为活动源、决策有效且无屏障时才画目标十字。Core0位置按原始坐标加Core4独立偏移`(33,+80)`映射；只有结果同时位于`X=0..187、Y=0..119`时才绘制车位姿十字，任一轴越界即完全隐藏且不钳边，不受当前规划中心源、活动相机源或导航阶段影响；方向独立有效时才绘制方向线，直接沿用Core0经全局`HeadSign/HeadOff`处理后的raw heading，不套用Core4运动控制外参，也不以零方向伪造。跨相机Shadow目标不显示；预测/coast目标仍使用品红。信标发布边界由Core1同步的Core4四边独立Enter/Exit参数绘制，关闭边不画。

预览图每个新帧先画黄色退出外框与青色进入内框，再以品红线显示每条非零EdgeBand阈值，最后画信标、目标和pose。发布边界、边缘预测保持时间和Core4四边EdgeBand只来自Core1共享配置，Core4没有第二套菜单或Flash owner。

## 绘制约束

- IPS114使用`IPS114_PORTAIT`，与Core3一致、与Core0/Core1的`IPS114_PORTAIT_180`相反；逻辑画布为240×135。
- HOME预览区域、分割线、外框各有唯一像素owner；禁止互相覆盖。
- 中心、死区和pose落在画幅外时不绘制，不得钳到边缘。
- HUD用定宽dirty槽；长文本变短、数值精度变化和样式切换必须清除旧像素。
- KVM编辑量均为整数参数，按整数定宽显示；Exposure、Binary/Canny阈值细调/粗调均为1/10，并共用配置头定义。
- HOME/HUD兜底20ms；整幅预览默认40ms（25fps，与Core1对齐）；只有新应用帧且视觉完成后更新检测预览。C4VP v2不接受C3VP迁移。
- 初始化故障清单是非阻塞3秒显示，运行逻辑仍继续。

## RGB

RGB为共阳极，逻辑亮度经钳位后反相到PWM。优先级：

1. 相机故障：红快闪。
2. BOOT白慢闪 / CAMERA_STARTING蓝慢闪。
3. 必需视觉专线未ready：黄快闪。
4. 无有效决策或存在屏障：黄。
5. FUSED：品红。
6. Core4活动：蓝。
7. Core1活动：绿。

RGB只表达事实，不能参与派发或安全决策。

## 复验清单

1. 不匹配session/route/target、租约过期和重复EVENT均不重复执行。
2. CONTROL_STATUS短暂过期但KVM租约有效时，菜单owner不应被错误撤销。
3. 断链或KVM从Core4切走时编辑中止回HOME且不自动保存；`NONE`/owner短窗不回页，恢复后需新合法CONTROL/EVENT。
4. Low、High、Exposure切换、编辑、返回无残影或周期黑闪；HOME其它按键不能进入隐藏参数页。
5. 空白Flash、历史版本重置、保存、重启、CRC/未来版本和写后读回失败逐项验证，并确认C4VP v2不接受C3VP迁移。
6. 相机FAULT、LINK_WAIT、STANDALONE、REJOIN和活动源变化时HUD/RGB一致。
