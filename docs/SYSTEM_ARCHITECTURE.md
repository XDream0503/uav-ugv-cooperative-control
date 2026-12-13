# 五节点系统架构

整机由五块 CYT4BB7 组成，每块板有 `cm7_0` 和 `cm7_1` 两个 Cortex-M7 核，共十个核。本文说明拓扑、各核 owner 以及控制和安全的流向；wire 细节由 [protocols](protocols/README.md) 持有，物理端点由 [PINOUT](PINOUT.md) 持有。

## 节点与owner

| 节点 | 核 | 主要owner |
|---|---|---|
| Core0 | cm7_0 | 飞控、IMU/ToF/光流、四旋翼电机、Core1板间链路 |
| Core0 | cm7_1 | 追车视觉、参数Flash、IPS114、5键、KVM根菜单 |
| Core1 | cm7_0 | Core0 UART、Core2 RS-485主站、跨核计划执行桥 |
| Core1 | cm7_1 | 下视红外信标视觉、三来源连续性/规划、Core3/Core4独立UART、菜单/屏幕 |
| Core2 | cm7_0 | 麦轮控制、编码器/电流、运行状态、菜单/屏幕 |
| Core2 | cm7_1 | RS-485/LoRa UART和接收ISR |
| Core3 | cm7_0 | Core1 UART5/P02专线、wire codec、Core3核间桥 |
| Core3 | cm7_1 | 后向相机、信标视觉、参数/WorkFlash、菜单/屏幕/RGB |
| Core4 | cm7_0 | Core1 UART5/P02专线、wire codec、Core4核间桥 |
| Core4 | cm7_1 | 前向相机、信标视觉、参数/WorkFlash、菜单/屏幕/RGB |

CoreT3是独立录制工具，不参与生产控制、安全或KVM链。

## 数据流

```text
Core0 cm7_1 追车位姿 ─shared→ Core0 cm7_0 飞控
Core0 cm7_0 系统/位姿 ─UART→ Core1 cm7_0 ─shared→ Core1 cm7_1
Core3 cm7_1 后向轨迹 ─shared→ cm7_0 UART5/P02 ↔ Core1 cm7_1 UART5/P02
Core4 cm7_1 前向轨迹 ─shared→ cm7_0 UART5/P02 ↔ Core1 cm7_1 UART6/P03
Core1 cm7_1 三来源统一几何/目标连续性/规划
Core1 cm7_1 plan ─shared→ Core1 cm7_0
Core1 cm7_0 ─RS-485→ Core2 cm7_1 ─shared→ Core2 cm7_0
Core1 cm7_0 ─MOTION→ Core0 cm7_0（速度/角速度前馈）
```

## 控制权

- Core0的`flightSequenceCoordinator`是起飞/降落行为、阶段门、位置源和灯音意图的唯一owner；`modeFlight`继续独占姿态保护/PID生命周期/停桨，`altitudeHold`继续独占ToF failsafe。C1/C3/C4永久全开，Core1只输出一份最终plan。
- Core1是信标目标选择、规划、SEARCH和派发门owner，不直接控制飞行执行器或底盘电机。
- Core2运行状态机是底盘控制源owner；模式1/2跟随RS-485，模式3使用本地LoRa，失链按当前安全状态转入本地兜底/停机。
- KVM输入根owner在Core0；远端Core1/Core3/Core4通过route/session/lease/event/ACK契约接收语义按键，C3/C4状态彼此独立。观察板transport在线不等于KVM有权，Core1还要求协议兼容及KVM/MENU_STATUS双能力；失配同拍撤销owner，恢复后须新CONTROL重建租约。

## Fail-closed方向

- Core0失去必要链路或传感器资格时拦截发车；飞行中必要链路失效进入缓降监督，不直接跳过安全状态机。
- C1/C3/C4任一必需视觉资格失效会使输出归零并禁止派发；地面禁发车，闭环中经Core0既有安全状态机进入缓降并锁存来源/类别。
- Core0位置监督要求每个可信飞行episode在LAUNCHED边沿之后重新取得前进序号的新有效位置；旧位置/heading只保留显示，首次资格前所有模式无限保持`WAIT_FIRST`且不产生pose fault，Core1位姿依赖规划与水平追踪输出保持为零。取得资格后沿用3s保持、固定3s归零、随后pose fault；heading独立共用3s保持窗，超时只令TRACK归零、不触发缓降，SEARCH仍可输出纯`wz`。模式3既有LoRa人工运动链不消费该规划门并保持原语义。
- 合法同灯趋势、同源换灯、跨源和SEARCH→TRACK不插人工零帧；精确身份消失后立即全来源评分，任一fresh候选同拍以满比例接管。仅全来源无候选时执行EdgeHold衰减，恢复后不再累计三次新观测。只有协议、配置、标定、链路、相机或pose等安全失效才fail-closed。
- Core2只执行通过链路、模式、有限数、新鲜度和运行状态门的命令。
- Core2运行期姿态异常不锁底盘；明确数值/估算故障通过Core1独立上报Core0。Core0据此地面禁起飞、飞行中缓降，并撤销外部MOTION前馈历史。
- 共享内存读碰撞、非法wire、旧seq和配置不一致不得被解释为合法全零或在线事实。

协议、超时和位域从 [protocols](protocols/README.md) 进入，各核内部时序从对应板卡的 `ARCHITECTURE.md` 进入。
