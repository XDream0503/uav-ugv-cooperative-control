# 工程工具

固件之外的辅助工具：依赖恢复、批量构建、主机侧单测、视觉回放、仿真和现场诊断。这些工具不参与固件编译，固件行为以生产源码为准。

## 依赖与构建

| 用途 | 入口 |
|---|---|
| 恢复 `libraries/sdk` 等锁定依赖 | `bootstrap_deps.ps1` |
| 依次构建全部 IAR 工程 | `build_all_iar.ps1` |
| 核对 12 个 EWP 的源码清单与实际文件一致 | `tests/run_iar_multicore_config_check.py`；加 `--require-artifacts` 同时核对 HEX 产物 |

## 主机侧单测

`tests/` 下是按模块组织的 C 用例，配套 `run_*.ps1` 负责拼编译命令并运行。用例直接编译目标源码，用 `tests/fakes/` 里的桩头文件替代逐飞驱动，因此不需要硬件。

| 覆盖范围 | 脚本 |
|---|---|
| Core0 起降状态机与自定义策略 | `run_flight_sequence_tests.ps1` |
| Core1 目标连续性与位姿依赖规划 | `run_core1_core3_pose_tests.ps1` |
| Core2 航向控制 | `run_core2_heading_tests.ps1` |
| Core2 参数与蜂鸣优先级 | `run_core2_param_buzzer_gate_tests.ps1` |
| Core2 RS-485 接收环形缓冲 | `run_core2_thvd_rx_ring_tests.ps1` |
| 菜单与 KVM 首页 | `run_kvm_menu_home_tests.ps1` |
| 观察板链路协议 | `run_observer_link_protocol_tests.ps1` |
| 参数槽存储 | `run_param_slot_store_tests.ps1` |
| 参数同步网关 | `run_param_sync_gateway_tests.ps1` |

`run_*_static_check.py` 是源码级检查脚本，核对调用点、常量绑定和已删除入口是否真的消失，不编译代码。

## 视觉回放

`vision_sim/` 用合成场景和实拍帧回放 Core0 灯板视觉以及 Core1/Core3/Core4 的信标检测，可以替换检测器而不接相机。入口和参数见该目录的 `README.md`。

## 仿真与现场诊断

| 用途 | 目录 |
|---|---|
| 麦轮运动学仿真 | `mecanum_sim/` |
| 光流模块标定与读数 | `optical_flow_tool/` |
| RS-485 链路现场诊断 | `rs485_test/` |
| 原始视觉帧录制 | `vision_frame_recorder/` |
| 读取五板库槽 1～5 与 runtime 并导出 CSV | `param_sync/` |
