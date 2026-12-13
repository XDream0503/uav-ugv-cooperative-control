# 灯板与信标视觉回放

在 PC 上跑 Core0 的 `^` 灯板视觉，以及 Core1/Core3/Core4 的信标检测与 tracker，输入是合成场景或录制的实拍帧，不需要接相机。部分脚本直接编译各核的生产视觉源码，用来确认回放结果与固件一致。

回放只能说明算法在给定输入上的输出。生产默认、检测语义和下游 consumer 以各核当前 C/H 源码为准；回放得到的候选数不等于识别精度。

## 输入来源

- Core0：`core0_cyt4bb7/project/code/vision/`、`config/configVision.h`。
- Core1/Core3/Core4：各自 `vision/` 与视觉参数配置。
- 实拍帧：用 `tools/vision_frame_recorder/` 保存为无损 PGM。
- 录制配置：`recorded_replay_profiles.json`。

## 入口

### Core0 `^`灯板

- `run_core0_visual_pipeline_regression.py`：当前生产默认、Flash契约和视觉链静态回归。
- `run_tip_orientation_stress.py`：尖端朝向压力场景。
- `native_binarycc/`、`run_binarycc_batch.py`：生产BinaryCC C harness与实拍批处理。
- `prepare_binarycc_keyframes.py`、`eval_binarycc_keyframes.py`：关键帧模板与评估。

### Core1/Core3/Core4信标

- `native_canny/`、`run_legacy_beacon_batch.py`：Legacy Canny生产镜像与批处理。
- `native_beaconcc/`、`run_beaconcc_batch.py`、`eval_beaconcc_jsonl.py`：BeaconCC C harness与评估。
- `beacon_tracking_model.py`、`run_beacon_tracking_test.py`：tracker回放。
- `beacon_scene_fixture.py`：tracking回放使用的轻量合成场景fixture。

### 自检

- `test_recorded_replay_tools.py`：回放profile、当前生产镜像和Unicode路径桥接。
- `vision_sim.py`、`native_path_bridge.py`：保留入口的公共实现。

## 当前生产身份

- Core0 `^`灯板：从`configVision.h`读取当前默认；历史v27/v28及后续变化只在profile和日期报告中解释。
- Core1/Core3/Core4信标：默认Legacy Canny；所有通过过滤的候选直接进入tracker，不做2px近中心预去重。BinaryCC保留为可切换路径。

## 使用边界

1. 先用各核当前源码确认参数，再运行对应脚本，禁止把工具默认值当成固件默认值。
2. 输入优先使用`vision_frame_recorder`保存的无损PGM；生成的exe、图片、视频、报告和输出目录不得提交。
3. Core0 Pose、通信、KVM、Flash、UI 和三摄协议的检查不在本目录，走 `tools/tests/` 下的用例。
4. 依赖安装：`pip install -r tools/vision_sim/requirements.txt`。
