# Mecanum Simulation Environment

该目录提供一个 Python 仿真工具，用于在 PC 端验证 `core2_cyt4bb7/project/code/control/chassisMecanum.c` 中的麦克纳姆轮解算公式。

## 1. 安装依赖

推荐使用虚拟环境：

- Windows:
  - `python -m venv .venv`
  - `.venv\\Scripts\\activate`
  - `pip install -r tools/mecanum_sim/requirements.txt`

## 2. 运行示例

在仓库根目录执行：

- `python tools/mecanum_sim/run_demo.py --out tools/mecanum_sim/out`

## 3. 可调参数

- `--wheel-radius`：轮半径，单位 m
- `--wheel-base`：前后轮中心距，单位 m
- `--wheel-track`：左右轮中心距，单位 m
- `--encoder-pulses-per-rev`：单轮转一圈编码器脉冲数
- `--speed-sample-period`：速度反馈采样周期，单位 s
- `--max-wheel-linear-speed`：最大轮缘线速度，单位 m/s

## 4. 输出内容

输出目录下会生成：

- `result.json`：默认测试工况的输入速度、轮速解算结果（pulse/采样周期）和正解回推结果

## 5. 默认工况

脚本默认验证以下工况：

- 停车
- 纯前进
- 纯横移
- 原地旋转
- 混合速度
- 饱和工况
