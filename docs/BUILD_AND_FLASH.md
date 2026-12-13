# 构建与烧录

工程使用 IAR Embedded Workbench for Arm 9.40.1，六块板共 12 个 EWP。本文给出工具版本、工程矩阵和烧录顺序。

## 工具与依赖

- IAR Embedded Workbench for Arm 9.40.1。
- 对应命令行 `IarBuild.exe` 版本 9.2.2.10770。
- PowerShell 7，用于依赖恢复。

先按 `third_party/README.md` 准备锁定依赖并运行 `pwsh -File tools/bootstrap_deps.ps1`。脚本只接受哈希匹配的本地包，不覆盖已有且内容不同的文件。CoreT3 首次运行后必须把示例 WiFi 参数改为现场值。

## 工程矩阵

仓库共有 6 个目标、12 个 EWP。Core0、Core1、Core2 和 CoreT3 每个 EWP 只有 Debug 配置；Core3、Core4 的两个 EWP 各有 Debug 与 Release，因此总计 16 个“EWP×配置”构建单元。

| 目标 | cm7_0 EWP | cm7_1 EWP | 配置 |
|---|---|---|---|
| Core0 | `core0_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp` | `core0_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp` | Debug |
| Core1 | `core1_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp` | `core1_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp` | Debug |
| Core2 | `core2_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp` | `core2_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp` | Debug |
| Core3 | `core3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp` | `core3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp` | Debug、Release |
| Core4 | `core4_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp` | `core4_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp` | Debug、Release |
| CoreT3 | `coreT3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_0.ewp` | `coreT3_cyt4bb7/project/iar/project_config/cyt4bb7_cm_7_1.ewp` | Debug |

Core0 至 Core4 的 cm7_1 构建包含 cm7_0 的前置构建关系；完整串行验证可按 5 个 cm7_1 Debug、Core3/Core4 两个 cm7_1 Release，以及 CoreT3 两个 EWP Debug，共 9 个顶层 `-make` 入口执行。这 9 个入口覆盖全部 16 个构建单元。

## 建议烧录顺序

1. 确认已拆桨、底盘架空、动力电源断开。
2. 分别构建同一板卡的两个 EWP；每块 CYT4BB7 均采用双核联合下载，不单独交付某个核。
3. 依次烧录 Core3、Core4、Core2、Core1、Core0；CoreT3 为独立调试板，可单独烧录。
4. 首次烧录或参数版本变化时，按各目标 `PROJECT.md` 与参数文档执行 Flash 初始化/恢复默认，再重新上电确认参数成功载入。
5. 观察预期启动现象：显示和状态灯正常、无失联锁存、传感器数据有限且方向正确、通信节点按顺序上线。CoreT3 应先启动 PC 监听，再上电并确认屏幕与网络帧一致。
6. 动力负载接入前，逐项验证急停、失联、执行器零输出和重新启动门控。

以上是烧录准备流程。构建通过只说明工程可编译，实机行为要按第 5、6 步逐项确认。
