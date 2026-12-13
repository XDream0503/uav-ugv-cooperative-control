# 文档索引

本目录保存跨板共享的技术事实：拓扑、引脚、板间协议、共享内存、参数存储和构建流程。单板内部的 owner、公开 API 与失效语义放在各板 `project/code/` 下的 `PROJECT.md`、`ARCHITECTURE.md` 和 `INTERACTION.md`。

## 按主题查找

| 主题 | 文档 |
|---|---|
| 五节点拓扑、owner、控制/安全/KVM 数据流 | [SYSTEM_ARCHITECTURE](SYSTEM_ARCHITECTURE.md) |
| 引脚、SCB、IRQ 和板间交叉接线 | [PINOUT](PINOUT.md) |
| Core0↔Core1、Core1↔Core2、Core1↔Core3/Core4 与核内共享内存 | [protocols](protocols/README.md) |
| 五槽参数库、runtime、联合 SAVE/LOAD 与 PC 读取网关 | [PARAMS_PERSISTENCE](PARAMS_PERSISTENCE.md) |
| 菜单、颜色、页面与 dirty-render 约定 | [MENU_UI_CONVENTION](MENU_UI_CONVENTION.md) |
| 术语 | [GLOSSARY](GLOSSARY.md) |
| 共享库副本与有意分叉 | [LIBRARY_VERSIONS](LIBRARY_VERSIONS.md) |
| 串口与图像诊断出口 | [diagnostics/SERIAL_CHANNELS](diagnostics/SERIAL_CHANNELS.md) |
| 架构决策记录 | [architecture/decisions](architecture/decisions/README.md) |
| 操作型流程 | [runbooks](runbooks/README.md) |
| 构建、双核烧录与启动检查 | [BUILD_AND_FLASH](BUILD_AND_FLASH.md) |
| 上位机工具与视觉回放 | [tools](../tools/README.md) |

## 按板卡查找

| 板卡 | 入口 | 运行细节 | 交互 |
|---|---|---|---|
| Core0 | [PROJECT](../core0_cyt4bb7/project/code/PROJECT.md) | [ARCHITECTURE](../core0_cyt4bb7/project/code/ARCHITECTURE.md) | [INTERACTION](../core0_cyt4bb7/project/code/INTERACTION.md) |
| Core1 | [PROJECT](../core1_cyt4bb7/project/code/PROJECT.md) | [ARCHITECTURE](../core1_cyt4bb7/project/code/ARCHITECTURE.md) | [INTERACTION](../core1_cyt4bb7/project/code/INTERACTION.md) |
| Core2 | [PROJECT](../core2_cyt4bb7/project/code/PROJECT.md) | [ARCHITECTURE](../core2_cyt4bb7/project/code/ARCHITECTURE.md) | [INTERACTION](../core2_cyt4bb7/project/code/INTERACTION.md) |
| Core3 | [PROJECT](../core3_cyt4bb7/project/code/PROJECT.md) | [ARCHITECTURE](../core3_cyt4bb7/project/code/ARCHITECTURE.md) | [INTERACTION](../core3_cyt4bb7/project/code/INTERACTION.md) |
| Core4 | [PROJECT](../core4_cyt4bb7/project/code/PROJECT.md) | [ARCHITECTURE](../core4_cyt4bb7/project/code/ARCHITECTURE.md) | [INTERACTION](../core4_cyt4bb7/project/code/INTERACTION.md) |
| CoreT3 | [PROJECT](../coreT3_cyt4bb7/project/code/PROJECT.md) | 同 PROJECT | 无菜单 |

## 阅读顺序

跨板改动的顺序是：先读两侧板卡的 `PROJECT.md` 确认 owner 与公开 API，再读 [protocols](protocols/README.md) 中对应的接口文档确认帧格式和失效条件，最后读 [PINOUT](PINOUT.md) 确认物理端点。文档不复制源码中的常量、字段偏移和默认值，这些一律以当前头文件和 codec 为准。
