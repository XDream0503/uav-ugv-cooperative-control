# 术语

跨核和跨板讨论里反复出现的名词，每个给一句定义和对应文档。

| 术语 | 定义 | 相关文档 |
|---|---|---|
| Core0 | 飞机主控板：飞控、安全、定位视觉与 KVM route authority | [Core0 PROJECT](../core0_cyt4bb7/project/code/PROJECT.md) |
| Core1 | 飞机副控板：信标感知、三来源连续性/规划、四条板间链路与 KVM router | [Core1 PROJECT](../core1_cyt4bb7/project/code/PROJECT.md) |
| Core2 | 麦轮车：底盘控制、RS-485 从端与本地 LoRa 模式 | [Core2 PROJECT](../core2_cyt4bb7/project/code/PROJECT.md) |
| Core3 | CYT4BB7 双核后向观察板，只发布视觉/交互事实 | [Core3 PROJECT](../core3_cyt4bb7/project/code/PROJECT.md) |
| Core4 | CYT4BB7 双核前向观察板，只发布视觉/交互事实 | [Core4 PROJECT](../core4_cyt4bb7/project/code/PROJECT.md) |
| CoreT3 | 原始相机图像 WiFi 录制调试目标 | [CoreT3 PROJECT](../coreT3_cyt4bb7/project/code/PROJECT.md) |
| owner | 唯一持有资源、状态机或外设生命周期的模块/核心 | [ADR-001](architecture/decisions/ADR-001-core-and-peripheral-ownership.md) |
| facade | owner 对调用方暴露的生命周期、命令、周期与 snapshot API | [ADR-001](architecture/decisions/ADR-001-core-and-peripheral-ownership.md) |
| snapshot | 带 seq/valid/age 的一致事实副本，不是内部对象指针 | [共享内存](protocols/SHARED_MEMORY.md) |
| KVM | Core0 实体键在 Core0/Core1/Core3/Core4 菜单间路由的租约式控制 | [系统架构](SYSTEM_ARCHITECTURE.md) |
| observer | Core3 或 Core4 观察板；各自具有独立 source/session/config/freshness/health/KVM 状态 | [Observer 协议](protocols/CORE1_CORE3_UART.md) |
| target continuity | 在三来源合格候选中按上一趋势/位置选择唯一控制目标，不声称跨源物理同灯认证 | [Core1 架构](../core1_cyt4bb7/project/code/ARCHITECTURE.md) |
| SEARCH | 三来源全空且 EdgeHold 超时后的纯 `wz` 搜索；任一 fresh 候选同拍接管 | [Core1 架构](../core1_cyt4bb7/project/code/ARCHITECTURE.md) |
| barrier | 安全身份、episode 或资格边沿的零输出屏障 | [Core1 架构](../core1_cyt4bb7/project/code/ARCHITECTURE.md) |
