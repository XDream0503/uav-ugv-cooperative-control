# Core2 构建模式

Core2 有两套构建模式，由 `core2_cyt4bb7/project/code/config/configCore2Build.h` 选择。当前源码默认生产态。

- `CORE2_BUILD_PRODUCTION`：cm7_0 控制/菜单、cm7_1 RS-485/LoRa 通信，经共享内存桥接。
- `CORE2_BUILD_TUNE`：按子模式编译单项调试入口；不得把 TUNE 构建当成比赛固件。
- 修改模式前读 Core2 `PROJECT.md`、`ARCHITECTURE.md` 和 [SAFETY](../../SAFETY.md)。
- 每个目标核的 EWP、源码节点和宏必须匹配；禁止只改 `.clangd` 形成假构建事实。
