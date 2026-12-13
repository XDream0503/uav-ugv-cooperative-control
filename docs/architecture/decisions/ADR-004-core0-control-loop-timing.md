# ADR-004：Core0 控制环时序

- Status: accepted
- Decision: Core0 cm7_0 的硬实时采样、估计、安全和控制由 PIT 驱动；显示、协议解析、Flash 和大块处理留在前台。
- Rationale: 飞控稳定性依赖确定性周期，不能被 UI、串口或视觉算法阻塞。
- Consequence: 修改 1/3/9/27ms 分频、ISR owner 或共享快照提交前先读 Core0 `ARCHITECTURE.md`，改完后重新测量各分频的实际周期。
