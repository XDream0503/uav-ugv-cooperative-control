# ADR-001：核心与外设所有权

- Status: accepted
- Decision: 每个外设、状态机和共享资源只有一个 owner；其他模块通过 facade、DTO 或协议请求服务。调用方不持有 owner context，不直接写可变全局。
- Rationale: 双核 ISR、cache 与外设寄存器存在并发边界；多 owner 会造成重复初始化和不可证状态。
- Consequence: owner 内可深度重构，但调用方应保持一次命令、一次 snapshot 的最小侵入 API。
- Current map: 见 [系统架构](../../SYSTEM_ARCHITECTURE.md) 与各目标 PROJECT。
