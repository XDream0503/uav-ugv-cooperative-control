# ADR-003：Flash 版本不匹配策略

- Status: accepted
- Decision: 活跃参数 blob 只承认当前版本与合法 CRC；空白、错版、损坏或未知版本使用当前 RAM 默认，并按各目标 repository 的既定策略最多写回一次当前默认。
- Rationale: 不再维护跨多代的隐式迁移语义，避免旧数据获得新控制含义。
- Consequence: 升版可能重置完整 blob；版本、尺寸和例外以 [参数持久化](../../PARAMS_PERSISTENCE.md) 及当前 repository 源码为准。
