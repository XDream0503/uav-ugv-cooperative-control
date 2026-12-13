# 共享库登记

六块板各自持有一份基础库副本，互不引用。本文登记哪些文件是逐字节同源的、哪些是有意分叉的、改动时需要同步哪些目标。同步流程见 [共享库同步](runbooks/SHARED_LIBRARY_SYNC.md)。

| 模块 | 活跃副本 | 关系 | 维护动作 |
|---|---|---|---|
| `lowPassFilter` | Core0/Core2/CoreT3 | Core0/CoreT3同API；Core2有意缺少`Reset` | 改一份时比较三端消费者与API，不机械覆盖Core2 |
| `PID` | Core0/Core2 | 算法库同源，业务 wrapper 不同 | 不混用两核 `motor/IMU` 语义 |
| `crc32Ieee` | Core0/Core1/Core2/Core3/Core4 | 算法/API同源；Core3/Core4仅换行风格不同 | 语义修改五端同步；逐字节hash比较前先统一换行口径 |
| `commonDef.h` | Core0/Core1/Core2/Core3/Core4 | 有意按需分叉 | 只迁移有消费者的符号 |
| `observerLinkProtocol` | Core1/Core3/Core4 | wire 副本必须同源 | 三端 codec、静态断言和测试成对更新 |
| `uartLinkProto` | Core0/Core1 | wire 副本必须同源 | 两端协议测试成对更新 |
| `THVD1450_protocol` | Core1/Core2 | wire 副本必须同源 | 同步速率、帧层与方向时序 |
| `paramSyncGlobal` | Core0/Core1/Core2/Core3/Core4 | 五板菜单请求/协调状态ABI副本必须同源 | 五端枚举、DTO尺寸、身份与新鲜度门同批更新 |
| `paramSyncMailbox` | Core0/Core1/Core2/Core3/Core4 | owner邮箱ABI副本必须同源 | 五端枚举、DTO尺寸和codec同批更新；承载库槽/runtime读取及协调器内部事务，PC公开面仍只读 |
| `openMorph`/视觉基础件 | Core0/Core1/Core3/Core4/CoreT3 | 算法族共享、目标适配有意分叉 | 用回放/向量证明语义一致，不机械覆盖 |

表内“关系”列描述的是文件之间的等价程度，不是版本号。改动前先比较当前文件内容，不要照本文推断。
