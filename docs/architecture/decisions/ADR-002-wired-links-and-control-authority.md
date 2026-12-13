# ADR-002：有线链路与控制权

- Status: accepted
- Decision: 飞机与车模之间只走有线链路；Core0 决定系统/相机模式和 KVM route，Core1 规划并经双重门控派发，Core2 决定本地底盘运行态，Core3 只提供视觉事实。
- Rationale: 控制授权必须有唯一来源，显示状态、调试链路和视觉 observation 不能自行升级为执行权。
- Consequence: 任一身份、freshness、模式或链路门失败均 fail-closed；协议见 [接口索引](../../protocols/README.md)。
