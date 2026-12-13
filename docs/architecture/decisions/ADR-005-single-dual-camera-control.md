# ADR-005：单双摄控制（已取代）

- Status: superseded（由 Core1/Core3/Core4 永久全开架构取代）
- Historical decision: Core0曾用SINGLE/DUAL授权Core1/Core3双源；该运行模式、菜单、wire消费和Flash业务语义现已删除。
- Current decision: C1/C3/C4永久全开且均为必需视觉；Core1用三来源合格候选池和目标连续性产生唯一plan。Core0 v41已删除原CamMode业务字段，不得恢复运行时相机数量模式。
- Consequence: 合法目标或来源切换不插人工零帧；只有链路、协议、session、配置、标定、相机、位置pose或飞行episode等安全身份边沿执行归零屏障。
