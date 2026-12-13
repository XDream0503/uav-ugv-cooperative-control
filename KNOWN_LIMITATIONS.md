# 已知限制

- 本工程是竞赛原型，不是通用飞控、车辆平台或经过认证的安全方案。
- 构建依赖 IAR EW for Arm 9.40.1 及锁定版本的厂商/逐飞依赖。Infineon SDK 与逐飞预编译设备库不在仓库内，需要按 [third_party/README.md](third_party/README.md) 自行获取。
- 视觉相关结论部分来自 Host 模型、合成图和录制回放，覆盖不到所有场地、光照和故障组合。
- CoreT3 网络配置必须由使用者本地填写；仓库不提供可直接连接的 SSID、口令或 IP。
- 原理图、BOM、Gerber 和 CPL 不在仓库内，见 [hardware/README.md](hardware/README.md)。
- 仓库不提供新硬件适配与远程支持。
