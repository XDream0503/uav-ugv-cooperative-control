# 第三方依赖准备

本仓库不分发许可证尚未闭合的 Infineon/Cypress SDK和逐飞预编译设备库。ST VL53LMZ ULD 2.0.9 的三个原厂源码文件及许可说明按 BSD-3-Clause 随仓发布。权威版本、内容摘要、获取入口和恢复目标由 [`dependencies.lock.json`](dependencies.lock.json) 定义。

## 准备目录

取得原始软件包并接受其许可证后，在本机建立以下目录；该目录已被 Git 忽略：

```text
third_party/cache/
  infineon-sdk/             # 原工程 libraries/sdk 的内容
  seekfree-device-config/   # zf_device_config.a 与 zf_device_config.lib
```

Infineon 包必须来自合法取得并已接受 EULA 的准确版本；逐飞二进制必须来自锁定 revision。二者当前都标记为 `publicReleaseAllowed=false`，意味着本地可用于复现比赛构建，但对应许可证证据闭合前仓库不得切换 Public。ST 文件由脚本直接校验已跟踪内容，不需要放入 cache。

先验证，不写工程目录：

```powershell
pwsh -File tools/bootstrap_deps.ps1 -VerifyOnly
```

验证通过后恢复六个工程所需目录，并生成安全的 CoreT3 本地WiFi配置：

```powershell
pwsh -File tools/bootstrap_deps.ps1
```

脚本遇到缺包、摘要不符或现有目标文件冲突时立即停止，不会覆盖不同内容。真实 WiFi 信息只允许写入被忽略的 `configWifiSpiLocal.h`。
