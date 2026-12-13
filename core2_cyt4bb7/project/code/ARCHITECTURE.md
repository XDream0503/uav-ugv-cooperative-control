# Core2 运行架构

说明 Core2 的启动、周期、状态机、数据流、参数 consumer 和并发边界。开发入口及公开 API 见 [PROJECT.md](PROJECT.md)。

## 事实来源

当前源码调用链优先；协议、共享内存和参数格式分别由根 `docs/protocols/` 与 `docs/PARAMS_PERSISTENCE.md` 持有。

相关文件：`app/core0Loop.c`、`app/core1Loop.c`、`control/`、`comm/`、`config/chassisParams*.c`。

## 本文不涉及

不定义 wire 字节、引脚、参数默认值或按键说明。

## 启动

### cm_7_0 控制核

1. `chassisParamsLoadDefaults`，随后 `chassisParamsFlashLoad` 和 sanitize。
2. 初始化编码器、电流、IMU、电机控制和麦轮应用；consumer此时读取已就绪参数。
3. 生产态初始化共享内存镜像、LoRa NAV状态机；调参态选择对应本地外设路径。
4. 初始化蜂鸣、^灯条、菜单/调参显示和串口调试布局。
5. 最后启动控制PIT。初始化期间不得产生非零电机PWM。

### cm_7_1 通信核

1. 仅生产态启用：初始化共享区、RS-485和LoRa真实UART owner。
2. 开启UART RX中断；ISR只把字节放入SeekFree软件缓冲。
3. 启动PIT_CH2 1ms时基。
4. 前台持续poll、发布命令快照并按Core1请求发送单帧应答。

## 周期

### cm_7_0 `pitProcess0`：500µs

1. 更新电流反馈。
2. 1ms分频：ISR只做IMU原始采样入64槽SPSC队列、链路年龄、菜单按键和自由运行ms计时；队列可容纳63ms前台阻塞。六轴Mahony、归一化与欧拉输出由前台`IMUProcess()`按每份1ms样本推进；上电仅在0.5g~1.5g重力样本下建立初始姿态，运行期有限模长越界时发布`accelCorrectionActive=0`并转为纯陀螺积分。溢出/数值异常发布独立姿态故障，不锁底盘。
3. 生产态每拍重算 `carRunState`。
4. `FOLLOW_485`：门控→2ms拍先刷新IMU/编码器反馈→开启yaw授权并应用命令→yaw环6ms→速度环2ms→电流环500µs→PWM；运动命令不得消费上一拍缓存的姿态健康状态。
5. `LORA_LINKED/MODE4`：调用 `loraNavControlPit500us`，最终仍经电流环和统一输出关口。
6. `WAIT_LINK`：全停。
7. 更新蜂鸣仲裁和失控锁。

`pitProcess1`只服务既有传感器/工程时基；任何新增重负载前必须先核对实际挂载。

### cm_7_0 前台

1. Invalidate并读取 `commToControl`；magic有效才刷新 `chassisLink`/`loraRemote` 本地镜像。
2. 组合运行态、实速和已应用LoRa命令，Clean发布 `controlToComm`。
3. 执行串口调试限速发送。
4. 处理菜单、显示和NAV非实时工作。

### cm_7_1 PIT/前台

- 1ms PIT：链路年龄和LoRa超时；按键状态只在真实LoRa `frameSeq`前进时推进。联机组合键需至少3个连续新帧且跨200ms，确认后请求保持约700ms以覆盖多次Core1 STATUS发布；模式4保持30ms，并均要求全松帧重新武装。
- 前台：LoRa poll→RS-485 poll→发布 `commToControl`→若收到请求则读取 `controlToComm` 并回 TELEMETRY 或 LORA_MOTION。
- 半双工发送可阻塞在通信核前台，不得迁回控制ISR。

## 运行态机

| 状态 | 条件 | 控制行为 | 恢复 |
|---|---|---|---|
| `WAIT_LINK` | RS-485失活且未达兜底时间 | 全停；等待提示 | 链路恢复或超时进MODE4 |
| `FOLLOW_485` | 链路活，源位=485 | 严格执行ESTOP/ENABLE/LAUNCH门 | 每拍重算 |
| `LORA_LINKED` | 链路活，源位=LoRa | 本地LoRa/NAV；应答回传motion | 每拍重算 |
| `MODE4` | RS-485持续失活超过等待时间 | 本地LoRa独立兜底 | 链路恢复自动退出 |

`carRunState` 是唯一运行选源；旧Flash `controlSource`字段已随v7布局删除。

## 控制数据流

```text
Core1 RS-485 ──> cm7_1 chassisLink ──> commToControl ──> cm7_0 mirror
LoRa UART ─────> cm7_1 loraRemote ───┘                    │
                                                           v
编码器/电流/IMU ──> chassisApplication/motorControl <── carRunState/NAV
                                                           │
                                                           v
                                                       四轮 PWM

cm7_0 实速/应答意图 ──> controlToComm ──> cm7_1 ──> Core1
```

麦轮命令的单位为线速度/角速度；归一化、yaw补偿、速度/电流级联都由owner内部完成。有限且精确`wz==0`时麦轮逆解算只接收平移，航向P外环以`wrapPi(reference-yaw)`生成受限角速度目标，再由既有角速度PID形成四轮差动修正；`wz!=0`时保留麦轮旋转前馈并由角速度PID跟踪。停止、失链和owner切换清参考；姿态数据不健康时只清yaw修正，不清运动目标。调用者不能直接拼四轮PWM绕过这些owner。

自动与LoRa的主2ms驱动拍均在应用运动命令前刷新反馈。明确的姿态数值/估算故障及持续成功读取同一旧序号形成至少700个1ms IMU样本的独立上游故障位；健康恢复后自动清除，不要求重新授权。读取碰撞、短暂无新序号和正常调度抖动保持last-good，不制造故障。

NAV录制保存未叠加实时yaw修正的基准轮速、编码器累计与对应`wz`。回放时先从四轮编码器纠偏中投影剔除旋转模态，再叠加当前可用的航向/角速度修正；姿态不健康时继续消费合法录制帧并以零yaw修正运行，不因姿态进入ERROR。

## 参数 consumer

Core2 v9 payload由统一owner管理page0～9五槽双银行、page10/11库槽selector、page14/15 runtime双银行和page16/17 runtime selector；page12/13保留给Core1协调日志。菜单提供五板联合SAVE/LOAD，不恢复整机默认操作。读取与协调事务不检查停车、模式、姿态、轮速、ENABLE、LAUNCH或参数READY，也不会暂停电机；真实RS-485/LoRa链路、ENABLE、ESTOP、LAUNCH、重入屏障、姿态和数值门仍独立控制底盘。参数应答继续服从4 ms半双工周转保护和控制命令优先级，POLL严格匹配当前request身份。

| 参数类 | owner/consumer | 生效点 |
|---|---|---|
| 速度/电流PID | `motorControl` | 初始化或菜单要求reinit |
| yaw PID、Heading Kp/Wlim、几何和限幅 | `chassisApplication`/`chassisMecanum` | 仅安全停止态reinit；应用参数不锁存航向 |
| LoRa映射/NAV | `loraRemote`/`loraNavControl` | 运行期读取或状态机边界 |
| 灯条亮度 | `lightStrip` | 编辑后立即 |

编辑PID时应先停稳车辆。reinit只重建控制器，不清失控锁。

## 并发与共享内存

- `commToControl`：cm7_1单写、cm7_0单读；`controlToComm`反向。
- writer完成字段和seq后Clean；reader先Invalidate再复制。结构保持32B对齐并由静态断言守护。
- magic屏蔽`__no_init`上电垃圾；seq用于新鲜/事件交付，不能把`volatile`当同步方案。
- cm7_0控制ISR只读本地镜像；整块镜像更新需保持不可撕裂。禁止在ISR执行DCache维护。
- IMU姿态由前台单写、PIT单读；`IMUTryGetSnapshot`在发布碰撞时保持调用方last-good不变并返回失败。碰撞不累计生产者停帧；持续成功读到同一序号才形成独立故障，且不撤销授权或停车。真实断流与调度停更的判别时延仍需板端证据。
- UART ISR不解析协议、不显示、不printf、不做Flash。

## 安全不变量

- 所有模式的最终执行器写都经过 `motorControlOutput`。
- 急停、未使能、未发车、链路等待和LoRa锁定均导向零输出并清控制目标。
- 失控锁优先于所有模式和蜂鸣意图，且不自动恢复。
- 调参开环仍受失控检测、选轮隔离和输出钳位；禁止架上测试规则被编译模式绕过。
