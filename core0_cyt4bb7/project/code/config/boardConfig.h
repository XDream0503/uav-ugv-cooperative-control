#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

/*
 * core0 编译期硬件/工程选择器（单一汇集点）
 *
 *   本文件只放**编译期锁定**的板级选择器：改这些值会切换条件编译、改变
 *   外设接线/驱动选择或调试链路，绝不可在运行时改（不进 flightParams/菜单/flash）。
 *
 *   与飞控参数子头的分工：
 *     - boardConfig.h（本文件）= 板级编译期选择器（型号/通信/持久化开关）
 *     - configFlightControlDefaults.h = 进 flightParams 的可调默认值（PID/限幅/参考）
 *     - configFlightTiming.h / configVelocityEstimator.h / configAltitudeTof.h =
 *       飞控算法侧的编译期锁定项（调度分频/通道数/估计器/ToF）
 *
 *   调用方必须按实际消费直接包含本头或对应参数子头，不再依赖旧聚合头转包。
 */

/* ============================================================
 * 1. 全局可调参数持久化开关
 * ============================================================ */
/* 1 = 菜单可调参数从 Flash 加载、允许调节与人工保存（现有行为）。
 * 0 = 上电只载入默认可调参数；菜单改值键与人工保存键无效。
 * 注意：视觉自标定模板（Legacy/BinaryCC 两槽 Hu+尺寸，人类不可调）不受本开关影响，仍正常持久化。 */
#ifndef GLOBAL_PARAM_PERSIST_ENABLE
#define GLOBAL_PARAM_PERSIST_ENABLE (1)
#endif

/* ============================================================
 * 1.5 核间链路断联保护开关(远程菜单系统)
 * ============================================================ */
/* 1 = 启用核间链路(core0↔core1)断联保护: 任一方检测对方心跳超时(600ms)→屏显告警 + 禁止发车。
 * core0 还会据 core1 上报的 core2LinkLost 禁止发车，避免 core2 未入链时误发车。
 * 0 = 仅显示链路状态, 不阻断发车(便于无 core1 单核调试 core0)。
 * core0 据 flightToVision.core1LinkUp/core2LinkLost 判全链路; core1 据共享内存 linkUp 判 core0 在线。
 * 注意: core1 在 menuInternal.h 有同名宏, 两核改值须同步(语义对称, 缺一端则保护不对等)。 */
#ifndef INTER_CORE_LINK_GUARD_ENABLE
#define INTER_CORE_LINK_GUARD_ENABLE (1)
#endif

/* ============================================================
 * 2. ToF 传感器型号选择
 * ============================================================ */
/* VL53L1X 单区 / VL53L8CX 4x4。驱动 altitudeTof.c / tofBus.c 据此条件编译，
 * 只编入被选芯片一套代码。 */
#define ALT_TOF_SENSOR_VL53L1X  (1u)
#define ALT_TOF_SENSOR_VL53L8CX (2u)
#ifndef ALT_TOF_SENSOR_SELECT
#define ALT_TOF_SENSOR_SELECT (ALT_TOF_SENSOR_VL53L8CX)
#endif

/* ============================================================
 * 3. VL53L8CX 通信协议选择
 * ============================================================ */
/* 软件 IIC(P19_0/1) / 硬件 SPI(SPI_3/P03_x)。仅 L8CX 生效；VL53L1X 恒为软件 IIC。
 * 当前默认 HARD_SPI——传感器总线接 P03_2/1/0(SCK/MOSI/MISO)、SPI_I2C_N(C1)→IOVDD 上拉、
 * NCS(C2)→P03_3、MISO(C5)→P03_0（详见 docs/PINOUT.md）。若硬件仍按 P19 软 IIC 接线，
 * 将读不到 L8CX(ToF NG)。 */
#define ALT_TOF_L8CX_COMM_SOFT_IIC (1u)
#define ALT_TOF_L8CX_COMM_HARD_SPI (2u)
#ifndef ALT_TOF_L8CX_COMM_SELECT
#define ALT_TOF_L8CX_COMM_SELECT (ALT_TOF_L8CX_COMM_HARD_SPI)
#endif

#endif /* _BOARD_CONFIG_H_ */
