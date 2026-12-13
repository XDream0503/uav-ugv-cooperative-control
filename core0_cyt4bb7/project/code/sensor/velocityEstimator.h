#ifndef _VELOCITY_ESTIMATOR_H_
#define _VELOCITY_ESTIMATOR_H_

#include <stdint.h>

/* IMU + 光流水平速度估计器（双轴独立 2 状态线性 KF）。
 *   - 1ms IMU 预测：去重力 + 倾斜补偿(去 yaw, 保留 pitch/roll)转机体水平航向系 + 双轴状态/协方差预测
 *   - 光流帧异步校正：物理速度换算 + 标量量测更新（Joseph）+ bias 状态估计
 *   - 输出位于**机体水平航向系**（前向/右向，跟随机头 yaw），单位 m/s
 *     注意：非世界固定系——去 yaw 避免 xy 速度与航向耦合，正是光流定位所需的对地机体速度。
 * 输出经一次 snapshot 接入水平速度内环闭环；valid=0 时速度环冻结降级。 */

typedef struct
{
    float velocityFwd;
    float velocityRight;
    uint16_t validAgeMs;
    uint8_t valid;
    uint8_t padding;
    uint32_t predictGeneration;
} velocityEstimatorSnapshotStruct;

void velocityEstimatorInit(void);

/* 1ms PIT 调用（紧跟 IMUUpdate()）：仅四元数展开、去重力和双轴预测，
 * 无阻塞 / 动态内存 / UART / 三角函数。 */
void velocityEstimatorPredictTick(void);

/* 前台调用：消费光流新帧 + ToF 高度，物理速度换算 + 双轴 KF 量测更新。
 * allowFrozenTofHeight仅用于已进入CRUISE后的ToF HOLD：以最后可信高度维持短窗光流尺度；
 * RAMP/正式缓降必须传0，不能用冻结高度掩盖长期失效。 */
void velocityEstimatorUpdate(uint8_t allowFrozenTofHeight);

/* 一次短临界区返回同拍融合速度、有效性与预测代数。 */
void velocityEstimatorGetSnapshot(velocityEstimatorSnapshotStruct *out);

/* 距上次成功 KF 校正以来连续被拒的光流帧数（每收一帧+1 饱和于 0xFFFF，成功校正归零）。
 * 调试观测光流/KF 健康度：持续增大说明光流帧一直进不了融合（无效/门控拒/倾角越界等）。 */
uint16_t velocityEstimatorGetConsecutiveInvalidFrames(void);

/* 读取最近一帧原始光流计数（flowX 前正 / flowY 右正，未经 K_flow 换算）；允许任一指针为空。
 * 供调试通道观测光流是否在动；光流帧被 velocityEstimator 前台独占消费，外部不可再 poll。 */
void velocityEstimatorGetRawFlow(float *flowX, float *flowY);

#endif /* _VELOCITY_ESTIMATOR_H_ */
