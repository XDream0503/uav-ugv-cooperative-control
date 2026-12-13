#ifndef _OPTICAL_FLOW_H_
#define _OPTICAL_FLOW_H_

#include <stdint.h>

/* UPixels 光流模块驱动（UART_1/P04，19200 8N1，50Hz，上电即输出无需初始化命令）。
 * 14 字节定长小端帧，RX 中断内流式解析，发布单槽原子快照。
 * 驱动负责初始化与帧解析；数据由 velocityEstimator 前台独占消费，并作为水平速度内环的 KF 量测源。
 * 方向映射（已实测，依赖安装姿态）：flowX 前为正、flowY 右为正，已对齐机体 FRD。 */

typedef struct
{
    int16_t flowX;       /* X 方向光流积分（前为正） */
    int16_t flowY;       /* Y 方向光流积分（右为正） */
    uint16_t dtUs;       /* 积分时长（微秒），速度换算以此为准，不可用名义周期替代 */
    uint16_t distanceMm; /* 模块自带距离；无 ToF 时恒 999mm 占位，不可作真实高度 */
    uint32_t sequence;   /* 每个协议完整帧（含 valid=0）递增，用于漏帧 / 新鲜度检测 */
    uint8_t valid;       /* 测量有效性：1=有效(0xF5) / 0=无效(质量不足或静止) */
    uint8_t version;     /* 固件版本字段，原样上报 */
} opticalFlowSampleStruct;

/* 初始化 UART_1 接收链路；返回 1 表示本地外设配置完成，不代表链路已有数据。 */
uint8_t opticalFlowInit(void);

/* 仅由 uart1_isr() 调用：排空逐飞 UART 软件缓冲并喂入流式解析器。 */
void opticalFlowRxIrqHandler(void);

/* 返回 1 表示取得一帧尚未消费的新数据；sample->valid 表示测量有效性。 */
uint8_t opticalFlowPoll(opticalFlowSampleStruct *sample);

/* 返回传感器名义输出周期 0.02s；实际积分时长以 sample->dtUs 为准。 */

#endif /* _OPTICAL_FLOW_H_ */
