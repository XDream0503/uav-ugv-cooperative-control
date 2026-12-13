/*
 * lowPassFilter.h
 *
 *  Created: 20250319
 *  Author: XDream
 */
#ifndef CODE_LOWPASSFILTER_H_
#define CODE_LOWPASSFILTER_H_

#include <stdint.h>

// 一阶低通滤波器句柄
typedef struct
{
    float alpha;
    float lastOutput;
    float filteredValue;
    uint8_t firstFlag;
} LowPassFilterData;

// 初始化滤波器参数
void lowPassFilterInit(LowPassFilterData *obj, float alpha);

// 将滤波器状态强制锚定到指定值 (firstFlag 清零, 下一拍从此值连续滤波)
// 用于"非锁定态直接跟随原始值"场景, 保证后续进入滤波时无突跳
void lowPassFilterReset(LowPassFilterData *obj, float value);

// 输入新样本并更新滤波值
void lowPassFilter(LowPassFilterData *obj, const float value);

#endif /* CODE_LOWPASSFILTER_H_ */
