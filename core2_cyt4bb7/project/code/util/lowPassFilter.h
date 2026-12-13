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

// 输入新样本并更新滤波值
void lowPassFilter(LowPassFilterData *obj, const float value);

#endif /* CODE_LOWPASSFILTER_H_ */
