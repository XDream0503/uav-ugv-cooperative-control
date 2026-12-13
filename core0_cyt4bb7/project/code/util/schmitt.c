/*
 * schmitt.c
 *
 *  Created: 20250718
 *  Author: XDream
 */
#include "schmitt.h"

void schmittSetThresholds(SchmittTrigger *obj, float upperThresh, float lowerThresh)
{
    if (upperThresh < lowerThresh)
    {
        // 交换阈值
        obj->upperThreshold = lowerThresh;
        obj->lowerThreshold = upperThresh;
    }
    else
    {
        obj->upperThreshold = upperThresh;
        obj->lowerThreshold = lowerThresh;
    }
}

/* 去掉外部库原 inline 限定：C99 下 .c 内裸 inline 不保证产生外部符号，
 * 跨 TU 调用会链接期 undefined；普通函数 IAR 自会按需内联，无性能损失。 */
void schmittUpdate(SchmittTrigger *obj, float inputValue)
{
    const float val = (inputValue);
    (obj)->outputState = (obj)->outputState
                             ? ((val <= (obj)->lowerThreshold) ? 0u : 1u)
                             : ((val >= (obj)->upperThreshold) ? 1u : 0u);
}
