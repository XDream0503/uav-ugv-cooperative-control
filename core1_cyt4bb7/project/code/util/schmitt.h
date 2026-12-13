/*
 * schmitt.h
 *
 *  Created: 20250718
 *  Author: XDream
 */
#ifndef CODE_SCHMITT_H_
#define CODE_SCHMITT_H_

#include <stdint.h>

/* 施密特触发器对象 */
typedef struct
{
    float upperThreshold;
    float lowerThreshold;
    uint8_t outputState;
} SchmittTrigger;

/* 初始化触发器阈值和输出状态 */
void schmittInit(SchmittTrigger *obj, float upperThresh, float lowerThresh, uint8_t initState);

/* 重新设置上下阈值 */
void schmittSetThresholds(SchmittTrigger *obj, float upperThresh, float lowerThresh);

/* 输入新采样值并更新输出。迟滞语义（边界含等号）：
 *   outputState=1（高）时，输入 <= lowerThreshold 才转 0；
 *   outputState=0（低）时，输入 >= upperThreshold 才转 1。 */
void schmittUpdate(SchmittTrigger *obj, float inputValue);

/* 仅复位输出状态（不改阈值），state 归一为 0/1。用于目标丢失等需重置输出而不重设阈值的场景。 */
void schmittReset(SchmittTrigger *obj, uint8_t state);

#endif /* CODE_SCHMITT_H_ */
