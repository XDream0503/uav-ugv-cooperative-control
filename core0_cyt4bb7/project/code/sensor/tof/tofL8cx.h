#ifndef _TOF_L8CX_H_
#define _TOF_L8CX_H_

#include <stdint.h>

/* VL53L8CX 驱动（4x4 多区 + 中值/离群融合，基于 ST ULD）。
 * 统一契约：Init / Poll / SamplePeriodS，与 tofL1x 对齐，由 altitudeTof 调度。 */

uint8_t tofL8cxInit(void);

/* 返回 1 表示消费了一帧；valid=0 表示该帧无法形成可信单高度。 */
uint8_t tofL8cxPoll(uint16_t *distanceMm, uint8_t *valid);
float tofL8cxSamplePeriodS(void);

#endif /* _TOF_L8CX_H_ */
