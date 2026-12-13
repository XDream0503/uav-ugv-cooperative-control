#ifndef _TOF_L1X_H_
#define _TOF_L1X_H_

#include <stdint.h>

/* VL53L1X 驱动（单区，软件 IIC）。统一契约：Init / Poll / SamplePeriodS，
 * 与 tofL8cx 对齐，由 altitudeTof 调度。内部寄存器驱动与状态码私有于 tofL1x.c。 */

uint8_t tofL1xInit(void);

/* 返回 1 表示产生了一帧；valid=0 时该帧不进入定高闭环。 */
uint8_t tofL1xPoll(uint16_t *distanceMm, uint8_t *valid);
float tofL1xSamplePeriodS(void);

#endif /* _TOF_L1X_H_ */
