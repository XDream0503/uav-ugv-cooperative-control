#ifndef _ENCODER_H_
#define _ENCODER_H_

#include <stdint.h>

typedef struct
{
    int16_t flCount;
    int16_t frCount;
    int16_t blCount;
    int16_t brCount;
} encoderDataStruct;

void encoderInit(void);
encoderDataStruct encoderGetCount(void);
encoderDataStruct encoderSample(void);
void encoderClearCount(void);

#endif
