#ifndef CORE3_CAMERA_SERVICE_H
#define CORE3_CAMERA_SERVICE_H

#include <stdint.h>

typedef struct
{
    const uint8_t *data;
    uint16_t width;
    uint16_t height;
    uint32_t appFrameSeq;
    uint32_t tickMs;
} core3CameraSnapshot;

uint8_t core3CameraServiceInit(void);
uint8_t core3CameraServiceSetExposure(uint16_t exposure);
uint8_t core3CameraServiceTryCapture(uint32_t tickMs,
    uint8_t timingValid,
    core3CameraSnapshot *snapshot,
    uint32_t *copyCycles);

#endif /* CORE3_CAMERA_SERVICE_H */
