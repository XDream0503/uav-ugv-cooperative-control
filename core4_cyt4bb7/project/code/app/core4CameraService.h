#ifndef CORE4_CAMERA_SERVICE_H
#define CORE4_CAMERA_SERVICE_H

#include <stdint.h>

typedef struct
{
    const uint8_t *data;
    uint16_t width;
    uint16_t height;
    uint32_t appFrameSeq;
    uint32_t tickMs;
} core4CameraSnapshot;

uint8_t core4CameraServiceInit(void);
uint8_t core4CameraServiceSetExposure(uint16_t exposure);
uint8_t core4CameraServiceTryCapture(uint32_t tickMs,
    uint8_t timingValid,
    core4CameraSnapshot *snapshot,
    uint32_t *copyCycles);

#endif /* CORE4_CAMERA_SERVICE_H */
