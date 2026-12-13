#include "core4CameraService.h"

#include "cy_device_headers.h"
#include "configCore4Runtime.h"
#include "zf_device_mt9v03x.h"

_Static_assert(MT9V03X_W == CORE4_CAMERA_WIDTH, "Core4 camera width must remain 188");
_Static_assert(MT9V03X_H == CORE4_CAMERA_HEIGHT, "Core4 camera height must remain 120");
_Static_assert(MT9V03X_FPS_DEF == 50, "Core4 camera capture must remain 50fps");

#define CORE4_CAMERA_INT_VALID_MASK (1u << 31)
#define CORE4_CAMERA_CYT2_EQUIVALENT_EXPOSURE (500u)

static volatile uint32_t *cameraSystemIntControl(void)
{
    return &CPUSS->unCM7_1_SYSTEM_INT_CTL[
        tcpwm_0_interrupts_59_IRQn].u32Register;
}

static uint32_t cameraInterruptMask(void)
{
    volatile uint32_t *control = cameraSystemIntControl();
    uint32_t saved = *control;
    *control = saved & ~CORE4_CAMERA_INT_VALID_MASK;
    (void) *control;
    __DSB();
    return saved;
}

static void cameraInterruptRestore(uint32_t saved)
{
    volatile uint32_t *control = cameraSystemIntControl();
    *control = saved;
    (void) *control;
    __DSB();
}

static uint8_t g_appImage[CORE4_CAMERA_HEIGHT][CORE4_CAMERA_WIDTH];
static uint32_t g_appFrameSeq;
static uint8_t g_initialized;

uint8_t core4CameraServiceInit(void)
{
    uint8_t result = mt9v03x_init();
    uint32_t savedIntControl;

    if ((result == 0u) &&
        (mt9v03x_set_exposure_time(
            CORE4_CAMERA_CYT2_EQUIVALENT_EXPOSURE) != 0u))
    {
        result = 1u;
    }

    savedIntControl = cameraInterruptMask();
    mt9v03x_finish_flag = 0u;
    cameraInterruptRestore(savedIntControl);
    g_initialized = (uint8_t) (result == 0u);

    return result;
}

uint8_t core4CameraServiceSetExposure(uint16_t exposure)
{
    if (g_initialized == 0u)
    {
        return 1u;
    }
    return mt9v03x_set_exposure_time(exposure);
}

uint8_t core4CameraServiceTryCapture(uint32_t tickMs,
    uint8_t timingValid,
    core4CameraSnapshot *snapshot,
    uint32_t *copyCycles)
{
    uint8_t captured = 0u;
    uint32_t startCycles = 0u;
    uint32_t endCycles = 0u;
    uint32_t savedIntControl;

    if ((snapshot == NULL) || (copyCycles == NULL) || (mt9v03x_finish_flag == 0u))
    {
        return 0u;
    }

    savedIntControl = cameraInterruptMask();

    if (timingValid != 0u)
    {
        startCycles = DWT->CYCCNT;
    }

    if (mt9v03x_finish_flag != 0u)
    {
        uint16_t y;
        mt9v03x_finish_flag = 0u;
        for (y = 0u; y < CORE4_CAMERA_HEIGHT; y++)
        {
            uint16_t x;
            for (x = 0u; x < CORE4_CAMERA_WIDTH; x++)
            {
                g_appImage[y][x] = mt9v03x_image
                    [CORE4_CAMERA_HEIGHT - 1u - y]
                    [CORE4_CAMERA_WIDTH - 1u - x];
            }
        }
        captured = 1u;
    }

    if (timingValid != 0u)
    {
        endCycles = DWT->CYCCNT;
    }

    cameraInterruptRestore(savedIntControl);

    if (captured != 0u)
    {
        g_appFrameSeq++;
        if (g_appFrameSeq == 0u) g_appFrameSeq = 1u;
        snapshot->data = g_appImage[0];
        snapshot->width = CORE4_CAMERA_WIDTH;
        snapshot->height = CORE4_CAMERA_HEIGHT;
        snapshot->appFrameSeq = g_appFrameSeq;
        snapshot->tickMs = tickMs;
        *copyCycles = (timingValid != 0u) ? (endCycles - startCycles) : 0u;
    }

    return captured;
}
