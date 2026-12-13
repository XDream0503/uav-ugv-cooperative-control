#ifndef _TAKEOFF_MOTION_GATE_H_
#define _TAKEOFF_MOTION_GATE_H_

#include <stdint.h>

typedef enum
{
    TAKEOFF_MOTION_PHASE_INACTIVE = 0u,
    TAKEOFF_MOTION_PHASE_DELAY,
    TAKEOFF_MOTION_PHASE_PREBEACON,
    TAKEOFF_MOTION_PHASE_NORMAL
} takeoffMotionPhaseEnum;

typedef struct
{
    uint32_t nowMs;
    uint8_t systemMode;
    uint8_t core0StatusValid;
    uint8_t launched;
    uint8_t cruiseQualified; /* 本架次已到CRUISE且未进入RAMP/正式缓降。 */
    uint8_t runtimePermitted; /* 本拍链路、相机、身份与屏障资格。 */
} takeoffMotionGateInputStruct;

typedef struct
{
    uint32_t epoch;
    uint8_t phase;
    uint8_t motionUnlocked;
    uint8_t suppressNavigator;
    uint8_t startupForwardActive;
} takeoffMotionGateDecisionStruct;

void takeoffMotionGateInit(void);
void takeoffMotionGateApplyParams(uint16_t postTakeoffDelayMs);
void takeoffMotionGatePrepare(const takeoffMotionGateInputStruct *input,
    takeoffMotionGateDecisionStruct *decision);
void takeoffMotionGateFinalize(uint8_t freshTargetAccepted,
    takeoffMotionGateDecisionStruct *decision);

#endif /* _TAKEOFF_MOTION_GATE_H_ */
