#ifndef PARAM_SYNC_MOTOR_SAFETY_H
#define PARAM_SYNC_MOTOR_SAFETY_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "motorControl.h"

static inline uint8_t core2ParamSyncMotorSnapshotIsStopped(
    const motorControlSnapshotStruct *motor)
{
    if (motor == NULL || motor->valid == 0u ||
        !isfinite(motor->fl.feedbackSpeed) ||
        !isfinite(motor->fr.feedbackSpeed) ||
        !isfinite(motor->bl.feedbackSpeed) ||
        !isfinite(motor->br.feedbackSpeed) ||
        !isfinite(motor->fl.motorOutput) ||
        !isfinite(motor->fr.motorOutput) ||
        !isfinite(motor->bl.motorOutput) ||
        !isfinite(motor->br.motorOutput) ||
        motor->fl.feedbackSpeed != 0.0f ||
        motor->fr.feedbackSpeed != 0.0f ||
        motor->bl.feedbackSpeed != 0.0f ||
        motor->br.feedbackSpeed != 0.0f ||
        motor->fl.motorOutput != 0.0f ||
        motor->fr.motorOutput != 0.0f ||
        motor->bl.motorOutput != 0.0f ||
        motor->br.motorOutput != 0.0f) return 0u;
    return 1u;
}

#endif
