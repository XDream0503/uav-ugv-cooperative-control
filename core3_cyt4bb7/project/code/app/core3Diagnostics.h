#ifndef CORE3_DIAGNOSTICS_H
#define CORE3_DIAGNOSTICS_H

#include <stdint.h>

#include "core3CameraService.h"
#include "core3Menu.h"
#include "core3Runtime.h"
#include "core3VisionPipeline.h"

void core3DiagnosticsDisplayInitEarly(void);
void core3DiagnosticsRuntimeInit(void);
uint8_t core3DiagnosticsTimingValid(void);
uint32_t core3DiagnosticsCycleNow(void);
uint32_t core3DiagnosticsCyclesToUs(uint32_t cycles);
void core3DiagnosticsUpdateRgb(const core3RuntimeStatus *status, uint32_t tickMs);
uint32_t core3DiagnosticsRenderPreview(const core3CameraSnapshot *snapshot,
    const core3RuntimeStatus *status,
    const core3VisionObservation *observation);
uint32_t core3DiagnosticsRenderHud(const core3RuntimeStatus *status);
uint32_t core3DiagnosticsRenderInitFaultSummary(uint8_t failedMask,
    uint8_t unverifiedMask,
    uint8_t secondsLeft);
uint32_t core3DiagnosticsRenderMenu(const core3MenuView *view);
uint32_t core3DiagnosticsRenderThresholdEditor(const core3MenuView *view,
    const core3CameraSnapshot *snapshot,
    const uint8_t *detectPreview,
    uint8_t updateImages);

#endif /* CORE3_DIAGNOSTICS_H */
