#ifndef CORE4_DIAGNOSTICS_H
#define CORE4_DIAGNOSTICS_H

#include <stdint.h>

#include "core4CameraService.h"
#include "core4Menu.h"
#include "core4Runtime.h"
#include "core4VisionPipeline.h"

void core4DiagnosticsDisplayInitEarly(void);
void core4DiagnosticsRuntimeInit(void);
uint8_t core4DiagnosticsTimingValid(void);
uint32_t core4DiagnosticsCycleNow(void);
uint32_t core4DiagnosticsCyclesToUs(uint32_t cycles);
void core4DiagnosticsUpdateRgb(const core4RuntimeStatus *status, uint32_t tickMs);
uint32_t core4DiagnosticsRenderPreview(const core4CameraSnapshot *snapshot,
    const core4RuntimeStatus *status,
    const core4VisionObservation *observation);
uint32_t core4DiagnosticsRenderHud(const core4RuntimeStatus *status);
uint32_t core4DiagnosticsRenderInitFaultSummary(uint8_t failedMask,
    uint8_t unverifiedMask,
    uint8_t secondsLeft);
uint32_t core4DiagnosticsRenderMenu(const core4MenuView *view);
uint32_t core4DiagnosticsRenderThresholdEditor(const core4MenuView *view,
    const core4CameraSnapshot *snapshot,
    const uint8_t *detectPreview,
    uint8_t updateImages);

#endif /* CORE4_DIAGNOSTICS_H */
