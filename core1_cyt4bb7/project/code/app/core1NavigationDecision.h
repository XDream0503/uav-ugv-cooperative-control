#ifndef CORE1_NAVIGATION_DECISION_H
#define CORE1_NAVIGATION_DECISION_H

#include <stdint.h>

typedef enum
{
    CORE1_NAV_DECISION_BARRIER = 0u,
    CORE1_NAV_DECISION_STARTUP_FORWARD,
    CORE1_NAV_DECISION_CANDIDATE,
    CORE1_NAV_DECISION_INVALID
} core1NavigationDecisionKind;

typedef struct
{
    uint8_t barrierRequired;
    uint8_t headingValid;
    uint8_t lastTargetValid;
    uint8_t startupForwardActive;
    uint8_t candidateValid;
    uint8_t searchActive;
} core1NavigationDecisionInput;

core1NavigationDecisionKind core1NavigationDecisionSelect(
    const core1NavigationDecisionInput *input);

#endif /* CORE1_NAVIGATION_DECISION_H */
