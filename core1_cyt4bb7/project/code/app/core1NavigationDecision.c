#include "core1NavigationDecision.h"

core1NavigationDecisionKind core1NavigationDecisionSelect(
    const core1NavigationDecisionInput *input)
{
    if (input == 0) return CORE1_NAV_DECISION_BARRIER;
    if (input->barrierRequired != 0u) return CORE1_NAV_DECISION_BARRIER;

    /* heading保持窗耗尽后，TRACK和首灯前直行都不能盖过已经成立的
     * 纯wz SEARCH；该规则同样适用于尚未建立历史owner的冷启动。 */
    if ((input->headingValid == 0u) && (input->searchActive != 0u))
        return CORE1_NAV_DECISION_CANDIDATE;
    if ((input->headingValid == 0u) && (input->lastTargetValid != 0u))
        return CORE1_NAV_DECISION_BARRIER;
    if ((input->startupForwardActive != 0u) &&
        (input->candidateValid == 0u))
        return CORE1_NAV_DECISION_STARTUP_FORWARD;
    if (input->searchActive != 0u) return CORE1_NAV_DECISION_CANDIDATE;
    if ((input->candidateValid != 0u) && (input->headingValid == 0u))
        return CORE1_NAV_DECISION_BARRIER;
    if (input->candidateValid != 0u) return CORE1_NAV_DECISION_CANDIDATE;
    if (input->startupForwardActive != 0u)
        return CORE1_NAV_DECISION_STARTUP_FORWARD;
    return CORE1_NAV_DECISION_INVALID;
}
