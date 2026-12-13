#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "core1NavigationDecision.h"

static core1NavigationDecisionInput baseInput(void)
{
    core1NavigationDecisionInput input;
    memset(&input, 0, sizeof(input));
    input.headingValid = 1u;
    return input;
}

int main(void)
{
    core1NavigationDecisionInput input = baseInput();

    input.startupForwardActive = 1u;
    assert(core1NavigationDecisionSelect(&input) ==
        CORE1_NAV_DECISION_STARTUP_FORWARD);

    /* P1回归：无历史owner、heading超时且SEARCH已成立时，纯wz SEARCH必须
     * 先于首灯前直行，FirstGo开关不能把它覆盖为vx或硬零。 */
    input.headingValid = 0u;
    input.searchActive = 1u;
    assert(core1NavigationDecisionSelect(&input) ==
        CORE1_NAV_DECISION_CANDIDATE);

    input.lastTargetValid = 1u;
    input.searchActive = 0u;
    assert(core1NavigationDecisionSelect(&input) ==
        CORE1_NAV_DECISION_BARRIER);

    input.headingValid = 1u;
    input.lastTargetValid = 0u;
    input.candidateValid = 1u;
    assert(core1NavigationDecisionSelect(&input) ==
        CORE1_NAV_DECISION_CANDIDATE);

    input.barrierRequired = 1u;
    input.searchActive = 1u;
    assert(core1NavigationDecisionSelect(&input) ==
        CORE1_NAV_DECISION_BARRIER);

    puts("core1_navigation_decision_test: PASS");
    return 0;
}
