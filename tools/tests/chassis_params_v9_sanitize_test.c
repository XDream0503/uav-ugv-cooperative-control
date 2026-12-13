#include <assert.h>
#include <math.h>
#include <string.h>

#include "chassisParams.h"
#include "configChassisPidDefaults.h"

void chassisParamsFlashLoad(chassisParamStruct *params) { (void) params; }
void chassisParamsFlashSave(const chassisParamStruct *params) { (void) params; }
void chassisParamsFlashErase(void) {}

int main(void)
{
    chassisParamStruct params;
    chassisParamStruct defaults;

    chassisParamsLoadDefaults(&defaults);
    assert(sizeof(chassisParamStruct) == 160u);
    assert(defaults.yawRate.kp == 6.0f);
    assert(defaults.yawRate.ki == 0.031f);
    assert(defaults.yawRateIntegralMax == 15.0f);
    assert(defaults.headingKp == 9.0f);
    assert(defaults.headingRateLimit == 1.0f);

    params = defaults;
    params.headingKp = -1.0f;
    params.headingRateLimit = 100.0f;
    chassisParamsSanitize(&params);
    assert(params.headingKp == 0.0f);
    assert(params.headingRateLimit == CHASSIS_HEADING_RATE_LIMIT_MAX_RADPS);

    params = defaults;
    params.headingKp = NAN;
    params.loraVMaxMps = 123.0f;
    chassisParamsSanitize(&params);
    assert(memcmp(&params, &defaults, sizeof(params)) == 0);
    return 0;
}
