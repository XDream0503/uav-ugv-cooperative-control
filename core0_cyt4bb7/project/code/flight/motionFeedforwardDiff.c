#include "motionFeedforwardDiff.h"

#include "commonDef.h"
#include "configFlightControlDefaults.h"
#include "flightParams.h"
#include "lowPassFilter.h"

static float motionCmdDvX = 0.0f; /* MOTION vx 指令微分 m/s^2，经限幅+低通；首帧/超时为 0 */
static float motionCmdDvY = 0.0f; /* MOTION vy 指令微分 m/s^2，经限幅+低通；首帧/超时为 0 */
static LowPassFilterData motionDiffLpfVx;
static LowPassFilterData motionDiffLpfVy;
static uint8_t motionDiffPrimed = 0u;
static uint32_t motionDiffLastSeq = 0u;
static uint32_t motionDiffLastMs = 0u;
static uint32_t motionDiffLastFilterMs = 0u;
static float motionDiffLastVx = 0.0f;
static float motionDiffLastVy = 0.0f;
static float motionDiffLimitX;
static float motionDiffLimitY;
static float motionDiffAlphaX;
static float motionDiffAlphaY;

static float motionDiffFilterAxis(LowPassFilterData *lpf, float raw, float limit, float alpha)
{
    if (limit <= 0.0f)
    {
        lowPassFilterReset(lpf, 0.0f);
        return 0.0f;
    }
    lpf->alpha = clampf(alpha, FLIGHT_LPF_ALPHA_MIN, FLIGHT_LPF_ALPHA_MAX);
    raw = clampf(raw, -limit, limit);
    lowPassFilter(lpf, raw);
    return lpf->filteredValue;
}

void motionFeedforwardDiffReset(void)
{
    motionCmdDvX = 0.0f;
    motionCmdDvY = 0.0f;
    motionDiffPrimed = 0u;
    motionDiffLastSeq = 0u;
    motionDiffLastMs = 0u;
    motionDiffLastFilterMs = 0u;
    motionDiffLastVx = 0.0f;
    motionDiffLastVy = 0.0f;
    lowPassFilterReset(&motionDiffLpfVx, 0.0f);
    lowPassFilterReset(&motionDiffLpfVy, 0.0f);
}

void motionFeedforwardDiffInit(void)
{
    lowPassFilterInit(&motionDiffLpfVx, FLIGHT_MOTION_FF_VX_DIFF_LPF_ALPHA);
    lowPassFilterInit(&motionDiffLpfVy, FLIGHT_MOTION_FF_VY_DIFF_LPF_ALPHA);
    motionFeedforwardDiffReset();
    motionFeedforwardDiffApplyParams();
}

void motionFeedforwardDiffApplyParams(void)
{
    flightParamsStruct params;
    flightParamsGetActive(&params);
    motionDiffLimitX = params.motionFfVxDiffLimitMps2;
    motionDiffLimitY = params.motionFfVyDiffLimitMps2;
    motionDiffAlphaX = params.motionFfVxDiffLpfAlpha;
    motionDiffAlphaY = params.motionFfVyDiffLpfAlpha;
}

static void motionFeedforwardDiffDecay(uint32_t nowMs)
{
    if (!motionDiffPrimed) return;

    if ((nowMs - motionDiffLastFilterMs) >= (uint32_t) FLIGHT_MOTION_FF_DIFF_DT_MIN_MS)
    {
        motionCmdDvX = motionDiffFilterAxis(&motionDiffLpfVx, 0.0f,
            motionDiffLimitX, motionDiffAlphaX);
        motionCmdDvY = motionDiffFilterAxis(&motionDiffLpfVy, 0.0f,
            motionDiffLimitY, motionDiffAlphaY);
        motionDiffLastFilterMs = nowMs;
    }
}

void motionFeedforwardDiffUpdate(float vx, float vy, uint32_t rxSeq, uint32_t nowMs)
{
    if (!motionDiffPrimed)
    {
        motionDiffPrimed = 1u;
        motionDiffLastSeq = rxSeq;
        motionDiffLastMs = nowMs;
        motionDiffLastFilterMs = nowMs;
        motionDiffLastVx = vx;
        motionDiffLastVy = vy;
        motionCmdDvX = 0.0f;
        motionCmdDvY = 0.0f;
        lowPassFilterReset(&motionDiffLpfVx, 0.0f);
        lowPassFilterReset(&motionDiffLpfVy, 0.0f);
        return;
    }

    if (rxSeq != motionDiffLastSeq)
    {
        uint32_t dtMs = nowMs - motionDiffLastMs;
        float invDtS;
        float rawDx;
        float rawDy;
        if (dtMs < (uint32_t) FLIGHT_MOTION_FF_DIFF_DT_MIN_MS)
        {
            dtMs = (uint32_t) FLIGHT_MOTION_FF_DIFF_DT_MIN_MS;
        }
        invDtS = 1000.0f / (float) dtMs;
        rawDx = (vx - motionDiffLastVx) * invDtS;
        rawDy = (vy - motionDiffLastVy) * invDtS;

        motionCmdDvX = motionDiffFilterAxis(&motionDiffLpfVx, rawDx,
            motionDiffLimitX, motionDiffAlphaX);
        motionCmdDvY = motionDiffFilterAxis(&motionDiffLpfVy, rawDy,
            motionDiffLimitY, motionDiffAlphaY);

        motionDiffLastSeq = rxSeq;
        motionDiffLastMs = nowMs;
        motionDiffLastFilterMs = nowMs;
        motionDiffLastVx = vx;
        motionDiffLastVy = vy;
    }
    else
    {
        motionFeedforwardDiffDecay(nowMs);
    }
}

float motionFeedforwardDiffGetDvX(void)
{
    return motionCmdDvX;
}

float motionFeedforwardDiffGetDvY(void)
{
    return motionCmdDvY;
}
