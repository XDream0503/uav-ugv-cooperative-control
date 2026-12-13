#include "beaconTargetContinuity.h"

#include <math.h>
#include <string.h>

#include "observerLinkProtocol.h"

#define DYNAMIC_CENTER_X_MIN (-188.0f)
#define DYNAMIC_CENTER_X_MAX (375.0f)
#define DYNAMIC_CENTER_Y_MIN (-120.0f)
#define DYNAMIC_CENTER_Y_MAX (239.0f)
#define PI_F (3.1415927f)

static uint8_t finiteFloat(float value)
{
    return (uint8_t) ((value == value) && (value > -3.4028234e38f) &&
        (value < 3.4028234e38f));
}

static uint8_t profileValid(const beaconSourceProfile *profile)
{
    uint8_t commonValid;
    uint8_t headingValid;
    if (profile == 0) return 0u;
    commonValid = (uint8_t) (finiteFloat(profile->centerX) &&
        finiteFloat(profile->centerY) && finiteFloat(profile->scale) &&
        (profile->centerX >= DYNAMIC_CENTER_X_MIN) &&
        (profile->centerX <= DYNAMIC_CENTER_X_MAX) &&
        (profile->centerY >= DYNAMIC_CENTER_Y_MIN) &&
        (profile->centerY <= DYNAMIC_CENTER_Y_MAX) &&
        (profile->scale > 0.0f) && (profile->scale <= 10.0f));
    if (commonValid == 0u) return 0u;
    if (profile->geometryMode == BEACON_SOURCE_GEOMETRY_DOWNWARD_HEADING)
    {
        return (uint8_t) (finiteFloat(profile->bodyHeadingRad) &&
            (profile->bodyHeadingRad >= -PI_F) &&
            (profile->bodyHeadingRad <= PI_F));
    }
    if ((profile->geometryMode != BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED) &&
        (profile->geometryMode != BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING)) return 0u;
    headingValid = (uint8_t) (finiteFloat(profile->bodyHeadingRad) &&
        (profile->bodyHeadingRad >= -PI_F) &&
        (profile->bodyHeadingRad <= PI_F));
    return (uint8_t) (finiteFloat(profile->mountYawRad) &&
        (profile->mountYawRad >= -PI_F) && (profile->mountYawRad <= PI_F) &&
        (profile->mirrorX <= 1u) &&
        ((profile->errorFwdSign == 1) || (profile->errorFwdSign == -1)) &&
        ((profile->errorRightSign == 1) || (profile->errorRightSign == -1)) &&
        ((profile->geometryMode == BEACON_SOURCE_GEOMETRY_OBSERVER_FIXED) ||
         (headingValid != 0u)));
}

static uint8_t convertPoint(const beaconSourceProfile *profile,
    uint16_t x, uint16_t y, float *errFwd, float *errRight)
{
    float u;
    float v;
    float c;
    float s;
    float fixedFwd;
    float fixedRight;
    if ((profileValid(profile) == 0u) || (errFwd == 0) || (errRight == 0))
        return 0u;
    u = ((float) x - profile->centerX) * profile->scale;
    v = ((float) y - profile->centerY) * profile->scale;
    if (profile->geometryMode == BEACON_SOURCE_GEOMETRY_DOWNWARD_HEADING)
    {
        c = cosf(profile->bodyHeadingRad);
        s = sinf(profile->bodyHeadingRad);
        *errFwd = c * u + s * v;
        *errRight = -s * u + c * v;
    }
    else
    {
        if (profile->mirrorX != 0u) u = -u;
        c = cosf(profile->mountYawRad);
        s = sinf(profile->mountYawRad);
        fixedRight = (float) profile->errorRightSign * (c * u - s * v);
        fixedFwd = (float) profile->errorFwdSign * (s * u + c * v);
        if (profile->geometryMode == BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING)
        {
            c = cosf(profile->bodyHeadingRad);
            s = sinf(profile->bodyHeadingRad);
            *errFwd = c * fixedFwd + s * fixedRight;
            *errRight = -s * fixedFwd + c * fixedRight;
        }
        else
        {
            *errFwd = fixedFwd;
            *errRight = fixedRight;
        }
    }
    return (uint8_t) (finiteFloat(*errFwd) && finiteFloat(*errRight));
}

uint8_t beaconTargetContinuityBodyToObserver(const beaconSourceProfile *profile,
    float errFwd, float errRight, float *u, float *v)
{
    float c;
    float s;
    float fixedFwd = errFwd;
    float fixedRight = errRight;
    if ((profileValid(profile) == 0u) || (u == 0) || (v == 0) ||
        (finiteFloat(errFwd) == 0u) || (finiteFloat(errRight) == 0u)) return 0u;
    if (profile->geometryMode == BEACON_SOURCE_GEOMETRY_DOWNWARD_HEADING)
    {
        c = cosf(profile->bodyHeadingRad);
        s = sinf(profile->bodyHeadingRad);
        *u = c * errFwd - s * errRight;
        *v = s * errFwd + c * errRight;
    }
    else
    {
        if (profile->geometryMode == BEACON_SOURCE_GEOMETRY_OBSERVER_HEADING)
        {
            c = cosf(profile->bodyHeadingRad);
            s = sinf(profile->bodyHeadingRad);
            fixedFwd = c * errFwd - s * errRight;
            fixedRight = s * errFwd + c * errRight;
        }
        fixedFwd /= (float) profile->errorFwdSign;
        fixedRight /= (float) profile->errorRightSign;
        c = cosf(profile->mountYawRad);
        s = sinf(profile->mountYawRad);
        *u = c * fixedRight + s * fixedFwd;
        *v = -s * fixedRight + c * fixedFwd;
        if (profile->mirrorX != 0u) *u = -*u;
    }
    return (uint8_t) (finiteFloat(*u) && finiteFloat(*v));
}

static uint8_t convertCandidate(const beaconSourceObservationView *view,
    const beaconConfirmedStruct *track,
    beaconControlCandidate *candidate)
{
    if ((view == 0) || (track == 0) || (candidate == 0) ||
        (profileValid(&view->profile) == 0u) || (track->fresh == 0u) ||
        (track->trackId == 0u) ||
        ((track->flags & BEACON_CONFIRMED_FLAG_BORDER_REJECTED) != 0u)) return 0u;
    memset(candidate, 0, sizeof(*candidate));
    candidate->valid = 1u;
    candidate->fresh = 1u;
    candidate->sourceId = view->sourceId;
    candidate->trackId = track->trackId;
    candidate->size = track->size;
    candidate->centerX = track->centerX;
    candidate->centerY = track->centerY;
    candidate->predictedX = track->predX;
    candidate->predictedY = track->predY;
    candidate->session = view->session;
    candidate->observationSeq = view->observationSeq;
    candidate->intentScale = 1.0f;
    candidate->sourceCenterX = view->profile.centerX;
    candidate->sourceCenterY = view->profile.centerY;
    if ((convertPoint(&view->profile, track->centerX, track->centerY,
            &candidate->errFwd, &candidate->errRight) == 0u) ||
        (convertPoint(&view->profile, track->predX, track->predY,
            &candidate->predictedFwd, &candidate->predictedRight) == 0u))
        return 0u;
    candidate->velocityRight = candidate->predictedRight - candidate->errRight;
    candidate->velocityFwd = candidate->predictedFwd - candidate->errFwd;
    return (uint8_t) (finiteFloat(candidate->errRight) &&
        finiteFloat(candidate->errFwd) && finiteFloat(candidate->predictedRight) &&
        finiteFloat(candidate->predictedFwd));
}

static const beaconSourceObservationView *findCurrentView(
    const beaconSourceObservationView *views, uint8_t viewCount,
    const beaconControlCandidate *last)
{
    uint8_t i;
    if ((views == 0) || (last == 0)) return 0;
    for (i = 0u; i < viewCount; i++)
    {
        if ((views[i].sourceId == last->sourceId) &&
            (views[i].session == last->session) &&
            (profileValid(&views[i].profile) != 0u)) return &views[i];
    }
    return 0;
}

static uint8_t buildEdgeHoldCandidate(
    const beaconSourceObservationView *views, uint8_t viewCount,
    const beaconControlCandidate *last, float intentScale,
    beaconControlCandidate *candidate)
{
    const beaconSourceObservationView *view = findCurrentView(views, viewCount, last);
    if ((view == 0) || (candidate == 0)) return 0u;
    *candidate = *last;
    candidate->fresh = 0u;
    candidate->holding = 1u;
    candidate->intentScale = intentScale;
    candidate->observationSeq = view->observationSeq;
    if (convertPoint(&view->profile, last->predictedX, last->predictedY,
            &candidate->errFwd, &candidate->errRight) == 0u) return 0u;
    candidate->predictedFwd = candidate->errFwd;
    candidate->predictedRight = candidate->errRight;
    candidate->velocityFwd = 0.0f;
    candidate->velocityRight = 0.0f;
    return 1u;
}

static uint8_t buildScoringReference(
    const beaconSourceObservationView *views, uint8_t viewCount,
    const beaconTargetContinuity *continuity, float *refFwd, float *refRight)
{
    const beaconSourceObservationView *view;
    uint16_t x;
    uint16_t y;
    if ((continuity == 0) || (continuity->last.valid == 0u) ||
        (refFwd == 0) || (refRight == 0)) return 0u;
    view = findCurrentView(views, viewCount, &continuity->last);
    if (view == 0) return 0u;
    x = continuity->trendValid ? continuity->last.predictedX :
        continuity->last.centerX;
    y = continuity->trendValid ? continuity->last.predictedY :
        continuity->last.centerY;
    return convertPoint(&view->profile, x, y, refFwd, refRight);
}

static uint32_t updateClock(beaconTargetContinuity *continuity,
    uint32_t tickMs)
{
    uint32_t elapsedMs;
    if (continuity->clockPrimed == 0u)
    {
        continuity->clockPrimed = 1u;
        continuity->clockTickMs = tickMs;
        return 0u;
    }
    elapsedMs = (uint32_t) (tickMs - continuity->clockTickMs);
    continuity->clockTickMs = tickMs;
    return elapsedMs;
}

static void pauseTargetTimer(beaconTargetContinuity *continuity,
    uint32_t elapsedMs)
{
    if (continuity->last.valid != 0u)
        continuity->lastTickMs += elapsedMs;
}

static void pauseSearchTimer(beaconTargetContinuity *continuity,
    uint32_t elapsedMs)
{
    if (continuity->searchRunning != 0u)
        continuity->searchStartTickMs += elapsedMs;
}

static void advanceSearch(beaconTargetContinuity *continuity,
    uint32_t tickMs, uint16_t searchTimeoutMs, uint8_t searchEnabled,
    uint8_t allowStart)
{
    if (searchEnabled == 0u)
    {
        continuity->searchRunning = 0u;
        continuity->searchTimedOut = 0u;
    }
    else if (continuity->searchTimedOut == 0u)
    {
        if ((continuity->searchRunning == 0u) && (allowStart != 0u))
        {
            continuity->searchRunning = 1u;
            continuity->searchStartTickMs = tickMs;
        }
        if ((continuity->searchRunning != 0u) && (searchTimeoutMs != 0u) &&
            ((uint32_t) (tickMs - continuity->searchStartTickMs) >=
                searchTimeoutMs))
        {
            continuity->searchRunning = 0u;
            continuity->searchTimedOut = 1u;
        }
    }
}

static float edgeHoldIntentScale(uint32_t elapsedMs, uint16_t edgeHoldMs)
{
    if ((edgeHoldMs == 0u) || (elapsedMs >= edgeHoldMs)) return 0.0f;
    return 1.0f - (float) elapsedMs / (float) edgeHoldMs;
}

static uint8_t sequenceAdvanced(uint32_t previous, uint32_t current)
{
    uint32_t delta = (uint32_t) (current - previous);
    return (uint8_t) ((delta != 0u) && (delta < 0x80000000u));
}

static uint8_t consumeBorderRejection(beaconTargetContinuity *continuity,
    const beaconSourceObservationView *views, uint8_t viewCount)
{
    uint8_t i;
    if ((continuity->last.valid == 0u) || (views == 0)) return 0u;
    for (i = 0u; i < viewCount; i++)
    {
        uint16_t j;
        if ((views[i].tracks == 0) ||
            (views[i].sourceId != continuity->last.sourceId) ||
            (views[i].session != continuity->last.session) ||
            (sequenceAdvanced(continuity->last.observationSeq,
                views[i].observationSeq) == 0u)) continue;
        for (j = 0u; j < views[i].count; j++)
        {
            const beaconConfirmedStruct *track = &views[i].tracks[j];
            if ((track->trackId == continuity->last.trackId) &&
                (track->flags == BEACON_CONFIRMED_FLAG_BORDER_REJECTED))
            {
                memset(&continuity->last, 0, sizeof(continuity->last));
                continuity->trendValid = 0u;
                continuity->edgeHoldActive = 0u;
                return 1u;
            }
        }
    }
    return 0u;
}

static uint8_t sourceRank(uint8_t source, uint8_t current)
{
    if ((current != OBSERVER_LINK_SOURCE_NONE) && (source == current)) return 0u;
    if (source == OBSERVER_LINK_SOURCE_CORE1) return 1u;
    if (source == OBSERVER_LINK_SOURCE_CORE3) return 2u;
    return 3u;
}

static uint8_t tieBefore(const beaconControlCandidate *left,
    const beaconControlCandidate *right,
    uint8_t current)
{
    uint8_t lr = sourceRank(left->sourceId, current);
    uint8_t rr = sourceRank(right->sourceId, current);
    if (lr != rr) return (uint8_t) (lr < rr);
    if (left->session != right->session) return (uint8_t) (left->session < right->session);
    return (uint8_t) (left->trackId < right->trackId);
}

static uint8_t selectExactCurrentCandidate(
    const beaconTargetContinuity *continuity,
    const beaconSourceObservationView *views,
    uint8_t viewCount,
    beaconControlCandidate *candidate)
{
    uint8_t i;
    if ((continuity == 0) || (continuity->last.valid == 0u) ||
        (views == 0) || (candidate == 0)) return 0u;
    for (i = 0u; i < viewCount; i++)
    {
        uint16_t j;
        if ((views[i].fresh == 0u) || (views[i].tracks == 0) ||
            (views[i].sourceId != continuity->last.sourceId) ||
            (views[i].session != continuity->last.session)) continue;
        for (j = 0u; j < views[i].count; j++)
        {
            if ((views[i].tracks[j].trackId == continuity->last.trackId) &&
                (convertCandidate(&views[i], &views[i].tracks[j], candidate) != 0u))
                return 1u;
        }
    }
    return 0u;
}

static uint8_t selectBestCandidate(
    const beaconTargetContinuity *continuity,
    const beaconSourceObservationView *views,
    uint8_t viewCount,
    beaconControlCandidate *best)
{
    float bestScore = 3.4028234e38f;
    float referenceFwd = 0.0f;
    float referenceRight = 0.0f;
    uint8_t haveBest = 0u;
    uint8_t referenceValid = 0u;
    uint8_t currentOwner = OBSERVER_LINK_SOURCE_NONE;
    uint8_t i;
    if (best == 0) return 0u;
    memset(best, 0, sizeof(*best));
    if ((continuity == 0) || (views == 0)) return 0u;
    if (continuity->last.valid != 0u)
    {
        referenceValid = buildScoringReference(views, viewCount, continuity,
            &referenceFwd, &referenceRight);
        if (referenceValid != 0u) currentOwner = continuity->last.sourceId;
    }
    /* 三来源统一评分。历史仍有效时，使用上一目标车体系预测位置
     * 同拍完成跨视野连续交接。 */
    for (i = 0u; i < viewCount; i++)
    {
        uint16_t j;
        if ((views[i].fresh == 0u) || (views[i].tracks == 0)) continue;
        for (j = 0u; j < views[i].count; j++)
        {
            beaconControlCandidate next;
            float df;
            float dr;
            float score;
            if (convertCandidate(&views[i], &views[i].tracks[j], &next) == 0u)
                continue;
            if (referenceValid != 0u)
            {
                df = next.errFwd - referenceFwd;
                dr = next.errRight - referenceRight;
            }
            else
            {
                df = next.errFwd;
                dr = next.errRight;
            }
            score = df * df + dr * dr;
            if ((haveBest == 0u) || (score < bestScore) ||
                ((score == bestScore) && tieBefore(&next, best, currentOwner)))
            {
                *best = next;
                bestScore = score;
                haveBest = 1u;
            }
        }
    }
    return haveBest;
}

static uint8_t selectCore1VerticalExtreme(
    const beaconSourceObservationView *views,
    uint8_t viewCount,
    uint8_t previousOwner,
    beaconControlCandidate *candidate)
{
    uint8_t haveCandidate = 0u;
    uint8_t i;
    if ((views == 0) || (candidate == 0) ||
        ((previousOwner != OBSERVER_LINK_SOURCE_CORE3) &&
        (previousOwner != OBSERVER_LINK_SOURCE_CORE4))) return 0u;
    for (i = 0u; i < viewCount; i++)
    {
        uint16_t j;
        if ((views[i].sourceId != OBSERVER_LINK_SOURCE_CORE1) ||
            (views[i].fresh == 0u) || (views[i].tracks == 0)) continue;
        for (j = 0u; j < views[i].count; j++)
        {
            beaconControlCandidate next;
            uint8_t moreExtreme;
            if (convertCandidate(&views[i], &views[i].tracks[j], &next) == 0u)
                continue;
            moreExtreme = (previousOwner == OBSERVER_LINK_SOURCE_CORE4) ?
                (uint8_t) (next.centerY < candidate->centerY) :
                (uint8_t) (next.centerY > candidate->centerY);
            if ((haveCandidate == 0u) || (moreExtreme != 0u) ||
                ((next.centerY == candidate->centerY) &&
                tieBefore(&next, candidate, OBSERVER_LINK_SOURCE_NONE)))
            {
                *candidate = next;
                haveCandidate = 1u;
            }
        }
    }
    return haveCandidate;
}

void beaconTargetContinuityInit(beaconTargetContinuity *continuity)
{
    if (continuity != 0) memset(continuity, 0, sizeof(*continuity));
}

void beaconTargetContinuityStep(beaconTargetContinuity *continuity,
    const beaconSourceObservationView *views,
    uint8_t viewCount,
    uint32_t tickMs,
    uint16_t edgeHoldMs,
    uint16_t searchTimeoutMs,
    uint8_t searchEnabled,
    uint8_t targetAdvanceAllowed,
    uint8_t searchAdvanceAllowed,
    beaconTargetContinuityOutput *output)
{
    beaconControlCandidate best;
    float referenceFwd = 0.0f;
    float referenceRight = 0.0f;
    uint32_t clockElapsedMs;
    uint8_t haveBest = 0u;
    uint8_t referenceValid = 1u;
    uint8_t previousOwner;
    uint8_t i;
    if ((continuity == 0) || (views == 0) || (output == 0)) return;
    memset(output, 0, sizeof(*output));
    clockElapsedMs = updateClock(continuity, tickMs);
    previousOwner = continuity->last.valid ? continuity->last.sourceId :
        continuity->rejectedOwnerSource;
    if (consumeBorderRejection(continuity, views, viewCount) != 0u)
    {
        continuity->rejectedOwnerSource =
            ((previousOwner == OBSERVER_LINK_SOURCE_CORE3) ||
            (previousOwner == OBSERVER_LINK_SOURCE_CORE4)) ? previousOwner :
            OBSERVER_LINK_SOURCE_NONE;
    }
    for (i = 0u; i < viewCount; i++)
    {
        uint16_t j;
        if ((views[i].fresh == 0u) || (views[i].tracks == 0)) continue;
        for (j = 0u; j < views[i].count; j++)
        {
            beaconControlCandidate qualified;
            if (convertCandidate(&views[i], &views[i].tracks[j],
                &qualified) == 0u) continue;
            if (output->qualifiedCount < 255u) output->qualifiedCount++;
        }
    }
    if (continuity->last.valid != 0u)
    {
        referenceValid = buildScoringReference(views, viewCount, continuity,
            &referenceFwd, &referenceRight);
    }
    if (targetAdvanceAllowed == 0u)
    {
        if (searchAdvanceAllowed != 0u)
        {
            uint8_t edgeHoldExpired = (uint8_t) ((continuity->last.valid == 0u) ||
                (edgeHoldMs == 0u) ||
                ((uint32_t) (tickMs - continuity->lastTickMs) > edgeHoldMs));
            if (edgeHoldExpired != 0u)
            {
                continuity->edgeHoldActive = 0u;
            }
            advanceSearch(continuity, tickMs, searchTimeoutMs, searchEnabled,
                edgeHoldExpired);
        }
        else
        {
            pauseTargetTimer(continuity, clockElapsedMs);
            pauseSearchTimer(continuity, clockElapsedMs);
        }
        output->searchActive = (uint8_t) (searchEnabled &&
            continuity->searchRunning &&
            !continuity->searchTimedOut);
        output->searchDirection = (continuity->searchDirection == 0) ? 1 :
            continuity->searchDirection;
        return;
    }
    if (referenceValid == 0u)
    {
        continuity->last.valid = 0u;
        continuity->trendValid = 0u;
    }
    haveBest = selectExactCurrentCandidate(continuity, views, viewCount, &best);
    if (haveBest == 0u)
    {
        haveBest = selectBestCandidate(continuity, views, viewCount, &best);
        if ((haveBest != 0u) &&
            (best.sourceId == OBSERVER_LINK_SOURCE_CORE1) &&
            ((previousOwner == OBSERVER_LINK_SOURCE_CORE3) ||
            (previousOwner == OBSERVER_LINK_SOURCE_CORE4)))
        {
            (void) selectCore1VerticalExtreme(views, viewCount,
                previousOwner, &best);
        }
    }
    if (haveBest != 0u)
    {
        continuity->rejectedOwnerSource = OBSERVER_LINK_SOURCE_NONE;
        continuity->searchRunning = 0u;
        continuity->searchTimedOut = 0u;
        continuity->trendValid = continuity->last.valid;
        continuity->last = best;
        continuity->lastTickMs = tickMs;
        continuity->edgeHoldActive = 0u;
        continuity->searchDirection = (best.errRight < 0.0f) ? -1 : 1;
        output->candidate = best;
    }
    else if ((continuity->last.valid != 0u) &&
        ((uint32_t) (tickMs - continuity->lastTickMs) <= edgeHoldMs) &&
        (edgeHoldMs != 0u) &&
        (findCurrentView(views, viewCount, &continuity->last) != 0))
    {
        uint32_t elapsedMs = (uint32_t) (tickMs - continuity->lastTickMs);
        float intentScale = edgeHoldIntentScale(elapsedMs, edgeHoldMs);
        continuity->searchRunning = 0u;
        continuity->edgeHoldActive = 1u;
        if (buildEdgeHoldCandidate(views, viewCount, &continuity->last,
                intentScale, &output->candidate) == 0u)
        {
            memset(&output->candidate, 0, sizeof(output->candidate));
            continuity->edgeHoldActive = 0u;
        }
    }
    else
    {
        continuity->edgeHoldActive = 0u;
        advanceSearch(continuity, tickMs, searchTimeoutMs, searchEnabled, 1u);
        output->searchActive = (uint8_t) (searchEnabled &&
            continuity->searchRunning && !continuity->searchTimedOut);
    }
    output->searchDirection = (continuity->searchDirection == 0) ? 1 :
        continuity->searchDirection;
}
