#include <assert.h>
#include <math.h>
#include <string.h>

#include "beaconTargetContinuity.h"

static void stepContinuityLegacy(beaconTargetContinuity *continuity,
    const beaconSourceObservationView *views, uint8_t viewCount,
    uint8_t currentOwner, uint32_t tickMs, uint16_t edgeHoldMs,
    uint16_t searchTimeoutMs, uint8_t searchEnabled,
    beaconControlCandidate *candidate, uint8_t *searchActive,
    int8_t *searchDirection)
{
    beaconTargetContinuityOutput output;
    (void) currentOwner;
    beaconTargetContinuityStep(continuity, views, viewCount, tickMs,
        edgeHoldMs, searchTimeoutMs, searchEnabled, 1u, 1u, &output);
    *candidate = output.candidate;
    *searchActive = output.searchActive;
    *searchDirection = output.searchDirection;
}

static beaconSourceProfile profile(void)
{
    beaconSourceProfile p;
    memset(&p, 0, sizeof(p));
    p.centerX = 94.0f;
    p.centerY = 60.0f;
    p.scale = 1.0f;
    p.errorFwdSign = 1;
    p.errorRightSign = 1;
    return p;
}

static beaconSourceProfile downwardProfile(float heading)
{
    beaconSourceProfile p = profile();
    p.geometryMode = BEACON_SOURCE_GEOMETRY_DOWNWARD_HEADING;
    p.bodyHeadingRad = heading;
    return p;
}

static void assertNear(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.001f);
}

static beaconConfirmedStruct track(uint16_t id, uint16_t x, uint16_t y)
{
    beaconConfirmedStruct t;
    memset(&t, 0, sizeof(t));
    t.trackId = id;
    t.centerX = x;
    t.centerY = y;
    t.predX = x;
    t.predY = y;
    t.size = 20u;
    t.fresh = 1u;
    return t;
}

int main(void)
{
    beaconTargetContinuity continuity;
    beaconSourceObservationView views[3];
    beaconConfirmedStruct c1[2];
    beaconConfirmedStruct c3[1];
    beaconConfirmedStruct c4[1];
    beaconControlCandidate out;
    uint8_t search;
    int8_t direction;
    memset(views, 0, sizeof(views));
    c1[0] = track(10u, 100u, 60u);
    c1[1] = track(11u, 120u, 60u);
    c3[0] = track(30u, 95u, 60u);
    c4[0] = track(40u, 96u, 60u);
    views[0].sourceId = 1u; views[0].fresh = 1u; views[0].tracks = c1;
    views[0].count = 2u; views[0].profile = profile();
    views[1].sourceId = 3u; views[1].fresh = 1u; views[1].tracks = c3;
    views[1].count = 1u; views[1].profile = profile();
    views[2].sourceId = 4u; views[2].fresh = 1u; views[2].tracks = c4;
    views[2].count = 1u; views[2].profile = profile();

    /* 待机显示使用独立continuity：完整锁定显示目标，但不得推进控制continuity。 */
    {
        beaconTargetContinuity displayContinuity;
        beaconTargetContinuity controlContinuity;
        beaconTargetContinuityOutput displayOutput;
        beaconTargetContinuityOutput controlOutput;
        beaconSourceObservationView displayViews[3];
        memcpy(displayViews, views, sizeof(displayViews));
        beaconTargetContinuityInit(&displayContinuity);
        beaconTargetContinuityInit(&controlContinuity);
        beaconTargetContinuityStep(&displayContinuity, displayViews, 3u, 98u,
            300u, 1000u, 1u, 1u, 1u, &displayOutput);
        beaconTargetContinuityStep(&controlContinuity, displayViews, 3u, 98u,
            300u, 1000u, 1u, 0u, 0u, &controlOutput);
        assert(displayOutput.candidate.valid &&
            displayOutput.candidate.sourceId == 3u &&
            displayOutput.candidate.trackId == 30u);
        assert(displayContinuity.last.valid &&
            displayContinuity.last.trackId == 30u);
        assert(!controlOutput.candidate.valid && !controlContinuity.last.valid);

        /* C1 track 10变成几何零误差后，精确身份仍锁住当前C3 track 30。 */
        displayViews[0].profile.centerX = 100.0f;
        displayViews[0].observationSeq = 2u;
        beaconTargetContinuityStep(&displayContinuity, displayViews, 3u, 99u,
            300u, 1000u, 1u, 1u, 1u, &displayOutput);
        assert(displayOutput.candidate.valid &&
            displayOutput.candidate.sourceId == 3u &&
            displayOutput.candidate.trackId == 30u);
    }
    beaconTargetContinuityInit(&continuity);
    stepContinuityLegacy(&continuity, views, 3u, 0u, 100u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 3u && out.trackId == 30u);

    c1[0].fresh = 0u; c1[1].fresh = 0u;
    stepContinuityLegacy(&continuity, views, 3u, 1u, 110u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 3u && out.trackId == 30u);
    assertNear(out.intentScale, 1.0f);
    views[0].fresh = views[1].fresh = views[2].fresh = 0u;
    stepContinuityLegacy(&continuity, views, 3u, 4u, 200u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.holding && !out.fresh && !search);
    stepContinuityLegacy(&continuity, views, 3u, 4u, 500u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(!out.valid && search);

    /* 当前C4身份仍有效时，侧向C1即使出现也不得抢占。 */
    beaconTargetContinuityInit(&continuity);
    views[0].fresh = 0u;
    views[1].fresh = 0u;
    views[2].fresh = 1u;
    c4[0] = track(40u, 100u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 4u, 590u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 4u);
    views[0].fresh = 1u;
    c1[0] = track(10u, 130u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 4u, 591u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 4u && out.trackId == 40u);

    /* 同源多个目标时，已锁trackId优先于更近的新目标和其它来源。 */
    beaconTargetContinuityInit(&continuity);
    c1[0] = track(10u, 130u, 60u);
    c1[1] = track(11u, 131u, 60u);
    c3[0] = track(30u, 95u, 60u);
    views[0].fresh = 1u;
    views[1].fresh = 0u;
    views[2].fresh = 0u;
    stepContinuityLegacy(&continuity, views, 3u, 1u, 600u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 1u && out.trackId == 10u);
    c1[0] = track(10u, 150u, 60u);
    c1[1] = track(11u, 95u, 60u);
    views[1].fresh = 1u;
    stepContinuityLegacy(&continuity, views, 3u, 1u, 601u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 1u && out.trackId == 10u);

    /* qualifiedCount统计全来源合格候选，冷启动也按统一几何评分。 */
    {
        beaconTargetContinuityOutput fullOutput;
        beaconTargetContinuityInit(&continuity);
        c1[0] = track(10u, 130u, 60u);
        c1[1] = track(11u, 140u, 60u);
        c3[0] = track(30u, 95u, 60u);
        c4[0] = track(40u, 96u, 60u);
        views[0].fresh = views[1].fresh = views[2].fresh = 1u;
        beaconTargetContinuityStep(&continuity, views, 3u,
            605u, 300u, 1000u, 1u, 1u, 1u, &fullOutput);
        assert(fullOutput.candidate.valid &&
            fullOutput.candidate.sourceId == 3u);
        assert(fullOutput.qualifiedCount == 4u);
    }

    /* 无C1冷启动按统一误差最近；完全同分先C3，当前来源平局保持优先。 */
    beaconTargetContinuityInit(&continuity);
    views[0].fresh = 0u;
    views[1].fresh = views[2].fresh = 1u;
    c3[0] = track(30u, 100u, 60u);
    c4[0] = track(40u, 100u, 60u);
    views[1].session = 9u;
    views[2].session = 1u;
    stepContinuityLegacy(&continuity, views, 3u, 0u, 700u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 3u);
    beaconTargetContinuityInit(&continuity);
    views[1].fresh = 0u;
    stepContinuityLegacy(&continuity, views, 3u, 4u, 710u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 4u);
    views[1].fresh = 1u;
    stepContinuityLegacy(&continuity, views, 3u, 4u, 711u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 4u);

    /* 当前身份消失后，同拍按预测位置跨来源交接且满比例输出。 */
    beaconTargetContinuityInit(&continuity);
    views[1].fresh = 1u;
    views[2].fresh = 0u;
    c3[0] = track(30u, 100u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 3u, 800u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.sourceId == 3u);
    c3[0].fresh = 0u;
    c4[0] = track(40u, 101u, 60u);
    views[2].fresh = 1u;
    stepContinuityLegacy(&continuity, views, 3u, 3u, 810u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.fresh && !out.holding && out.sourceId == 4u);
    assertNear(out.intentScale, 1.0f);

    /* 精确身份消失后全来源统一评分，不再无条件偏向原来源。 */
    beaconTargetContinuityInit(&continuity);
    views[1].fresh = 1u;
    views[2].fresh = 0u;
    c3[0] = track(30u, 100u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 3u, 820u, 300u, 1000u, 1u,
        &out, &search, &direction);
    c3[0] = track(31u, 140u, 60u);
    c4[0] = track(40u, 101u, 60u);
    views[2].fresh = 1u;
    stepContinuityLegacy(&continuity, views, 3u, 3u, 830u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.fresh && out.sourceId == 4u && out.trackId == 40u);
    assertNear(out.intentScale, 1.0f);

    /* 非法scale和超物理映射范围动态中心不得进入评分或控制。 */
    beaconTargetContinuityInit(&continuity);
    views[0].fresh = views[2].fresh = 0u;
    views[1].profile.scale = 0.0f;
    stepContinuityLegacy(&continuity, views, 3u, 0u, 900u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(!out.valid && search);
    views[1].profile = profile();
    views[1].profile.centerX = 376.0f;
    beaconTargetContinuityInit(&continuity);
    stepContinuityLegacy(&continuity, views, 3u, 0u, 910u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(!out.valid && search);
    stepContinuityLegacy(&continuity, views, 3u, 0u, 1910u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(!out.valid && !search && continuity.searchTimedOut);
    stepContinuityLegacy(&continuity, views, 3u, 0u, 1920u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(!out.valid && !search); /* 超时锁停，不能下一拍自动重启。 */
    views[1].profile = profile();
    c3[0] = track(30u, 140u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 0u, 1930u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && !search && !continuity.searchTimedOut);
    assertNear(out.intentScale, 1.0f);
    views[1].profile.centerX = 376.0f;
    beaconTargetContinuityInit(&continuity);
    stepContinuityLegacy(&continuity, views, 3u, 0u, 2000u, 0u, 1000u, 0u,
        &out, &search, &direction);
    assert(!out.valid && !search && !continuity.searchTimedOut);

    /* raw-fresh但trackId非法的C1不是合格候选，不能屏蔽当前C3。 */
    beaconTargetContinuityInit(&continuity);
    views[0].fresh = views[1].fresh = 1u;
    views[2].fresh = 0u;
    views[0].profile = views[1].profile = profile();
    c1[0] = track(0u, 94u, 60u);
    c1[1].fresh = 0u;
    c3[0] = track(30u, 110u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 1u, 2100u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 3u && out.trackId == 30u);

    /* 当前C1控制时，NaN profile的C1也不能屏蔽合法C4。 */
    beaconTargetContinuityInit(&continuity);
    views[1].fresh = 0u;
    views[2].fresh = 1u;
    views[0].profile = profile();
    views[0].profile.mountYawRad = NAN;
    c1[0] = track(10u, 94u, 60u);
    c4[0] = track(40u, 96u, 60u);
    views[2].profile = profile();
    stepContinuityLegacy(&continuity, views, 3u, 1u, 2110u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 4u && out.trackId == 40u);

    /* 冷启动时越界profile的C1不获优先，C3/C4仍按统一误差选最近者。 */
    beaconTargetContinuityInit(&continuity);
    views[0].profile = profile();
    views[0].profile.centerX = 376.0f;
    views[1].fresh = views[2].fresh = 1u;
    views[1].profile = views[2].profile = profile();
    c3[0] = track(30u, 104u, 60u);
    c4[0] = track(40u, 95u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 0u, 2120u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 4u && out.trackId == 40u);

    /* 无合格C1且完全同分时，保持当前来源仍优先。 */
    beaconTargetContinuityInit(&continuity);
    views[0].fresh = views[1].fresh = 0u;
    c3[0] = track(30u, 100u, 60u);
    c4[0] = track(40u, 100u, 60u);
    stepContinuityLegacy(&continuity, views, 3u, 4u, 2130u, 300u, 1000u, 1u,
        &out, &search, &direction);
    views[1].fresh = 1u;
    stepContinuityLegacy(&continuity, views, 3u, 4u, 2131u, 300u, 1000u, 1u,
        &out, &search, &direction);
    assert(out.valid && out.sourceId == 4u && out.trackId == 40u);

    /* Core1下视使用逆heading旋转；画外动态中心在物理映射范围内仍合法。 */
    {
        static const float headings[] = {
            0.0f, 0.78539816f, -0.78539816f, 1.57079633f,
            -1.57079633f, 3.14159265f, -3.14159265f
        };
        uint8_t h;
        beaconSourceObservationView downView;
        beaconConfirmedStruct downTrack = track(50u, 104u, 70u);
        memset(&downView, 0, sizeof(downView));
        downView.sourceId = 1u;
        downView.fresh = 1u;
        downView.tracks = &downTrack;
        downView.count = 1u;
        downView.session = 3u;
        for (h = 0u; h < (uint8_t) (sizeof(headings) / sizeof(headings[0])); h++)
        {
            float c = cosf(headings[h]);
            float s = sinf(headings[h]);
            downView.profile = downwardProfile(headings[h]);
            beaconTargetContinuityInit(&continuity);
            stepContinuityLegacy(&continuity, &downView, 1u, 1u,
                2200u + h, 300u, 1000u, 1u, &out, &search, &direction);
            assert(out.valid && out.sourceId == 1u);
            assertNear(out.errFwd, c * 10.0f + s * 10.0f);
            assertNear(out.errRight, -s * 10.0f + c * 10.0f);
        }
        downView.profile = downwardProfile(0.0f);
        downView.profile.centerX = -188.0f;
        downView.profile.centerY = 239.0f;
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2300u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid);
        downView.profile.centerX = -188.01f;
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2310u, 0u, 1000u, 0u, &out, &search, &direction);
        assert(!out.valid);
    }

    /* EdgeHold固定末次预测点，按当前heading重算并线性衰减。 */
    {
        beaconSourceObservationView downView;
        beaconConfirmedStruct downTrack = track(60u, 104u, 60u);
        memset(&downView, 0, sizeof(downView));
        downTrack.predX = 114u;
        downView.sourceId = 1u;
        downView.fresh = 1u;
        downView.tracks = &downTrack;
        downView.count = 1u;
        downView.session = 4u;
        downView.observationSeq = 1u;
        downView.profile = downwardProfile(0.0f);
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2400u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.fresh);
        downView.fresh = 0u;
        downView.profile.bodyHeadingRad = 1.57079633f;
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2550u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.holding);
        assertNear(out.errFwd, 0.0f);
        assertNear(out.errRight, -20.0f);
        assertNear(out.intentScale, 0.5f);
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2700u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.holding);
        assertNear(out.intentScale, 0.0f);
        downView.profile.bodyHeadingRad = NAN;
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2710u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(!out.valid && search);
    }

    /* EdgeHold后恢复fresh候选同拍满比例接管。 */
    {
        beaconSourceObservationView downView;
        beaconConfirmedStruct downTrack = track(61u, 104u, 60u);
        memset(&downView, 0, sizeof(downView));
        downTrack.predX = 114u;
        downView.sourceId = 1u;
        downView.fresh = 1u;
        downView.tracks = &downTrack;
        downView.count = 1u;
        downView.session = 5u;
        downView.observationSeq = 1u;
        downView.profile = downwardProfile(0.0f);
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2800u, 300u, 1000u, 1u, &out, &search, &direction);
        downView.fresh = 0u;
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2950u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 0.5f);
        downView.fresh = 1u;
        downView.observationSeq = 2u;
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2960u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.fresh && !out.holding);
        assertNear(out.intentScale, 1.0f);
        downTrack.trackId = 62u;
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            2970u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.trackId == 62u);
        assertNear(out.intentScale, 1.0f);
    }

    /* EdgeHold期间其它来源出现时同拍满比例接管。 */
    {
        beaconSourceObservationView ownerViews[2];
        beaconConfirmedStruct ownerTracks[2];
        memset(ownerViews, 0, sizeof(ownerViews));
        ownerTracks[0] = track(63u, 104u, 60u);
        ownerTracks[1] = track(64u, 104u, 60u);
        ownerViews[0].sourceId = 3u;
        ownerViews[0].fresh = 1u;
        ownerViews[0].tracks = &ownerTracks[0];
        ownerViews[0].count = 1u;
        ownerViews[0].session = 10u;
        ownerViews[0].observationSeq = 1u;
        ownerViews[0].profile = profile();
        ownerViews[1].sourceId = 4u;
        ownerViews[1].tracks = &ownerTracks[1];
        ownerViews[1].count = 1u;
        ownerViews[1].session = 20u;
        ownerViews[1].observationSeq = 100u;
        ownerViews[1].profile = profile();
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, ownerViews, 2u, 3u,
            4000u, 300u, 1000u, 1u, &out, &search, &direction);
        ownerViews[0].fresh = 0u;
        stepContinuityLegacy(&continuity, ownerViews, 2u, 3u,
            4150u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.holding);
        assertNear(out.intentScale, 0.5f);

        ownerViews[1].fresh = 1u;
        stepContinuityLegacy(&continuity, ownerViews, 2u, 3u,
            4160u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.fresh && !out.holding && out.sourceId == 4u);
        assertNear(out.intentScale, 1.0f);
        ownerViews[1].observationSeq = 101u;
        stepContinuityLegacy(&continuity, ownerViews, 2u, 4u,
            4310u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        ownerTracks[1].trackId = 65u;
        stepContinuityLegacy(&continuity, ownerViews, 2u, 4u,
            4311u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.fresh && out.sourceId == 4u &&
            out.trackId == 65u);
        assertNear(out.intentScale, 1.0f);
        ownerViews[1].observationSeq = 102u;
        stepContinuityLegacy(&continuity, ownerViews, 2u, 4u,
            4320u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        ownerViews[1].observationSeq = 103u;
        stepContinuityLegacy(&continuity, ownerViews, 2u, 4u,
            4330u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
    }

    /* EdgeHold后session变化也同拍满比例接管。 */
    {
        beaconSourceObservationView sessionView;
        beaconConfirmedStruct sessionTrack = track(66u, 104u, 60u);
        memset(&sessionView, 0, sizeof(sessionView));
        sessionView.sourceId = 3u;
        sessionView.fresh = 1u;
        sessionView.tracks = &sessionTrack;
        sessionView.count = 1u;
        sessionView.session = 30u;
        sessionView.observationSeq = 1u;
        sessionView.profile = profile();
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, &sessionView, 1u, 3u,
            5000u, 300u, 1000u, 1u, &out, &search, &direction);
        sessionView.fresh = 0u;
        stepContinuityLegacy(&continuity, &sessionView, 1u, 3u,
            5150u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 0.5f);
        sessionView.fresh = 1u;
        sessionView.session = 31u;
        sessionView.observationSeq = 50u;
        stepContinuityLegacy(&continuity, &sessionView, 1u, 3u,
            5160u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        sessionView.session = 32u;
        sessionView.observationSeq = 80u;
        stepContinuityLegacy(&continuity, &sessionView, 1u, 3u,
            5170u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        sessionView.observationSeq = 81u;
        stepContinuityLegacy(&continuity, &sessionView, 1u, 3u,
            5180u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        sessionView.observationSeq = 82u;
        stepContinuityLegacy(&continuity, &sessionView, 1u, 3u,
            5190u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        sessionView.observationSeq = 83u;
        stepContinuityLegacy(&continuity, &sessionView, 1u, 3u,
            5200u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
    }

    /* 删除恢复拍后，observationSeq回绕不影响fresh候选满比例输出。 */
    {
        beaconSourceObservationView wrapView;
        beaconConfirmedStruct wrapTrack = track(67u, 104u, 60u);
        memset(&wrapView, 0, sizeof(wrapView));
        wrapView.sourceId = 3u;
        wrapView.fresh = 1u;
        wrapView.tracks = &wrapTrack;
        wrapView.count = 1u;
        wrapView.session = 40u;
        wrapView.observationSeq = 0xfffffffdu;
        wrapView.profile = profile();
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, &wrapView, 1u, 3u,
            6000u, 300u, 1000u, 1u, &out, &search, &direction);
        wrapView.fresh = 0u;
        stepContinuityLegacy(&continuity, &wrapView, 1u, 3u,
            6150u, 300u, 1000u, 1u, &out, &search, &direction);
        wrapView.fresh = 1u;
        wrapView.observationSeq = 0xfffffffeu;
        stepContinuityLegacy(&continuity, &wrapView, 1u, 3u,
            6160u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        wrapView.observationSeq = 0xffffffffu;
        stepContinuityLegacy(&continuity, &wrapView, 1u, 3u,
            6170u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
        wrapView.observationSeq = 0u;
        stepContinuityLegacy(&continuity, &wrapView, 1u, 3u,
            6180u, 300u, 1000u, 1u, &out, &search, &direction);
        assertNear(out.intentScale, 1.0f);
    }

    /* 上一目标预测点必须按本拍动态heading重新投影，不能拿旧车体系误差评分。 */
    {
        beaconSourceObservationView downView;
        beaconConfirmedStruct moving[2];
        memset(&downView, 0, sizeof(downView));
        moving[0] = track(70u, 104u, 60u);
        moving[0].predX = 114u;
        moving[1] = track(71u, 94u, 80u);
        moving[1].fresh = 0u;
        downView.sourceId = 1u;
        downView.fresh = 1u;
        downView.tracks = moving;
        downView.count = 2u;
        downView.session = 6u;
        downView.profile = downwardProfile(0.0f);
        beaconTargetContinuityInit(&continuity);
        stepContinuityLegacy(&continuity, &downView, 1u, 0u,
            3100u, 300u, 1000u, 1u, &out, &search, &direction);
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            3110u, 300u, 1000u, 1u, &out, &search, &direction);
        downView.profile.bodyHeadingRad = 1.57079633f;
        moving[0].centerX = moving[0].predX = 114u;
        moving[1].fresh = 1u;
        stepContinuityLegacy(&continuity, &downView, 1u, 1u,
            3120u, 300u, 1000u, 1u, &out, &search, &direction);
        assert(out.valid && out.trackId == 70u);
        assertNear(out.errFwd, 0.0f);
        assertNear(out.errRight, -20.0f);
    }

    /* 运动资格暂停期间不换owner，也不消耗EdgeHold或SEARCH墙钟时间。 */
    {
        beaconTargetContinuityOutput paused;
        beaconSourceObservationView ownerViews[2];
        beaconConfirmedStruct ownerC1 = track(80u, 94u, 60u);
        beaconConfirmedStruct ownerC3 = track(81u, 95u, 60u);
        memset(ownerViews, 0, sizeof(ownerViews));
        ownerViews[0].sourceId = 1u;
        ownerViews[0].fresh = 1u;
        ownerViews[0].tracks = &ownerC1;
        ownerViews[0].count = 1u;
        ownerViews[0].session = 7u;
        ownerViews[0].profile = downwardProfile(0.0f);
        ownerViews[1].sourceId = 3u;
        ownerViews[1].fresh = 1u;
        ownerViews[1].tracks = &ownerC3;
        ownerViews[1].count = 1u;
        ownerViews[1].session = 8u;
        ownerViews[1].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, ownerViews, 2u,
            3200u, 300u, 1000u, 1u, 1u, 1u, &paused);
        assert(paused.candidate.valid && paused.candidate.sourceId == 1u);
        ownerViews[0].fresh = 0u;
        beaconTargetContinuityStep(&continuity, ownerViews, 2u,
            4200u, 300u, 1000u, 1u, 0u, 0u, &paused);
        assert(!paused.candidate.valid && continuity.last.sourceId == 1u);
        assert(!paused.searchActive);
        ownerViews[0].fresh = 1u;
        beaconTargetContinuityStep(&continuity, ownerViews, 2u,
            4300u, 300u, 1000u, 1u, 1u, 1u, &paused);
        assert(paused.candidate.valid && paused.candidate.sourceId == 1u);

        ownerViews[0].fresh = ownerViews[1].fresh = 0u;
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, ownerViews, 2u,
            5000u, 300u, 1000u, 1u, 1u, 1u, &paused);
        assert(paused.searchActive && !continuity.searchTimedOut);
        beaconTargetContinuityStep(&continuity, ownerViews, 2u,
            10000u, 300u, 1000u, 1u, 0u, 0u, &paused);
        assert(paused.searchActive && !continuity.searchTimedOut);
        beaconTargetContinuityStep(&continuity, ownerViews, 2u,
            10999u, 300u, 1000u, 1u, 1u, 1u, &paused);
        assert(paused.searchActive && !continuity.searchTimedOut);
        beaconTargetContinuityStep(&continuity, ownerViews, 2u,
            11000u, 300u, 1000u, 1u, 1u, 1u, &paused);
        assert(!paused.searchActive && continuity.searchTimedOut);
    }

    /* heading失效冻结目标选择，但EdgeHold仍按可输出墙钟到期并进入SEARCH。 */
    {
        beaconTargetContinuityOutput headingLost;
        beaconSourceObservationView ownerView;
        beaconConfirmedStruct owner = track(90u, 104u, 60u);
        memset(&ownerView, 0, sizeof(ownerView));
        ownerView.sourceId = 1u;
        ownerView.fresh = 1u;
        ownerView.tracks = &owner;
        ownerView.count = 1u;
        ownerView.session = 9u;
        ownerView.observationSeq = 1u;
        ownerView.profile = downwardProfile(0.0f);
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            12000u, 300u, 1000u, 1u, 1u, 1u, &headingLost);
        assert(headingLost.candidate.valid && continuity.last.valid);
        ownerView.fresh = 0u;
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            12100u, 300u, 1000u, 1u, 1u, 1u, &headingLost);
        assert(headingLost.candidate.valid && continuity.edgeHoldActive);
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            12300u, 300u, 1000u, 1u, 0u, 1u, &headingLost);
        assert(!headingLost.candidate.valid && !headingLost.searchActive);
        assert(continuity.last.valid && continuity.last.sourceId == 1u);
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            12301u, 300u, 1000u, 1u, 0u, 1u, &headingLost);
        assert(!headingLost.candidate.valid && headingLost.searchActive);
        assert(continuity.last.valid && continuity.last.sourceId == 1u);
        assert(!continuity.edgeHoldActive);

        /* EdgeHold已到期进入SEARCH，恢复fresh必须立即满比例。 */
        ownerView.fresh = 1u;
        ownerView.observationSeq = 2u;
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            12302u, 300u, 1000u, 1u, 1u, 1u, &headingLost);
        assert(headingLost.candidate.valid && !headingLost.searchActive);
        assertNear(headingLost.candidate.intentScale, 1.0f);
    }

    /* heading失效且无owner时，SEARCH立即按可输出墙钟计时。 */
    {
        static const struct
        {
            uint32_t tickMs;
            uint8_t targetAdvanceAllowed;
            uint8_t searchAdvanceAllowed;
            uint8_t expectSearchActive;
            uint8_t expectTimedOut;
        } steps[] = {
            { 14000u, 0u, 1u, 1u, 0u },
            { 14999u, 0u, 1u, 1u, 0u },
            { 15000u, 0u, 1u, 0u, 1u }
        };
        beaconTargetContinuityOutput headingLost;
        beaconSourceObservationView emptyView;
        uint8_t i;
        memset(&emptyView, 0, sizeof(emptyView));
        emptyView.sourceId = 1u;
        emptyView.profile = downwardProfile(0.0f);
        beaconTargetContinuityInit(&continuity);
        for (i = 0u; i < (uint8_t) (sizeof(steps) / sizeof(steps[0])); i++)
        {
            beaconTargetContinuityStep(&continuity, &emptyView, 1u,
                steps[i].tickMs, 300u, 1000u, 1u,
                steps[i].targetAdvanceAllowed, steps[i].searchAdvanceAllowed,
                &headingLost);
            assert(headingLost.searchActive == steps[i].expectSearchActive);
            assert(continuity.searchTimedOut == steps[i].expectTimedOut);
            assert(continuity.last.valid == 0u);
        }
    }


    /* 边界拒绝先于EdgeHold消费；冻结目标推进时也必须立即撤销旧owner。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView ownerView;
        beaconConfirmedStruct ownerTrack;
        memset(&ownerView, 0, sizeof(ownerView));
        ownerTrack = track(77u, 100u, 60u);
        ownerView.sourceId = 3u;
        ownerView.session = 300u;
        ownerView.observationSeq = 10u;
        ownerView.fresh = 1u;
        ownerView.tracks = &ownerTrack;
        ownerView.count = 1u;
        ownerView.profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            16000u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.valid && continuity.last.valid);

        memset(&ownerTrack, 0, sizeof(ownerTrack));
        ownerTrack.trackId = 77u;
        ownerTrack.flags = BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
        ownerView.observationSeq = 11u;
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            16001u, 300u, 1000u, 1u, 0u, 0u, &result);
        assert(!result.candidate.valid && !continuity.last.valid);
        assert(!continuity.edgeHoldActive);
    }

    /* 当前owner拒绝与其它来源fresh同拍到达时直接接管，不插零拍。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView takeoverViews[2];
        beaconConfirmedStruct rejected;
        beaconConfirmedStruct replacement;
        memset(takeoverViews, 0, sizeof(takeoverViews));
        replacement = track(80u, 100u, 60u);
        takeoverViews[0].sourceId = 3u;
        takeoverViews[0].session = 301u;
        takeoverViews[0].observationSeq = 20u;
        takeoverViews[0].fresh = 1u;
        takeoverViews[0].tracks = &replacement;
        takeoverViews[0].count = 1u;
        takeoverViews[0].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, takeoverViews, 1u,
            17000u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.valid && result.candidate.sourceId ==
            3u);

        memset(&rejected, 0, sizeof(rejected));
        rejected.trackId = 80u;
        rejected.flags = BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
        replacement = track(90u, 99u, 60u);
        takeoverViews[0].observationSeq = 21u;
        takeoverViews[0].tracks = &rejected;
        takeoverViews[1].sourceId = 4u;
        takeoverViews[1].session = 401u;
        takeoverViews[1].observationSeq = 31u;
        takeoverViews[1].fresh = 1u;
        takeoverViews[1].tracks = &replacement;
        takeoverViews[1].count = 1u;
        takeoverViews[1].profile = profile();
        beaconTargetContinuityStep(&continuity, takeoverViews, 2u,
            17001u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.valid && result.candidate.sourceId ==
            4u);
        assertNear(result.candidate.intentScale, 1.0f);
    }

    /* 重复序号的拒绝不能撤销当前owner。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView ownerView;
        beaconConfirmedStruct ownerTrack;
        memset(&ownerView, 0, sizeof(ownerView));
        ownerTrack = track(99u, 100u, 60u);
        ownerView.sourceId = 4u;
        ownerView.session = 402u;
        ownerView.observationSeq = 50u;
        ownerView.fresh = 1u;
        ownerView.tracks = &ownerTrack;
        ownerView.count = 1u;
        ownerView.profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            18000u, 300u, 1000u, 1u, 1u, 1u, &result);
        memset(&ownerTrack, 0, sizeof(ownerTrack));
        ownerTrack.trackId = 99u;
        ownerTrack.flags = BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            18001u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.valid && result.candidate.holding);
        assert(continuity.last.valid && continuity.last.trackId == 99u);
    }

    /* EdgeHold期间即使候选fresh/heading门关闭，前进的匹配拒绝也必须撤权。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView ownerView;
        beaconConfirmedStruct ownerTrack;
        memset(&ownerView, 0, sizeof(ownerView));
        ownerTrack = track(110u, 100u, 60u);
        ownerView.sourceId = 1u;
        ownerView.session = 500u;
        ownerView.observationSeq = 60u;
        ownerView.fresh = 1u;
        ownerView.tracks = &ownerTrack;
        ownerView.count = 1u;
        ownerView.profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            19000u, 300u, 1000u, 1u, 1u, 1u, &result);
        ownerView.fresh = 0u;
        ownerView.observationSeq = 61u;
        ownerTrack.fresh = 0u;
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            19001u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.valid && result.candidate.holding);
        memset(&ownerTrack, 0, sizeof(ownerTrack));
        ownerTrack.trackId = 110u;
        ownerTrack.flags = BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
        ownerView.observationSeq = 62u;
        beaconTargetContinuityStep(&continuity, &ownerView, 1u,
            19002u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(!result.candidate.valid && !continuity.last.valid);
        assert(!continuity.edgeHoldActive);
    }

    /* 错track、旧session和倒退snapshot均不得误撤当前owner。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView mismatchViews[2];
        beaconConfirmedStruct ownerTrack;
        beaconConfirmedStruct rejection;
        memset(mismatchViews, 0, sizeof(mismatchViews));
        ownerTrack = track(120u, 100u, 60u);
        mismatchViews[0].sourceId = 3u;
        mismatchViews[0].session = 600u;
        mismatchViews[0].observationSeq = 70u;
        mismatchViews[0].fresh = 1u;
        mismatchViews[0].tracks = &ownerTrack;
        mismatchViews[0].count = 1u;
        mismatchViews[0].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, mismatchViews, 1u,
            20000u, 300u, 1000u, 1u, 1u, 1u, &result);
        memset(&rejection, 0, sizeof(rejection));
        rejection.trackId = 121u;
        rejection.flags = BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
        mismatchViews[0].fresh = 0u;
        mismatchViews[0].observationSeq = 71u;
        mismatchViews[0].tracks = &rejection;
        beaconTargetContinuityStep(&continuity, mismatchViews, 1u,
            20001u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(continuity.last.valid && continuity.last.trackId == 120u);

        rejection.trackId = 120u;
        mismatchViews[0].observationSeq = 69u;
        beaconTargetContinuityStep(&continuity, mismatchViews, 1u,
            20002u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(continuity.last.valid && continuity.last.trackId == 120u);

        mismatchViews[0].observationSeq = 72u;
        mismatchViews[0].tracks = &ownerTrack;
        ownerTrack.fresh = 0u;
        mismatchViews[1] = mismatchViews[0];
        mismatchViews[1].session = 599u;
        mismatchViews[1].tracks = &rejection;
        beaconTargetContinuityStep(&continuity, mismatchViews, 2u,
            20003u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(continuity.last.valid && continuity.last.trackId == 120u);
    }
    /* C4切到C1时选择画面最上方合格目标，不改变来源切换判定。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView switchViews[2];
        beaconConfirmedStruct c1Targets[2];
        beaconConfirmedStruct c4Target;
        memset(switchViews, 0, sizeof(switchViews));
        c4Target = track(300u, 100u, 60u);
        switchViews[0].sourceId = 4u;
        switchViews[0].session = 800u;
        switchViews[0].observationSeq = 1u;
        switchViews[0].fresh = 1u;
        switchViews[0].tracks = &c4Target;
        switchViews[0].count = 1u;
        switchViews[0].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, switchViews, 1u,
            30000u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.trackId == 300u);

        c1Targets[0] = track(301u, 130u, 20u);
        c1Targets[1] = track(302u, 100u, 59u);
        switchViews[0].fresh = 0u;
        switchViews[1].sourceId = 1u;
        switchViews[1].session = 801u;
        switchViews[1].observationSeq = 1u;
        switchViews[1].fresh = 1u;
        switchViews[1].tracks = c1Targets;
        switchViews[1].count = 2u;
        switchViews[1].profile = profile();
        beaconTargetContinuityStep(&continuity, switchViews, 2u,
            30010u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.sourceId == 1u &&
            result.candidate.trackId == 301u);
    }

    /* C3切到C1时选择画面最下方合格目标。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView switchViews[2];
        beaconConfirmedStruct c1Targets[2];
        beaconConfirmedStruct c3Target;
        memset(switchViews, 0, sizeof(switchViews));
        c3Target = track(310u, 100u, 60u);
        switchViews[0].sourceId = 3u;
        switchViews[0].session = 810u;
        switchViews[0].observationSeq = 1u;
        switchViews[0].fresh = 1u;
        switchViews[0].tracks = &c3Target;
        switchViews[0].count = 1u;
        switchViews[0].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, switchViews, 1u,
            31000u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.trackId == 310u);

        c1Targets[0] = track(311u, 100u, 61u);
        c1Targets[1] = track(312u, 130u, 100u);
        switchViews[0].fresh = 0u;
        switchViews[1].sourceId = 1u;
        switchViews[1].session = 811u;
        switchViews[1].observationSeq = 1u;
        switchViews[1].fresh = 1u;
        switchViews[1].tracks = c1Targets;
        switchViews[1].count = 2u;
        switchViews[1].profile = profile();
        beaconTargetContinuityStep(&continuity, switchViews, 2u,
            31010u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.sourceId == 1u &&
            result.candidate.trackId == 312u);
    }

    /* 若全池仍选择旧观察来源的新目标，不强制切到C1。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView switchViews[2];
        beaconConfirmedStruct c1Target;
        beaconConfirmedStruct c4Target;
        memset(switchViews, 0, sizeof(switchViews));
        c4Target = track(320u, 100u, 60u);
        switchViews[0].sourceId = 4u;
        switchViews[0].session = 820u;
        switchViews[0].observationSeq = 1u;
        switchViews[0].fresh = 1u;
        switchViews[0].tracks = &c4Target;
        switchViews[0].count = 1u;
        switchViews[0].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, switchViews, 1u,
            32000u, 300u, 1000u, 1u, 1u, 1u, &result);

        c4Target = track(321u, 101u, 60u);
        c1Target = track(322u, 150u, 20u);
        switchViews[0].observationSeq = 2u;
        switchViews[1].sourceId = 1u;
        switchViews[1].session = 821u;
        switchViews[1].observationSeq = 1u;
        switchViews[1].fresh = 1u;
        switchViews[1].tracks = &c1Target;
        switchViews[1].count = 1u;
        switchViews[1].profile = profile();
        beaconTargetContinuityStep(&continuity, switchViews, 2u,
            32010u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.sourceId == 4u &&
            result.candidate.trackId == 321u);
    }

    /* C4边界拒绝同拍切到C1时仍保留前视来源语义。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView switchViews[2];
        beaconConfirmedStruct c1Targets[2];
        beaconConfirmedStruct c4Target;
        memset(switchViews, 0, sizeof(switchViews));
        c4Target = track(330u, 100u, 60u);
        switchViews[0].sourceId = 4u;
        switchViews[0].session = 830u;
        switchViews[0].observationSeq = 1u;
        switchViews[0].fresh = 1u;
        switchViews[0].tracks = &c4Target;
        switchViews[0].count = 1u;
        switchViews[0].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, switchViews, 1u,
            33000u, 300u, 1000u, 1u, 1u, 1u, &result);

        memset(&c4Target, 0, sizeof(c4Target));
        c4Target.trackId = 330u;
        c4Target.flags = BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
        c1Targets[0] = track(331u, 130u, 20u);
        c1Targets[1] = track(332u, 100u, 59u);
        switchViews[0].observationSeq = 2u;
        switchViews[1].sourceId = 1u;
        switchViews[1].session = 831u;
        switchViews[1].observationSeq = 1u;
        switchViews[1].fresh = 1u;
        switchViews[1].tracks = c1Targets;
        switchViews[1].count = 2u;
        switchViews[1].profile = profile();
        beaconTargetContinuityStep(&continuity, switchViews, 2u,
            33010u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.sourceId == 1u &&
            result.candidate.trackId == 331u);
    }

    /* C4边界拒绝发生在冻结拍时，解冻后仍选择C1最上方目标。 */
    {
        beaconTargetContinuityOutput result;
        beaconSourceObservationView switchViews[2];
        beaconConfirmedStruct c1Targets[2];
        beaconConfirmedStruct c4Target;
        memset(switchViews, 0, sizeof(switchViews));
        c4Target = track(340u, 100u, 60u);
        switchViews[0].sourceId = 4u;
        switchViews[0].session = 840u;
        switchViews[0].observationSeq = 1u;
        switchViews[0].fresh = 1u;
        switchViews[0].tracks = &c4Target;
        switchViews[0].count = 1u;
        switchViews[0].profile = profile();
        beaconTargetContinuityInit(&continuity);
        beaconTargetContinuityStep(&continuity, switchViews, 1u,
            34000u, 300u, 1000u, 1u, 1u, 1u, &result);

        memset(&c4Target, 0, sizeof(c4Target));
        c4Target.trackId = 340u;
        c4Target.flags = BEACON_CONFIRMED_FLAG_BORDER_REJECTED;
        switchViews[0].observationSeq = 2u;
        beaconTargetContinuityStep(&continuity, switchViews, 1u,
            34010u, 300u, 1000u, 1u, 0u, 0u, &result);
        assert(!result.candidate.valid && !continuity.last.valid &&
            continuity.rejectedOwnerSource == 4u);

        c1Targets[0] = track(341u, 130u, 20u);
        c1Targets[1] = track(342u, 100u, 59u);
        switchViews[1].sourceId = 1u;
        switchViews[1].session = 841u;
        switchViews[1].observationSeq = 1u;
        switchViews[1].fresh = 1u;
        switchViews[1].tracks = c1Targets;
        switchViews[1].count = 2u;
        switchViews[1].profile = profile();
        beaconTargetContinuityStep(&continuity, switchViews, 2u,
            34020u, 300u, 1000u, 1u, 1u, 1u, &result);
        assert(result.candidate.sourceId == 1u &&
            result.candidate.trackId == 341u &&
            continuity.rejectedOwnerSource == 0u);
    }

    return 0;
}
