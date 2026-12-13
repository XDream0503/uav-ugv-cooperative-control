#include <assert.h>
#include <string.h>

#include "core0PoseSupervisor.h"
#include "core1KvmRouter.h"
#include "coreDataTransfer.h"
#include "uartLinkProto.h"

static core1SystemFactsSnapshot g_facts;
static core0PoseToVisionStruct g_pose;
static uint8_t g_poseReadable;

void core1KvmRouterGetSystemFacts(core1SystemFactsSnapshot *out) { *out = g_facts; }
uint8_t coreDataTryReadCore0Pose(core0PoseToVisionStruct *out)
{
    if (g_poseReadable == 0u) return 0u;
    *out = g_pose;
    return 1u;
}

static void resetHarness(void)
{
    memset(&g_facts, 0, sizeof(g_facts));
    memset(&g_pose, 0, sizeof(g_pose));
    g_poseReadable = 0u;
    core0PoseSupervisorInit();
}

static void setFacts(uint8_t ready, uint8_t linkUp,
    uint8_t statusValid, uint8_t launched)
{
    memset(&g_facts, 0, sizeof(g_facts));
    g_facts.ready = ready;
    g_facts.linkUp = linkUp;
    g_facts.core0StatusValid = statusValid;
    g_facts.core0StatusFlags = launched ? UART_LINK_C0_FLAG_LAUNCHED : 0u;
}

static void setPose(uint32_t seq, uint8_t epoch, uint8_t flags,
    uint16_t xQ8, uint16_t yQ8, float heading, uint8_t confidenceQ8)
{
    g_poseReadable = 1u;
    g_pose.magic = CORE1_C0POSE_READY_MAGIC;
    g_pose.seq32 = seq;
    g_pose.poseEpoch = epoch;
    g_pose.flags = flags;
    g_pose.confidenceQ8 = confidenceQ8;
    g_pose.xQ8 = xQ8;
    g_pose.yQ8 = yQ8;
    g_pose.orientationRad = heading;
}

static void step(uint32_t tick, core0PoseSupervisorSnapshot *out)
{
    core0PoseSupervisorStep(tick, 3000u, 0.5f, 1, 0.0f, out);
}

static uint8_t positionFlags(void)
{
    return UART_LINK_POSE_FLAG_TRACK_LOCKED |
        UART_LINK_POSE_FLAG_POSITION_NUMERIC_VALID |
        UART_LINK_POSE_FLAG_POSITION_FRESH;
}

static void testFirstPoseWaitsIndefinitely(void)
{
    core0PoseSupervisorSnapshot out;
    resetHarness();
    setFacts(1u, 1u, 1u, 1u);
    step(100u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    step(6099u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST);
    step(600000u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);

    /* 长时间等待后仍须由两条当前架次的新序列完成栅栏和资格确认。 */
    setPose(10u, 1u, positionFlags(),
        80u * 256u, 60u * 256u, 0.0f, 0u);
    step(600001u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    setPose(11u, 1u, positionFlags(),
        81u * 256u, 61u * 256u, 0.0f, 0u);
    step(600002u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);
}

static void testLaunchedFirstPoseOnlyBuildsFence(void)
{
    core0PoseSupervisorSnapshot out;

    resetHarness();
    setFacts(1u, 1u, 1u, 1u);
    step(0u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);

    /* 边沿时没有可读pose：之后首份即使有效也只能建立身份栅栏。 */
    setPose(10u, 1u, positionFlags(),
        80u * 256u, 60u * 256u, 0.0f, 0u);
    step(1u, &out);
    assert(out.positionValid && out.x == 80.0f);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    step(2u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);

    setPose(11u, 1u, positionFlags(),
        81u * 256u, 61u * 256u, 0.0f, 0u);
    step(3u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);
}

static void testEpisodeFenceAndIndependentAxes(void)
{
    core0PoseSupervisorSnapshot out;
    const uint8_t bothFlags = positionFlags() |
        UART_LINK_POSE_FLAG_HEADING_FRESH;

    resetHarness();
    setFacts(1u, 1u, 1u, 0u);
    setPose(1u, 1u, bothFlags, 80u * 256u, 60u * 256u, 0.2f, 255u);
    step(0u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);
    assert(out.positionValid && out.headingValid);

    /* 旧地面pose可继续显示，但LAUNCHED边沿同拍不能解锁控制。 */
    setFacts(1u, 1u, 1u, 1u);
    step(100u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    assert(out.positionValid && out.headingValid);
    g_pose.xQ8 = 81u * 256u;
    step(101u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && out.x == 80.0f);

    /* 新heading不能替代本episode的新位置资格。 */
    setPose(2u, 1u, UART_LINK_POSE_FLAG_HEADING_FRESH,
        0u, 0u, 0.5f, 255u);
    step(102u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    assert(out.positionValid && out.positionHolding);
    assert(out.headingValid && !out.headingHolding && out.headingRad == 0.5f);

    /* 下一条新有效位置解锁；本帧无heading时旧heading独立保持。 */
    setPose(3u, 1u, positionFlags(), 82u * 256u, 61u * 256u, 0.0f, 0u);
    step(103u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);
    assert(out.x == 82.0f && out.y == 61.0f);
    assert(out.headingValid && out.headingHolding && out.headingRad == 0.5f);

    /* 超范围位置不刷新位置，但有效heading仍独立刷新。 */
    setPose(4u, 1u, bothFlags, 188u * 256u, 61u * 256u, -0.4f, 255u);
    step(104u, &out);
    assert(out.stage == CORE0_POSE_STAGE_HOLD && out.motionPermitted);
    assert(out.x == 82.0f && out.positionHolding);
    assert(out.headingValid && !out.headingHolding && out.headingRad == -0.4f);

    /* 第二架次必须重新过新序列门。 */
    setFacts(1u, 1u, 1u, 0u);
    step(200u, &out);
    setFacts(1u, 1u, 1u, 1u);
    step(300u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && out.positionValid);
    setPose(5u, 1u, positionFlags(), 83u * 256u, 62u * 256u, 0.0f, 0u);
    step(301u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);

    /* 飞行中epoch变化允许显示同拍新值，但重新要求后续新序列。 */
    setPose(1u, 2u, bothFlags, 84u * 256u, 63u * 256u, 0.1f, 255u);
    step(400u, &out);
    assert(out.poseEpoch == 2u && out.positionValid && out.headingValid);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    step(401u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST);
    setPose(2u, 2u, positionFlags(), 85u * 256u, 64u * 256u, 0.0f, 0u);
    step(402u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);

    /* 新epoch首拍两侧均无效时，旧值仅供显示并继续受hold约束。 */
    setPose(1u, 3u, 0u, 0u, 0u, 0.0f, 0u);
    step(500u, &out);
    assert(out.poseEpoch == 3u && out.stage == CORE0_POSE_STAGE_WAIT_FIRST);
    assert(out.positionValid && out.positionHolding && out.x == 85.0f);
    assert(out.headingValid && out.headingHolding && out.headingRad == 0.1f);
    setPose(2u, 3u, positionFlags(), 86u * 256u, 65u * 256u, 0.0f, 0u);
    step(501u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);

    /* STATUS空窗只进入BYPASS，不伪造episode边沿；恢复后继续无限等待。 */
    setFacts(1u, 1u, 1u, 0u);
    step(550u, &out);
    setFacts(1u, 1u, 1u, 1u);
    step(600u, &out);
    setFacts(1u, 1u, 0u, 1u);
    step(2100u, &out);
    assert(out.stage == CORE0_POSE_STAGE_LINK_BYPASS && !out.motionPermitted);
    assert(out.linkAlive != 0u);
    setFacts(1u, 1u, 1u, 1u);
    step(6600u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
}

static void testEpochChangeWaitsIndefinitely(void)
{
    core0PoseSupervisorSnapshot out;

    resetHarness();
    setFacts(1u, 1u, 1u, 0u);
    setPose(1u, 1u, positionFlags(),
        80u * 256u, 60u * 256u, 0.0f, 0u);
    step(0u, &out);
    setFacts(1u, 1u, 1u, 1u);
    step(10u, &out);
    setPose(2u, 1u, positionFlags(),
        81u * 256u, 61u * 256u, 0.0f, 0u);
    step(11u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);

    setPose(1u, 2u, positionFlags(),
        82u * 256u, 62u * 256u, 0.0f, 0u);
    step(20u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    step(600000u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);
    setPose(2u, 2u, positionFlags(),
        83u * 256u, 63u * 256u, 0.0f, 0u);
    step(600001u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);
}

static void testQualifiedStatusGapDoesNotResetLossAge(void)
{
    core0PoseSupervisorSnapshot out;

    resetHarness();
    setFacts(1u, 1u, 1u, 0u);
    setPose(1u, 1u, positionFlags(),
        80u * 256u, 60u * 256u, 0.0f, 0u);
    step(0u, &out);
    setFacts(1u, 1u, 1u, 1u);
    step(10u, &out);
    setPose(2u, 1u, positionFlags(),
        81u * 256u, 61u * 256u, 0.0f, 0u);
    step(11u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);

    g_poseReadable = 0u;
    setFacts(1u, 1u, 0u, 1u);
    step(7000u, &out);
    assert(out.stage == CORE0_POSE_STAGE_LINK_BYPASS && !out.motionPermitted);
    setFacts(1u, 1u, 1u, 1u);
    step(7001u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FAULT && !out.motionPermitted);
}

static void testWrapAndPostQualificationTiming(void)
{
    core0PoseSupervisorSnapshot out;

    resetHarness();
    setFacts(1u, 1u, 1u, 0u);
    setPose(10u, 255u, positionFlags(),
        80u * 256u, 60u * 256u, 0.0f, 0u);
    step(0u, &out);
    setFacts(1u, 1u, 1u, 1u);
    step(1u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST);
    setPose(9u, 255u, positionFlags(),
        81u * 256u, 61u * 256u, 0.0f, 0u);
    step(2u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && out.x == 80.0f);
    setPose(11u, 255u, positionFlags(),
        82u * 256u, 62u * 256u, 0.0f, 0u);
    step(3u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);

    /* 8位pose epoch 255→0是新身份，同拍只建栅栏。 */
    setPose(0u, 0u, positionFlags(),
        83u * 256u, 63u * 256u, 0.0f, 0u);
    step(4u, &out);
    assert(out.poseEpoch == 0u && out.stage == CORE0_POSE_STAGE_WAIT_FIRST);
    setPose(1u, 0u, positionFlags(),
        84u * 256u, 64u * 256u, 0.0f, 0u);
    step(5u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);

    resetHarness();
    setFacts(1u, 1u, 1u, 0u);
    step(0xFFFFFEFFu, &out);
    setFacts(1u, 1u, 1u, 1u);
    step(0xFFFFFF00u, &out);
    step(0x0000166Fu, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST);
    step(0x00001670u, &out);
    assert(out.stage == CORE0_POSE_STAGE_WAIT_FIRST && !out.motionPermitted);

    resetHarness();
    setFacts(1u, 1u, 1u, 0u);
    setPose(0xFFFFFFFFu, 1u, positionFlags(),
        80u * 256u, 60u * 256u, 0.0f, 0u);
    step(0u, &out);
    setFacts(1u, 1u, 1u, 1u);
    step(10u, &out);
    setPose(0u, 1u, positionFlags(),
        81u * 256u, 61u * 256u, 0.0f, 0u);
    step(11u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FRESH && out.motionPermitted);
    g_poseReadable = 0u;
    step(3011u, &out);
    assert(out.stage == CORE0_POSE_STAGE_HOLD && out.motionPermitted);
    step(3012u, &out);
    assert(out.stage == CORE0_POSE_STAGE_ZERO_WAIT && !out.motionPermitted);
    step(6011u, &out);
    assert(out.stage == CORE0_POSE_STAGE_FAULT);
}

int main(void)
{
    testFirstPoseWaitsIndefinitely();
    testLaunchedFirstPoseOnlyBuildsFence();
    testEpisodeFenceAndIndependentAxes();
    testWrapAndPostQualificationTiming();
    testEpochChangeWaitsIndefinitely();
    testQualifiedStatusGapDoesNotResetLossAge();
    return 0;
}
