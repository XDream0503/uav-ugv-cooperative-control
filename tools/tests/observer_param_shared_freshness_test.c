
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#if defined(TEST_CORE4_SHARED_PARAM)
#include "../../core4_cyt4bb7/project/code/comm/core4LinkProxy.c"
#define SharedLink core4CoreLinkSnapshot
#define SharedVision core4CoreVisionSnapshot
#define LinkInit core4LinkCore4Init
#define LinkPoll core4LinkCore4Poll
#define LinkFlush core4LinkCore4FlushTx
#define TakeState core4LinkCore4TakeParamGlobalState
#define StateValid core4LinkCore4IsParamGlobalStateValid
#define SHARED_MAGIC CORE4_CORE_LINK_MAGIC
#define SHARED_ABI CORE4_CORE_ABI_VERSION
#define SELF_ORIGIN (4u)
#else
#include "../../core3_cyt4bb7/project/code/comm/core3LinkProxy.c"
#define SharedLink core3CoreLinkSnapshot
#define SharedVision core3CoreVisionSnapshot
#define LinkInit core3LinkCore3Init
#define LinkPoll core3LinkCore3Poll
#define LinkFlush core3LinkCore3FlushTx
#define TakeState core3LinkCore3TakeParamGlobalState
#define StateValid core3LinkCore3IsParamGlobalStateValid
#define SHARED_MAGIC CORE3_CORE_LINK_MAGIC
#define SHARED_ABI CORE3_CORE_ABI_VERSION
#define SELF_ORIGIN (3u)
#endif

static SharedLink fakeLink;
static SharedVision lastVision;

static paramSyncGlobalState makeReady(uint32_t sequence)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 9u;
    state.sequence = sequence;
    state.origin = 0xFFu;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_READY;
    state.target = 0xFFu;
    state.readyMask = PARAM_SYNC_GLOBAL_TARGET_MASK;
    state.flags = (uint8_t) (PARAM_SYNC_GLOBAL_FLAG_READY |
        PARAM_SYNC_GLOBAL_FLAG_RUNTIME_READY);
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static paramSyncGlobalState makeTerminal(uint32_t sequence)
{
    paramSyncGlobalState state;
    memset(&state, 0, sizeof(state));
    state.coordinatorBootGeneration = 9u;
    state.sequence = sequence;
    state.requestBootGeneration = 0x1234u;
    state.requestSequence = 7u;
    state.origin = SELF_ORIGIN;
    state.action = PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY;
    state.slot = 2u;
    state.phase = PARAM_SYNC_GLOBAL_PHASE_FAILED;
    state.target = SELF_ORIGIN;
    state.error = PARAM_SYNC_GLOBAL_ERROR_ROUTE;
    state.flags = PARAM_SYNC_GLOBAL_FLAG_TERMINAL;
    assert(paramSyncGlobalStateIsValid(&state) != 0u);
    return state;
}

static void publishLink(uint32_t publishSeq, uint32_t stateSeq,
    paramSyncGlobalState state)
{
    fakeLink.publishSeq = publishSeq;
    fakeLink.paramGlobalStateSeq = stateSeq;
    fakeLink.paramGlobalState = state;
}

static void testRetainedBaselineFreshnessAndTerminalAck(void)
{
    paramSyncGlobalState state;
    memset(&fakeLink, 0, sizeof(fakeLink));
    memset(&lastVision, 0, sizeof(lastVision));
    fakeLink.beginGeneration = 2u;
    fakeLink.endGeneration = 2u;
    fakeLink.magic = SHARED_MAGIC;
    fakeLink.abiVersion = SHARED_ABI;
    fakeLink.payloadBytes = sizeof(fakeLink);
    fakeLink.bootGeneration = 10u;
    fakeLink.status.online = 1u;
    publishLink(40u, 5u, makeReady(1u));

    LinkInit(1000u);
    assert(StateValid() == 0u); /* retained first sample is baseline only */

    publishLink(41u, 5u, makeReady(1u));
    LinkPoll(1001u);
    assert(StateValid() == 0u); /* outer heartbeat cannot refresh READY */

    publishLink(42u, 6u, makeReady(2u));
    LinkPoll(1002u);
    assert(StateValid() != 0u);
    assert(TakeState(&state) != 0u && state.sequence == 2u);
    assert(g_vision.paramGlobalStateConsumedSeq == 6u);
    LinkFlush(1002u);
    assert(lastVision.paramGlobalStateConsumedSeq == 6u);

    publishLink(43u, 6u, makeReady(2u));
    LinkPoll(1200u);
    assert(StateValid() != 0u);
    publishLink(44u, 6u, makeReady(2u));
    LinkPoll(1302u);
    assert(linkFresh() != 0u);
    assert(StateValid() == 0u); /* field age, not outer snapshot age */

    fakeLink.status.online = 0u;
    publishLink(45u, 7u, makeTerminal(3u));
    LinkPoll(1303u);
    assert(StateValid() != 0u); /* terminal remains deliverable offline */
    assert(TakeState(&state) != 0u &&
        state.phase == PARAM_SYNC_GLOBAL_PHASE_FAILED);
    assert(g_vision.paramGlobalStateConsumedSeq == 7u);

    /* Vision-core restart: retained terminal first baselines, then an
     * advancing producer heartbeat proves it is live and re-delivers it. */
    LinkInit(2000u);
    assert(StateValid() == 0u);
    publishLink(46u, 7u, makeTerminal(3u));
    LinkPoll(2001u);
    assert(StateValid() != 0u);
    assert(TakeState(&state) != 0u);

    /* Binding changes invalidate cached READY until its own sequence moves. */
    fakeLink.status.online = 1u;
    fakeLink.status.ownerSession++;
    publishLink(47u, 8u, makeReady(4u));
    LinkPoll(2002u);
    assert(StateValid() == 0u);
    publishLink(48u, 9u, makeReady(5u));
    LinkPoll(2003u);
    assert(StateValid() != 0u);
}

#if defined(TEST_CORE4_SHARED_PARAM)
void core4CoreDataTimingInit(void) {}
uint32_t core4CoreDataMakeBootGeneration(uint32_t salt)
{
    (void) salt;
    return 101u;
}
uint8_t core4CoreDataProbeLink(uint32_t *boot, uint32_t *seq)
{
    *boot = fakeLink.bootGeneration;
    *seq = fakeLink.publishSeq;
    return 1u;
}
uint8_t core4CoreDataTryReadLink(core4CoreLinkSnapshot *snapshot)
{
    *snapshot = fakeLink;
    return 1u;
}
void core4CoreDataWriteVision(const core4CoreVisionSnapshot *snapshot)
{
    lastVision = *snapshot;
}
void core4CoreDataResetEgress(uint32_t boot) { (void) boot; }
void core4CoreDataSyncIngressConsumer(uint32_t boot) { (void) boot; }
uint8_t core4CoreDataPopIngress(core4CoreIngressEvent *event, uint32_t boot)
{
    (void) event; (void) boot; return 0u;
}
uint8_t core4CoreDataPushEgress(const core4CoreEgressEvent *event)
{
    (void) event; return 1u;
}
void core4CoreDataNoteSessionReset(void) {}
void core4CoreDataNoteSharedStale(void) {}
#else
void core3CoreDataTimingInit(void) {}
uint32_t core3CoreDataMakeBootGeneration(uint32_t salt)
{
    (void) salt;
    return 101u;
}
uint8_t core3CoreDataProbeLink(uint32_t *boot, uint32_t *seq)
{
    *boot = fakeLink.bootGeneration;
    *seq = fakeLink.publishSeq;
    return 1u;
}
uint8_t core3CoreDataTryReadLink(core3CoreLinkSnapshot *snapshot)
{
    *snapshot = fakeLink;
    return 1u;
}
void core3CoreDataWriteVision(const core3CoreVisionSnapshot *snapshot)
{
    lastVision = *snapshot;
}
void core3CoreDataResetEgress(uint32_t boot) { (void) boot; }
void core3CoreDataSyncIngressConsumer(uint32_t boot) { (void) boot; }
uint8_t core3CoreDataPopIngress(core3CoreIngressEvent *event, uint32_t boot)
{
    (void) event; (void) boot; return 0u;
}
uint8_t core3CoreDataPushEgress(const core3CoreEgressEvent *event)
{
    (void) event; return 1u;
}
void core3CoreDataNoteSessionReset(void) {}
void core3CoreDataNoteSharedStale(void) {}
#endif

int main(void)
{
    testRetainedBaselineFreshnessAndTerminalAck();
    puts("Observer shared parameter freshness tests PASS");
    return 0;
}
