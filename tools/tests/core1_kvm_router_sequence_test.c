#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../../core1_cyt4bb7/project/code/app/core1KvmRouter.c"

static keyEventToMenuStruct g_base;
static core1KvmIngressStruct g_ingress;
static core1KvmStatusStruct g_statusWritten;
static menuStatusSnapshotStruct g_menuStatus;
static core3LinkCore1Status g_core3Status;
static core4LinkCore1Status g_core4Status;
static observerLinkKvmControl g_core3Control;
static observerLinkKvmEvent g_core3Event;
static observerLinkKvmAck g_core3Ack;
static observerLinkKvmControl g_core4Control;
static observerLinkKvmEvent g_core4Event;
static observerLinkKvmAck g_core4Ack;
static uint8_t g_core3ControlValid;
static uint8_t g_core3EventValid;
static uint8_t g_core3AckValid;
static uint8_t g_core4ControlValid;
static uint8_t g_core4EventValid;
static uint8_t g_core4AckValid;
static uint32_t g_core3ControlQueueCount;
static uint32_t g_core4ControlQueueCount;
static uint8_t g_core4MenuSeqOverride;
static uint32_t g_core4MenuLastEventSeq;
static uint8_t g_localConsumed;
static uint32_t g_updateSeq;

uint8_t coreDataTryReadKeyEvent(keyEventToMenuStruct *dst)
{
    *dst = g_base;
    return 1u;
}

void coreDataReadKvmIngress(core1KvmIngressStruct *dst)
{
    *dst = g_ingress;
}

void coreDataWriteKvmStatus(const core1KvmStatusStruct *src)
{
    g_statusWritten = *src;
}

void menuGetStatus(menuStatusSnapshotStruct *out)
{
    *out = g_menuStatus;
}

uint8_t menuKeyRemoteInject(uint8_t keyId, uint8_t keyState)
{
    (void)keyId;
    (void)keyState;
    return 1u;
}

uint8_t menuKeyRemoteTakeConsumed(uint8_t keyId)
{
    (void)keyId;
    return g_localConsumed;
}

void menuKeyRemoteRevoke(void) {}

void menuKeyRemoteSetLinkState(uint8_t linkUp, uint8_t controlActive,
    uint8_t core2LinkLost)
{
    (void)linkUp;
    (void)controlActive;
    (void)core2LinkLost;
}

void core3LinkCore1GetStatus(core3LinkCore1Status *status)
{
    *status = g_core3Status;
}

void core4LinkCore1GetStatus(core4LinkCore1Status *status)
{
    *status = g_core4Status;
}

uint8_t core3LinkCore1QueueKvmControl(const observerLinkKvmControl *control)
{
    g_core3Control = *control;
    g_core3ControlValid = 1u;
    g_core3ControlQueueCount++;
    return 1u;
}

uint8_t core4LinkCore1QueueKvmControl(const observerLinkKvmControl *control)
{
    g_core4Control = *control;
    g_core4ControlValid = 1u;
    g_core4ControlQueueCount++;
    return 1u;
}

uint8_t core3LinkCore1QueueKvmEvent(const observerLinkKvmEvent *event)
{
    g_core3Event = *event;
    g_core3EventValid = 1u;
    return 1u;
}

uint8_t core4LinkCore1QueueKvmEvent(const observerLinkKvmEvent *event)
{
    g_core4Event = *event;
    g_core4EventValid = 1u;
    return 1u;
}

uint8_t core3LinkCore1TakeKvmAck(observerLinkKvmAck *ack)
{
    if (g_core3AckValid == 0u) return 0u;
    *ack = g_core3Ack;
    g_core3AckValid = 0u;
    return 1u;
}

uint8_t core4LinkCore1TakeKvmAck(observerLinkKvmAck *ack)
{
    if (g_core4AckValid == 0u) return 0u;
    *ack = g_core4Ack;
    g_core4AckValid = 0u;
    return 1u;
}

uint8_t core3LinkCore1GetKvmMenuStatus(observerLinkKvmMenuStatus *status,
    uint32_t tickMs, uint32_t *ageMs)
{
    (void)tickMs;
    if (g_core3ControlValid == 0u)
    {
        *ageMs = UINT32_MAX;
        return 0u;
    }
    memset(status, 0, sizeof(*status));
    status->targetSession = g_core3Control.targetSession;
    status->routeSession = g_core3Control.routeSession;
    status->routeEpoch = g_core3Control.routeEpoch;
    status->target = g_core3Control.target;
    status->flags = OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID |
        OBSERVER_LINK_KVM_MENU_FLAG_HOME_READY;
    status->lastEventSeq = g_router.completedSeq;
    *ageMs = 0u;
    return 1u;
}

uint8_t core4LinkCore1GetKvmMenuStatus(observerLinkKvmMenuStatus *status,
    uint32_t tickMs, uint32_t *ageMs)
{
    (void)tickMs;
    if (g_core4ControlValid == 0u)
    {
        *ageMs = UINT32_MAX;
        return 0u;
    }
    memset(status, 0, sizeof(*status));
    status->targetSession = g_core4Control.targetSession;
    status->routeSession = g_core4Control.routeSession;
    status->routeEpoch = g_core4Control.routeEpoch;
    status->target = g_core4Control.target;
    status->flags = OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID |
        OBSERVER_LINK_KVM_MENU_FLAG_HOME_READY;
    status->lastEventSeq = g_core4MenuSeqOverride ?
        g_core4MenuLastEventSeq : g_router.completedSeq;
    *ageMs = 0u;
    return 1u;
}

static void publishIngress(uint8_t target, uint32_t targetSession,
    uint32_t routeSession, uint32_t routeEpoch, uint32_t eventSeq,
    uint8_t flags)
{
    memset(&g_ingress, 0, sizeof(g_ingress));
    g_ingress.magic = CORE1_DATA_READY_MAGIC;
    g_ingress.targetSession = targetSession;
    g_ingress.routeSession = routeSession;
    g_ingress.routeEpoch = routeEpoch;
    g_ingress.eventSeq = eventSeq;
    g_ingress.leaseMs = 500u;
    g_updateSeq++;
    if (g_updateSeq == 0u) g_updateSeq = 1u;
    g_ingress.updateSeq = g_updateSeq;
    g_ingress.target = target;
    g_ingress.keyId = 1u;
    g_ingress.keyState = 1u;
    g_ingress.flags = flags;
}

static void advanceIngressSeq(void)
{
    g_updateSeq++;
    if (g_updateSeq == 0u) g_updateSeq = 1u;
    g_ingress.updateSeq = g_updateSeq;
}

static void resetHarness(void)
{
    memset(&g_base, 0, sizeof(g_base));
    memset(&g_ingress, 0, sizeof(g_ingress));
    memset(&g_statusWritten, 0, sizeof(g_statusWritten));
    memset(&g_menuStatus, 0, sizeof(g_menuStatus));
    memset(&g_core3Status, 0, sizeof(g_core3Status));
    memset(&g_core4Status, 0, sizeof(g_core4Status));
    memset(&g_core3Control, 0, sizeof(g_core3Control));
    memset(&g_core3Event, 0, sizeof(g_core3Event));
    memset(&g_core3Ack, 0, sizeof(g_core3Ack));
    memset(&g_core4Control, 0, sizeof(g_core4Control));
    memset(&g_core4Event, 0, sizeof(g_core4Event));
    memset(&g_core4Ack, 0, sizeof(g_core4Ack));
    g_core3ControlValid = 0u;
    g_core3EventValid = 0u;
    g_core3AckValid = 0u;
    g_core4ControlValid = 0u;
    g_core4EventValid = 0u;
    g_core4AckValid = 0u;
    g_core3ControlQueueCount = 0u;
    g_core4ControlQueueCount = 0u;
    g_core4MenuSeqOverride = 0u;
    g_core4MenuLastEventSeq = 0u;
    g_localConsumed = 0u;
    g_updateSeq = 0u;

    g_base.ready = CORE1_DATA_READY_MAGIC;
    g_base.linkUp = 1u;
    g_base.controlActive = 1u;
    g_menuStatus.inputReady = 1u;
    g_menuStatus.homeReady = 1u;
    g_menuStatus.valid = 1u;
    g_core3Status.localSession = 7u;
    g_core3Status.peerSession = 33u;
    g_core3Status.online = 1u;
    g_core3Status.protocolCompatible = 1u;
    g_core3Status.peerCapabilities = OBSERVER_LINK_CAP_KVM |
        OBSERVER_LINK_CAP_MENU_STATUS;
    g_core4Status.localSession = 8u;
    g_core4Status.peerSession = 44u;
    g_core4Status.online = 1u;
    g_core4Status.protocolCompatible = 1u;
    g_core4Status.peerCapabilities = OBSERVER_LINK_CAP_KVM |
        OBSERVER_LINK_CAP_MENU_STATUS;
    core1KvmRouterInit(0u);
}

static void testLocalCompletionWrap(void)
{
    resetHarness();
    uint32_t routerSession = g_router.status.routerSession;

    publishIngress(UART_LINK_KVM_TARGET_CORE1, routerSession,
        10u, 20u, 0u, CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(1u);
    assert(g_router.routeAccepted == 1u && g_router.leaseValid == 1u);

    g_router.expectedSeq = UINT32_MAX;
    g_ingress.eventSeq = UINT32_MAX;
    g_ingress.flags = CORE1_KVM_INGRESS_EVENT_VALID |
        CORE1_KVM_INGRESS_EVENT_EDGE;
    advanceIngressSeq();
    core1KvmRouterIngress(2u);
    assert(g_router.localEventPending == 1u);
    g_localConsumed = 1u;
    g_menuStatus.tickSeq++;
    core1KvmRouterFinalize(3u);
    assert(g_router.expectedSeq == 1u);
    assert(g_statusWritten.ackEventSeq == UINT32_MAX);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_EXECUTED);
}

static void queueCore4Event(uint32_t eventSeq, uint32_t tickMs)
{
    g_ingress.eventSeq = eventSeq;
    g_ingress.flags = CORE1_KVM_INGRESS_EVENT_VALID |
        CORE1_KVM_INGRESS_EVENT_EDGE;
    advanceIngressSeq();
    core1KvmRouterIngress(tickMs);
}

static void completeCore4Event(uint8_t result, uint32_t expectedSeq,
    uint8_t flags, uint32_t tickMs)
{
    memset(&g_core4Ack, 0, sizeof(g_core4Ack));
    g_core4Ack.targetSession = g_core4Status.peerSession;
    g_core4Ack.routeSession = g_router.status.routeSession;
    g_core4Ack.routeEpoch = g_router.status.routeEpoch;
    g_core4Ack.eventSeq = g_core4Event.eventSeq;
    g_core4Ack.expectedSeq = expectedSeq;
    g_core4Ack.target = OBSERVER_LINK_KVM_TARGET_CORE4;
    g_core4Ack.result = result;
    g_core4Ack.flags = flags;
    g_core4AckValid = 1u;
    core1KvmRouterFinalize(tickMs);
}

static void testCore4ForwardedSequence(void)
{
    resetHarness();
    publishIngress(UART_LINK_KVM_TARGET_CORE4, g_core4Status.peerSession,
        30u, 40u, 0u, CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(10u);
    assert(g_core4ControlValid == 1u);
    core1KvmRouterFinalize(11u);
    assert(g_router.routeAccepted == 1u && g_router.leaseValid == 1u);

    g_router.expectedSeq = UINT32_MAX;
    queueCore4Event(UINT32_MAX, 12u);
    assert(g_core4EventValid == 1u);
    assert(g_core4Event.eventSeq == UINT32_MAX);
    completeCore4Event(OBSERVER_LINK_KVM_RESULT_EXECUTED, 1u, 0u, 13u);
    assert(g_router.expectedSeq == 1u);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_EXECUTED);

    queueCore4Event(UINT32_MAX, 14u);
    core1KvmRouterFinalize(15u);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_DUPLICATE);

    queueCore4Event(0u, 16u);
    core1KvmRouterFinalize(17u);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_OLD_EVENT);

    queueCore4Event(2u, 18u);
    core1KvmRouterFinalize(19u);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_GAP);

    publishIngress(UART_LINK_KVM_TARGET_CORE4, g_core4Status.peerSession,
        30u, 41u, 0u, CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(20u);
    assert(g_router.expectedSeq == 1u);
    core1KvmRouterFinalize(21u);
    assert(g_router.routeAccepted == 1u);

    queueCore4Event(1u, 22u);
    assert(g_core4Event.eventSeq == 1u);
    g_core4MenuSeqOverride = 1u;
    g_core4MenuLastEventSeq = UINT32_MAX;
    completeCore4Event(OBSERVER_LINK_KVM_RESULT_EXECUTED, 2u, 0u, 23u);
    assert(g_router.expectedSeq == 2u);
    assert(g_statusWritten.ackEventSeq == 1u);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_EXECUTED);
    /* 远端MENU_STATUS仍停在回绕前的UINT32_MAX，不能被普通>=误判为
     * 已追上completedSeq=1；此时应继续发布ACK携带的因果HOME=false。 */
    assert(g_router.causalHomeValid == 1u);
    assert((g_statusWritten.flags & UART_LINK_KVM_FLAG_CORE3_HOME) == 0u);

    g_core4MenuLastEventSeq = 1u;
    core1KvmRouterFinalize(24u);
    assert(g_router.causalHomeValid == 0u);
    assert((g_statusWritten.flags & UART_LINK_KVM_FLAG_CORE3_HOME) != 0u);
    g_core4MenuSeqOverride = 0u;
}

static void activateObserverRoute(uint8_t target, uint32_t routeSession,
    uint32_t routeEpoch, uint32_t tickMs)
{
    uint32_t session = (target == UART_LINK_KVM_TARGET_CORE4) ?
        g_core4Status.peerSession : g_core3Status.peerSession;
    publishIngress(target, session, routeSession, routeEpoch, 0u,
        CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(tickMs);
    if (target == UART_LINK_KVM_TARGET_CORE4)
        assert(g_core4ControlValid == 1u);
    else
        assert(g_core3ControlValid == 1u);
    core1KvmRouterFinalize(tickMs + 1u);
    assert(g_router.routeAccepted == 1u);
    assert(g_router.leaseValid == 1u);
    assert(inputOwner() == target);
    assert((g_statusWritten.flags & UART_LINK_KVM_FLAG_CORE3_VALID) != 0u);
    assert((g_statusWritten.flags & UART_LINK_KVM_FLAG_CORE3_HOME) != 0u);
}

static void testCore4IngressProtocolRevocation(void)
{
    uint32_t controlQueueCount;

    resetHarness();
    activateObserverRoute(UART_LINK_KVM_TARGET_CORE4, 50u, 60u, 10u);
    queueCore4Event(1u, 12u);
    assert(g_router.core3EventPending == 1u);
    assert(g_core4EventValid == 1u);

    memset(&g_core4Ack, 0, sizeof(g_core4Ack));
    g_core4Ack.targetSession = g_core4Status.peerSession;
    g_core4Ack.routeSession = g_router.status.routeSession;
    g_core4Ack.routeEpoch = g_router.status.routeEpoch;
    g_core4Ack.eventSeq = g_core4Event.eventSeq;
    g_core4Ack.expectedSeq = 2u;
    g_core4Ack.target = OBSERVER_LINK_KVM_TARGET_CORE4;
    g_core4Ack.result = OBSERVER_LINK_KVM_RESULT_EXECUTED;
    g_core4Ack.flags = OBSERVER_LINK_KVM_ACK_FLAG_HOME_READY;
    g_core4AckValid = 1u;

    controlQueueCount = g_core4ControlQueueCount;
    g_core4Status.protocolCompatible = 0u;
    core1KvmRouterIngress(13u);
    assert(g_router.target == UART_LINK_KVM_TARGET_CORE4);
    assert(g_router.status.targetSession == g_core4Status.peerSession);
    assert(g_router.routeAccepted == 0u && g_router.leaseValid == 0u);
    assert(g_router.core3EventPending == 0u);
    assert(g_router.status.ackResult == UART_LINK_KVM_ACK_NO_LEASE);
    assert(inputOwner() == UART_LINK_KVM_TARGET_NONE);
    assert((g_router.status.flags & (UART_LINK_KVM_FLAG_CORE3_VALID |
        UART_LINK_KVM_FLAG_CORE3_HOME | UART_LINK_KVM_FLAG_ROUTE_ACCEPTED |
        UART_LINK_KVM_FLAG_LEASE_VALID)) == 0u);
    assert((g_router.status.flags & UART_LINK_KVM_FLAG_PEER_RESTART) == 0u);

    publishIngress(UART_LINK_KVM_TARGET_CORE4, g_core4Status.peerSession,
        50u, 60u, 0u, CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(100u);
    assert(g_core4ControlQueueCount == controlQueueCount);
    core1KvmRouterFinalize(101u);
    assert(g_core4AckValid == 0u);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_NO_LEASE);
    assert((g_statusWritten.flags & (UART_LINK_KVM_FLAG_CORE3_VALID |
        UART_LINK_KVM_FLAG_CORE3_HOME | UART_LINK_KVM_FLAG_ROUTE_ACCEPTED |
        UART_LINK_KVM_FLAG_LEASE_VALID)) == 0u);

    publishIngress(UART_LINK_KVM_TARGET_CORE4, g_core4Status.peerSession,
        50u, 60u, 0u, CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(200u);
    assert(g_core4ControlQueueCount == controlQueueCount);

    g_core4Status.protocolCompatible = 1u;
    core1KvmRouterFinalize(201u);
    assert(g_router.routeAccepted == 0u && g_router.leaseValid == 0u);
    assert((g_statusWritten.flags & (UART_LINK_KVM_FLAG_CORE3_VALID |
        UART_LINK_KVM_FLAG_CORE3_HOME)) == 0u);

    publishIngress(UART_LINK_KVM_TARGET_CORE4, g_core4Status.peerSession,
        50u, 60u, 0u, CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(202u);
    assert(g_core4ControlQueueCount == controlQueueCount + 1u);
    core1KvmRouterFinalize(203u);
    assert(g_router.routeAccepted == 1u && g_router.leaseValid == 1u);

    g_core4Status.peerCapabilities = OBSERVER_LINK_CAP_KVM;
    core1KvmRouterIngress(204u);
    assert(g_router.routeAccepted == 0u && g_router.leaseValid == 0u);
    assert((g_router.status.flags & UART_LINK_KVM_FLAG_PEER_RESTART) == 0u);
    g_core4Status.peerCapabilities = OBSERVER_LINK_CAP_KVM |
        OBSERVER_LINK_CAP_MENU_STATUS;
    core1KvmRouterFinalize(205u);
    assert(g_router.routeAccepted == 0u && g_router.leaseValid == 0u);
    assert((g_statusWritten.flags & (UART_LINK_KVM_FLAG_CORE3_VALID |
        UART_LINK_KVM_FLAG_CORE3_HOME)) == 0u);

    publishIngress(UART_LINK_KVM_TARGET_CORE4, g_core4Status.peerSession,
        50u, 60u, 0u, CORE1_KVM_INGRESS_CONTROL_VALID);
    core1KvmRouterIngress(206u);
    core1KvmRouterFinalize(207u);
    assert(g_router.routeAccepted == 1u && g_router.leaseValid == 1u);
    assert(inputOwner() == UART_LINK_KVM_TARGET_CORE4);
}

static void testCore3FinalizeProtocolRevocation(void)
{
    resetHarness();
    activateObserverRoute(UART_LINK_KVM_TARGET_CORE3, 70u, 80u, 10u);
    publishIngress(UART_LINK_KVM_TARGET_CORE3, g_core3Status.peerSession,
        70u, 80u, 1u, CORE1_KVM_INGRESS_EVENT_VALID |
        CORE1_KVM_INGRESS_EVENT_EDGE);
    core1KvmRouterIngress(12u);
    assert(g_router.core3EventPending == 1u);
    assert(g_core3EventValid == 1u);

    memset(&g_core3Ack, 0, sizeof(g_core3Ack));
    g_core3Ack.targetSession = g_core3Status.peerSession;
    g_core3Ack.routeSession = g_router.status.routeSession;
    g_core3Ack.routeEpoch = g_router.status.routeEpoch;
    g_core3Ack.eventSeq = g_core3Event.eventSeq;
    g_core3Ack.expectedSeq = 2u;
    g_core3Ack.target = OBSERVER_LINK_KVM_TARGET_CORE3;
    g_core3Ack.result = OBSERVER_LINK_KVM_RESULT_EXECUTED;
    g_core3Ack.flags = OBSERVER_LINK_KVM_ACK_FLAG_HOME_READY;
    g_core3AckValid = 1u;

    g_core3Status.protocolCompatible = 0u;
    core1KvmRouterFinalize(13u);
    assert(g_router.target == UART_LINK_KVM_TARGET_CORE3);
    assert(g_router.status.targetSession == g_core3Status.peerSession);
    assert(g_router.routeAccepted == 0u && g_router.leaseValid == 0u);
    assert(g_router.core3EventPending == 0u);
    assert(g_core3AckValid == 0u);
    assert(g_statusWritten.ackResult == UART_LINK_KVM_ACK_NO_LEASE);
    assert(g_statusWritten.activeTarget == UART_LINK_KVM_TARGET_NONE);
    assert((g_statusWritten.flags & (UART_LINK_KVM_FLAG_CORE3_VALID |
        UART_LINK_KVM_FLAG_CORE3_HOME | UART_LINK_KVM_FLAG_ROUTE_ACCEPTED |
        UART_LINK_KVM_FLAG_LEASE_VALID |
        UART_LINK_KVM_FLAG_PEER_RESTART)) == 0u);
}

static void testObserverMenuGapIsNotProtocolRevocation(void)
{
    resetHarness();
    activateObserverRoute(UART_LINK_KVM_TARGET_CORE4, 90u, 100u, 10u);

    g_core4ControlValid = 0u;
    core1KvmRouterFinalize(20u);
    assert(g_router.routeAccepted == 1u && g_router.leaseValid == 1u);
    assert(inputOwner() == UART_LINK_KVM_TARGET_NONE);
    assert((g_statusWritten.flags & UART_LINK_KVM_FLAG_CORE3_VALID) == 0u);

    g_core4ControlValid = 1u;
    core1KvmRouterFinalize(21u);
    assert(g_router.routeAccepted == 1u && g_router.leaseValid == 1u);
    assert(inputOwner() == UART_LINK_KVM_TARGET_CORE4);
}

int main(void)
{
    assert(eventSeqReached(0u, UINT32_MAX) == 0u);
    assert(eventSeqReached(1u, UINT32_MAX) == 1u);
    assert(eventSeqReached(UINT32_MAX, 1u) == 0u);
    testLocalCompletionWrap();
    testCore4ForwardedSequence();
    testCore4IngressProtocolRevocation();
    testCore3FinalizeProtocolRevocation();
    testObserverMenuGapIsNotProtocolRevocation();
    puts("core1_kvm_router_sequence_test: PASS");
    return 0;
}
