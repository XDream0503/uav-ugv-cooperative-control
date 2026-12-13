#include "core1KvmRouter.h"

#include <string.h>

#include "core3LinkCore1.h"
#include "core4LinkCore1.h"
#include "coreDataTransfer.h"
#include "menu.h"
#include "menuKeyRemote.h"
#include "uartLinkProto.h"

#define CORE1_KVM_MAX_LEASE_MS  (600u)
#define CORE1_KVM_CORE3_FRESH_MS (600u)
#define CORE1_KVM_BASE_READ_TIMEOUT_MS (600u)

typedef struct
{
    core1KvmStatusStruct status;
    uint32_t lastIngressSeq;
    uint32_t lastIngressEventSeq;
    uint32_t leaseDeadlineMs;
    uint32_t expectedSeq;
    uint32_t completedSeq;
    uint32_t localEventSeq;
    uint32_t localEventMenuTick;
    uint32_t causalMenuTick;
    uint32_t lastPeerSession;
    uint32_t lastCore4PeerSession;
    uint8_t target;
    uint8_t routeAccepted;
    uint8_t leaseValid;
    uint8_t localEventPending;
    uint8_t core3EventPending;
    uint8_t core3ControlPending;
    uint8_t localKeyId;
    uint8_t completedResult;
    uint8_t causalHomeValid;
    uint8_t causalHome;
    uint8_t causalMenuState;
    uint8_t upstreamControlActive;
    keyEventToMenuStruct baseSnapshot;
    uint32_t baseLastGoodTickMs;
    uint16_t baseSnapshotAgeMs;
    uint8_t baseSnapshotValid;
    uint32_t snapshotSeq;
} core1KvmRouterState;

static core1KvmRouterState g_router;
static volatile uint8_t g_displayState =
    CORE1_KVM_DISPLAY_PACK(CORE1_KVM_DISPLAY_TARGET_CORE0, CORE1_KVM_DISPLAY_TARGET_NONE);
static uint8_t inputOwner(void);

static uint8_t displayTarget(uint8_t target)
{
    if (target == UART_LINK_KVM_TARGET_CORE0) return CORE1_KVM_DISPLAY_TARGET_CORE0;
    if (target == UART_LINK_KVM_TARGET_CORE1) return CORE1_KVM_DISPLAY_TARGET_CORE1;
    if (target == UART_LINK_KVM_TARGET_CORE3) return CORE1_KVM_DISPLAY_TARGET_CORE3;
    if (target == UART_LINK_KVM_TARGET_CORE4) return CORE1_KVM_DISPLAY_TARGET_CORE4;
    return CORE1_KVM_DISPLAY_TARGET_NONE;
}

static void publishDisplayState(void)
{
    g_displayState = CORE1_KVM_DISPLAY_PACK(displayTarget(g_router.target),
        displayTarget(inputOwner()));
}

static uint8_t deadlineReached(uint32_t nowMs, uint32_t deadlineMs)
{
    return (uint8_t) (((int32_t) (nowMs - deadlineMs)) >= 0);
}

static uint8_t observerTargetKvmEligible(uint8_t target,
    const core3LinkCore1Status *link, const core4LinkCore1Status *core4)
{
    const observerLinkCore1EndpointStatus *status;
    const uint32_t required = OBSERVER_LINK_CAP_KVM |
        OBSERVER_LINK_CAP_MENU_STATUS;

    if (target == UART_LINK_KVM_TARGET_CORE3) status = link;
    else if (target == UART_LINK_KVM_TARGET_CORE4) status = core4;
    else return 1u;
    return (uint8_t) ((status->online != 0u) &&
        (status->protocolCompatible != 0u) &&
        ((status->peerCapabilities & required) == required));
}

static uint8_t inputOwner(void)
{
    uint8_t requiredValid;

    if ((g_router.routeAccepted == 0u) || (g_router.leaseValid == 0u))
        return UART_LINK_KVM_TARGET_NONE;
    if (g_router.target == UART_LINK_KVM_TARGET_CORE0)
    {
        return ((g_router.status.flags & UART_LINK_KVM_FLAG_CORE1_VALID) != 0u) &&
            (g_router.upstreamControlActive == 0u)
            ? UART_LINK_KVM_TARGET_CORE0 : UART_LINK_KVM_TARGET_NONE;
    }
    requiredValid = (g_router.target == UART_LINK_KVM_TARGET_CORE1)
        ? UART_LINK_KVM_FLAG_CORE1_VALID : UART_LINK_KVM_FLAG_CORE3_VALID;
    return ((g_router.upstreamControlActive != 0u) &&
        ((g_router.status.flags & requiredValid) != 0u))
        ? g_router.target : UART_LINK_KVM_TARGET_NONE;
}

static uint8_t mapCore3Result(uint8_t result, uint8_t flags)
{
    if ((flags & OBSERVER_LINK_KVM_ACK_FLAG_DUPLICATE) != 0u) return UART_LINK_KVM_ACK_DUPLICATE;
    switch (result)
    {
        case OBSERVER_LINK_KVM_RESULT_EXECUTED: return UART_LINK_KVM_ACK_EXECUTED;
        case OBSERVER_LINK_KVM_RESULT_UNHANDLED: return UART_LINK_KVM_ACK_UNHANDLED;
        case OBSERVER_LINK_KVM_RESULT_NO_LEASE: return UART_LINK_KVM_ACK_NO_LEASE;
        case OBSERVER_LINK_KVM_RESULT_WRONG_TARGET: return UART_LINK_KVM_ACK_WRONG_TARGET;
        case OBSERVER_LINK_KVM_RESULT_STALE_EPOCH: return UART_LINK_KVM_ACK_STALE_ROUTE;
        case OBSERVER_LINK_KVM_RESULT_GLOBAL_EVENT_REJECTED: return UART_LINK_KVM_ACK_GLOBAL_EVENT_REJECTED;
        case OBSERVER_LINK_KVM_RESULT_GAP: return UART_LINK_KVM_ACK_GAP;
        case OBSERVER_LINK_KVM_RESULT_OLD_SEQ: return UART_LINK_KVM_ACK_OLD_EVENT;
        default: return UART_LINK_KVM_ACK_BAD_PAYLOAD;
    }
}

static uint32_t nextEventSeq(uint32_t value)
{
    value++;
    return (value != 0u) ? value : 1u;
}

static uint8_t eventSeqNewer(uint32_t value, uint32_t reference)
{
    return (uint8_t)((value != reference) &&
        ((uint32_t)(value - reference) < 0x80000000u));
}

static uint8_t eventSeqReached(uint32_t value, uint32_t reference)
{
    if (reference == 0u) return 1u;
    if (value == 0u) return 0u;
    return (uint8_t) ((value == reference) ||
        eventSeqNewer(value, reference));
}

static void setTerminalAck(uint32_t eventSeq, uint8_t result)
{
    g_router.status.ackEventSeq = eventSeq;
    g_router.status.ackResult = result;
    g_router.status.flags |= UART_LINK_KVM_FLAG_ACK_TERMINAL;
    g_router.completedSeq = eventSeq;
    g_router.completedResult = result;
}

static void completeCurrentEvent(uint32_t eventSeq, uint8_t result,
    uint8_t menuState, uint8_t homeReady)
{
    menuStatusSnapshotStruct menuStatus;
    menuGetStatus(&menuStatus);
    setTerminalAck(eventSeq, result);
    g_router.expectedSeq = nextEventSeq(g_router.expectedSeq);
    g_router.causalHomeValid = 1u;
    g_router.causalHome = homeReady;
    g_router.causalMenuState = menuState;
    g_router.causalMenuTick = menuStatus.tickSeq;
}

static void cancelPendingEvent(uint8_t result)
{
    uint32_t eventSeq = 0u;
    if (g_router.localEventPending != 0u) eventSeq = g_router.localEventSeq;
    else if (g_router.core3EventPending != 0u) eventSeq = g_router.expectedSeq;
    menuKeyRemoteRevoke();
    g_router.localEventPending = 0u;
    g_router.core3EventPending = 0u;
    g_router.core3ControlPending = 0u;
    g_router.causalHomeValid = 0u;
    if (eventSeq != 0u) setTerminalAck(eventSeq, result);
}

static void enforceActiveObserverEligibility(
    const core3LinkCore1Status *link, const core4LinkCore1Status *core4)
{
    if (((g_router.target != UART_LINK_KVM_TARGET_CORE3) &&
         (g_router.target != UART_LINK_KVM_TARGET_CORE4)) ||
        (observerTargetKvmEligible(g_router.target, link, core4) != 0u))
    {
        return;
    }
    if ((g_router.routeAccepted != 0u) || (g_router.leaseValid != 0u) ||
        (g_router.localEventPending != 0u) ||
        (g_router.core3EventPending != 0u) ||
        (g_router.core3ControlPending != 0u))
    {
        cancelPendingEvent(UART_LINK_KVM_ACK_NO_LEASE);
    }
    g_router.routeAccepted = 0u;
    g_router.leaseValid = 0u;
    g_router.core3ControlPending = 0u;
    g_router.causalHomeValid = 0u;
    g_router.status.activeTarget = UART_LINK_KVM_TARGET_NONE;
    g_router.status.flags &= (uint8_t) ~(UART_LINK_KVM_FLAG_CORE3_VALID |
        UART_LINK_KVM_FLAG_CORE3_HOME |
        UART_LINK_KVM_FLAG_ROUTE_ACCEPTED |
        UART_LINK_KVM_FLAG_LEASE_VALID);
    g_router.status.menuStates &= 0x0Fu;
    g_router.status.core3AgeMs = 0xFFFFu;
    publishDisplayState();
}

static void resetRoute(uint32_t routeSession, uint32_t routeEpoch, uint8_t target)
{
    menuKeyRemoteRevoke();
    g_router.status.routeSession = routeSession;
    g_router.status.routeEpoch = routeEpoch;
    g_router.status.ackEventSeq = 0u;
    g_router.status.ackResult = UART_LINK_KVM_ACK_NONE;
    g_router.status.flags = 0u;
    g_router.expectedSeq = 1u;
    g_router.completedSeq = 0u;
    g_router.completedResult = UART_LINK_KVM_ACK_NONE;
    g_router.localEventPending = 0u;
    g_router.core3EventPending = 0u;
    g_router.core3ControlPending = 0u;
    g_router.causalHomeValid = 0u;
    g_router.target = target;
    g_router.routeAccepted = 0u;
    g_router.leaseValid = 0u;
    g_router.lastIngressEventSeq = 0u;
}

static uint32_t targetSession(uint8_t target, const core3LinkCore1Status *link,
    const core4LinkCore1Status *core4)
{
    if (target == UART_LINK_KVM_TARGET_CORE3) return link->peerSession;
    if (target == UART_LINK_KVM_TARGET_CORE4) return core4->peerSession;
    return g_router.status.routerSession;
}

static void applyControl(const core1KvmIngressStruct *ingress,
    const core3LinkCore1Status *link, const core4LinkCore1Status *core4,
    uint32_t tickMs)
{
    uint32_t session;
    uint8_t routeChanged = (uint8_t) ((ingress->routeSession != g_router.status.routeSession) ||
        (ingress->routeEpoch != g_router.status.routeEpoch) ||
        (ingress->target != g_router.target));
    if (routeChanged != 0u)
    {
        resetRoute(ingress->routeSession, ingress->routeEpoch, ingress->target);
    }
    g_router.status.target = ingress->target;
    session = targetSession(ingress->target, link, core4);
    g_router.status.targetSession = session;
    if ((ingress->leaseMs == 0u) || (ingress->leaseMs > CORE1_KVM_MAX_LEASE_MS) ||
        ((ingress->target != UART_LINK_KVM_TARGET_CORE0) &&
         (ingress->target != UART_LINK_KVM_TARGET_CORE1) &&
         (ingress->target != UART_LINK_KVM_TARGET_CORE3) &&
         (ingress->target != UART_LINK_KVM_TARGET_CORE4)) ||
        (session == 0u) ||
        ((ingress->target != UART_LINK_KVM_TARGET_CORE0) &&
         (ingress->targetSession != session)))
    {
        g_router.routeAccepted = 0u;
        g_router.leaseValid = 0u;
        return;
    }
    if (observerTargetKvmEligible(ingress->target, link, core4) == 0u)
    {
        g_router.routeAccepted = 0u;
        g_router.leaseValid = 0u;
        return;
    }
    g_router.leaseValid = 1u;
    g_router.leaseDeadlineMs = tickMs + ingress->leaseMs;
    if ((ingress->target == UART_LINK_KVM_TARGET_CORE3) ||
        (ingress->target == UART_LINK_KVM_TARGET_CORE4))
    {
        observerLinkKvmControl control;
        memset(&control, 0, sizeof(control));
        control.targetSession = session;
        control.routeSession = ingress->routeSession;
        control.routeEpoch = ingress->routeEpoch;
        control.leaseMs = ingress->leaseMs;
        control.target = ingress->target;
        g_router.core3ControlPending = (ingress->target == UART_LINK_KVM_TARGET_CORE3) ?
            core3LinkCore1QueueKvmControl(&control) :
            core4LinkCore1QueueKvmControl(&control);
        if (g_router.core3ControlPending == 0u)
        {
            g_router.leaseValid = 0u;
            g_router.routeAccepted = 0u;
        }
    }
    else g_router.routeAccepted = 1u;
}

static void rejectEvent(const core1KvmIngressStruct *ingress, uint8_t result)
{
    setTerminalAck(ingress->eventSeq, result);
}

static void applyEvent(const core1KvmIngressStruct *ingress,
    const core3LinkCore1Status *link, const core4LinkCore1Status *core4)
{
    menuStatusSnapshotStruct menuStatus;
    uint32_t session = targetSession(ingress->target, link, core4);
    menuGetStatus(&menuStatus);
    if ((ingress->routeSession != g_router.status.routeSession) ||
        (ingress->routeEpoch != g_router.status.routeEpoch))
    {
        rejectEvent(ingress, UART_LINK_KVM_ACK_STALE_ROUTE);
        return;
    }
    if ((ingress->target != g_router.target) || (ingress->targetSession != session))
    {
        rejectEvent(ingress, UART_LINK_KVM_ACK_WRONG_TARGET);
        return;
    }
    if (observerTargetKvmEligible(ingress->target, link, core4) == 0u)
    {
        rejectEvent(ingress, UART_LINK_KVM_ACK_NO_LEASE);
        return;
    }
    if ((ingress->keyId >= 5u) || (ingress->keyState < 1u) || (ingress->keyState > 2u))
    {
        rejectEvent(ingress, UART_LINK_KVM_ACK_BAD_PAYLOAD);
        return;
    }
    if ((g_router.routeAccepted == 0u) || (g_router.leaseValid == 0u))
    {
        rejectEvent(ingress, UART_LINK_KVM_ACK_NO_LEASE);
        return;
    }
    if ((ingress->eventSeq == g_router.completedSeq) &&
        (g_router.completedSeq != 0u))
    {
        setTerminalAck(ingress->eventSeq, UART_LINK_KVM_ACK_DUPLICATE);
        return;
    }
    if ((ingress->eventSeq == 0u) ||
        ((ingress->eventSeq != g_router.expectedSeq) &&
         (eventSeqNewer(ingress->eventSeq, g_router.expectedSeq) == 0u)))
    {
        rejectEvent(ingress, UART_LINK_KVM_ACK_OLD_EVENT);
        return;
    }
    if (ingress->eventSeq != g_router.expectedSeq)
    {
        rejectEvent(ingress, UART_LINK_KVM_ACK_GAP);
        return;
    }
    if (g_router.localEventPending != 0u) return;
    g_router.status.flags &= (uint8_t) ~UART_LINK_KVM_FLAG_ACK_TERMINAL;
    g_router.causalHomeValid = 0u;
    if (ingress->target == UART_LINK_KVM_TARGET_CORE1)
    {
        if ((menuStatus.inputReady == 0u) ||
            (menuKeyRemoteInject(ingress->keyId, ingress->keyState) == 0u))
        {
            completeCurrentEvent(ingress->eventSeq, UART_LINK_KVM_ACK_BUSY,
                menuStatus.state, menuStatus.homeReady);
            return;
        }
        g_router.localEventPending = 1u;
        g_router.localEventSeq = ingress->eventSeq;
        g_router.localEventMenuTick = menuStatus.tickSeq;
        g_router.localKeyId = ingress->keyId;
    }
    else
    {
        observerLinkKvmEvent event;
        memset(&event, 0, sizeof(event));
        event.targetSession = session;
        event.routeSession = ingress->routeSession;
        event.routeEpoch = ingress->routeEpoch;
        event.eventSeq = ingress->eventSeq;
        event.target = ingress->target;
        event.keyId = ingress->keyId;
        event.keyState = (uint8_t) (ingress->keyState - 1u);
        if (ingress->target == UART_LINK_KVM_TARGET_CORE3)
            (void) core3LinkCore1QueueKvmEvent(&event);
        else
            (void) core4LinkCore1QueueKvmEvent(&event);
        g_router.core3EventPending = 1u;
    }
}

static void finishEvents(void)
{
    observerLinkKvmAck ack;
    menuStatusSnapshotStruct menuStatus;
    menuGetStatus(&menuStatus);
    if (g_router.localEventPending != 0u)
    {
        if (menuStatus.tickSeq != g_router.localEventMenuTick)
        {
            uint8_t consumed = menuKeyRemoteTakeConsumed(g_router.localKeyId);
            if (consumed == 0u) menuKeyRemoteRevoke();
            completeCurrentEvent(g_router.localEventSeq,
                consumed ? UART_LINK_KVM_ACK_EXECUTED : UART_LINK_KVM_ACK_UNHANDLED,
                menuStatus.state, menuStatus.homeReady);
            g_router.localEventPending = 0u;
        }
    }
    while (((g_router.target == UART_LINK_KVM_TARGET_CORE3) ?
        core3LinkCore1TakeKvmAck(&ack) : core4LinkCore1TakeKvmAck(&ack)) != 0u)
    {
        if ((ack.targetSession == g_router.status.targetSession) &&
            (ack.routeSession == g_router.status.routeSession) &&
            (ack.routeEpoch == g_router.status.routeEpoch) &&
            (ack.eventSeq == g_router.expectedSeq) &&
            (g_router.core3EventPending != 0u))
        {
            uint8_t result = mapCore3Result(ack.result, ack.flags);
            uint8_t ackValid = 1u;
            uint32_t requiredExpected = g_router.expectedSeq;
            if ((result == UART_LINK_KVM_ACK_EXECUTED) ||
                (result == UART_LINK_KVM_ACK_UNHANDLED) ||
                (result == UART_LINK_KVM_ACK_DUPLICATE))
                requiredExpected = nextEventSeq(requiredExpected);
            if (ack.expectedSeq != requiredExpected)
            {
                result = UART_LINK_KVM_ACK_BAD_PAYLOAD;
                requiredExpected = g_router.expectedSeq;
                ackValid = 0u;
            }
            setTerminalAck(ack.eventSeq, result);
            g_router.expectedSeq = requiredExpected;
            g_router.core3EventPending = 0u;
            g_router.causalHomeValid = ackValid;
            if (ackValid != 0u)
            {
                g_router.causalHome = (uint8_t) (
                    (ack.flags & OBSERVER_LINK_KVM_ACK_FLAG_HOME_READY) != 0u);
                g_router.causalMenuState = ack.menuState;
            }
        }
    }
}

static uint8_t updateBaseSnapshot(uint32_t tickMs)
{
    keyEventToMenuStruct next;

    if (coreDataTryReadKeyEvent(&next) != 0u)
    {
        g_router.baseSnapshot = next;
        g_router.baseLastGoodTickMs = tickMs;
        g_router.baseSnapshotAgeMs = 0u;
        g_router.baseSnapshotValid = 1u;
    }
    else if ((g_router.baseSnapshotValid == 0u) ||
        ((uint32_t) (tickMs - g_router.baseLastGoodTickMs) >=
         CORE1_KVM_BASE_READ_TIMEOUT_MS))
    {
        memset(&g_router.baseSnapshot, 0, sizeof(g_router.baseSnapshot));
        g_router.baseSnapshotAgeMs = 0xFFFFu;
        g_router.baseSnapshotValid = 0u;
    }
    else
    {
        uint32_t age = (uint32_t) (tickMs - g_router.baseLastGoodTickMs);
        g_router.baseSnapshotAgeMs = (age > 0xFFFFu) ? 0xFFFFu :
            (uint16_t) age;
    }
    return g_router.baseSnapshotValid;
}

static void publishStatus(uint32_t tickMs, const core3LinkCore1Status *link,
    const core4LinkCore1Status *core4)
{
    observerLinkKvmMenuStatus core3Menu;
    uint32_t core3Age = UINT32_MAX;
    const keyEventToMenuStruct *base = &g_router.baseSnapshot;
    menuStatusSnapshotStruct menuStatus;
    uint8_t core1Home;
    uint8_t observerMenuAvailable = 0u;
    uint8_t observerEligible = observerTargetKvmEligible(
        g_router.target, link, core4);
    menuGetStatus(&menuStatus);
    core1Home = menuStatus.homeReady;
    uint8_t useCausal = (uint8_t) (
        ((g_router.status.flags & UART_LINK_KVM_FLAG_ACK_TERMINAL) != 0u) &&
        (g_router.causalHomeValid != 0u));

    if ((useCausal != 0u) &&
        (g_router.target == UART_LINK_KVM_TARGET_CORE1) &&
        (menuStatus.tickSeq != g_router.causalMenuTick))
    {
        g_router.causalHomeValid = 0u;
        useCausal = 0u;
    }

    g_router.status.magic = CORE1_DATA_READY_MAGIC;
    g_router.status.target = g_router.target;
    g_router.status.activeTarget = UART_LINK_KVM_TARGET_NONE;
    g_router.status.targetSession = targetSession(g_router.target, link, core4);
    g_router.status.menuStates = (uint8_t) (menuStatus.state & 0x0Fu);
    g_router.status.paramTargetMask = 0x02u;
    if (link->online && link->protocolCompatible &&
        ((link->peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) != 0u))
        g_router.status.paramTargetMask |= 0x08u;
    if (core4->online && core4->protocolCompatible &&
        ((core4->peerCapabilities & OBSERVER_LINK_CAP_PARAM_SYNC) != 0u))
        g_router.status.paramTargetMask |= 0x10u;
    g_router.status.flags &= UART_LINK_KVM_FLAG_ACK_TERMINAL | UART_LINK_KVM_FLAG_PEER_RESTART;
    if ((g_router.baseSnapshotValid != 0u) &&
        (base->ready == CORE1_DATA_READY_MAGIC) && (base->linkUp != 0u))
    {
        g_router.status.flags |= UART_LINK_KVM_FLAG_CORE1_VALID;
        if (((useCausal != 0u) && (g_router.target == UART_LINK_KVM_TARGET_CORE1))
                ? g_router.causalHome : core1Home)
            g_router.status.flags |= UART_LINK_KVM_FLAG_CORE1_HOME;
    }
    if ((observerEligible != 0u) && (g_router.leaseValid != 0u) &&
        ((g_router.target == UART_LINK_KVM_TARGET_CORE3) ||
         (g_router.target == UART_LINK_KVM_TARGET_CORE4)))
    {
        observerMenuAvailable = (g_router.target == UART_LINK_KVM_TARGET_CORE4) ?
            core4LinkCore1GetKvmMenuStatus(&core3Menu, tickMs, &core3Age) :
            core3LinkCore1GetKvmMenuStatus(&core3Menu, tickMs, &core3Age);
    }
    if ((observerMenuAvailable != 0u) &&
        (core3Age < CORE1_KVM_CORE3_FRESH_MS) &&
        (core3Menu.targetSession == ((g_router.target == UART_LINK_KVM_TARGET_CORE4) ?
            core4->peerSession : link->peerSession)) &&
        (core3Menu.routeSession == g_router.status.routeSession) &&
        (core3Menu.routeEpoch == g_router.status.routeEpoch) &&
        (core3Menu.target == g_router.target) &&
        ((core3Menu.flags & OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID) != 0u) &&
        (eventSeqReached(core3Menu.lastEventSeq, g_router.completedSeq) ||
         ((useCausal != 0u) && ((g_router.target == UART_LINK_KVM_TARGET_CORE3) ||
                                (g_router.target == UART_LINK_KVM_TARGET_CORE4)))))
    {
        uint8_t core3State;
        if (((g_router.target == UART_LINK_KVM_TARGET_CORE3) ||
             (g_router.target == UART_LINK_KVM_TARGET_CORE4)) &&
            (g_router.completedSeq != 0u) &&
            eventSeqReached(core3Menu.lastEventSeq,
                g_router.completedSeq))
        {
            g_router.causalHomeValid = 0u;
            useCausal = 0u;
        }
        if (((g_router.target == UART_LINK_KVM_TARGET_CORE3) ||
             (g_router.target == UART_LINK_KVM_TARGET_CORE4)) &&
            (g_router.leaseValid != 0u))
        {
            g_router.routeAccepted = 1u;
            g_router.core3ControlPending = 0u;
        }
        g_router.status.flags |= UART_LINK_KVM_FLAG_CORE3_VALID;
        if (((useCausal != 0u) && ((g_router.target == UART_LINK_KVM_TARGET_CORE3) ||
                                  (g_router.target == UART_LINK_KVM_TARGET_CORE4)))
                ? g_router.causalHome
                : ((core3Menu.flags & OBSERVER_LINK_KVM_MENU_FLAG_HOME_READY) != 0u))
            g_router.status.flags |= UART_LINK_KVM_FLAG_CORE3_HOME;
        core3State = ((useCausal != 0u) &&
            ((g_router.target == UART_LINK_KVM_TARGET_CORE3) ||
             (g_router.target == UART_LINK_KVM_TARGET_CORE4)))
                ? g_router.causalMenuState : core3Menu.menuState;
        g_router.status.menuStates |= (uint8_t) ((core3State & 0x0Fu) << 4);
    }
    g_router.status.activeTarget = inputOwner();
    publishDisplayState();
    if (g_router.routeAccepted != 0u) g_router.status.flags |= UART_LINK_KVM_FLAG_ROUTE_ACCEPTED;
    if (g_router.leaseValid != 0u) g_router.status.flags |= UART_LINK_KVM_FLAG_LEASE_VALID;
    g_router.status.core3AgeMs = (core3Age > 0xFFFFu) ? 0xFFFFu : (uint16_t) core3Age;
    coreDataWriteKvmStatus(&g_router.status);
}

void core1KvmRouterInit(uint32_t tickMs)
{
    core3LinkCore1Status link;
    core4LinkCore1Status core4;
    (void) tickMs;
    memset(&g_router, 0, sizeof(g_router));
    core3LinkCore1GetStatus(&link);
    core4LinkCore1GetStatus(&core4);
    g_router.status.routerSession = (link.localSession ^ 0x4B564D31u) | 1u;
    g_router.status.targetSession = g_router.status.routerSession;
    g_router.status.target = UART_LINK_KVM_TARGET_CORE0;
    g_router.status.activeTarget = UART_LINK_KVM_TARGET_NONE;
    publishDisplayState();
    g_router.expectedSeq = 1u;
    g_router.target = UART_LINK_KVM_TARGET_CORE0;
    g_router.lastPeerSession = link.peerSession;
    g_router.lastCore4PeerSession = core4.peerSession;
    g_router.status.magic = CORE1_DATA_READY_MAGIC;
    coreDataWriteKvmStatus(&g_router.status);
}

void core1KvmRouterIngress(uint32_t tickMs)
{
    core1KvmIngressStruct ingress;
    core3LinkCore1Status link;
    core4LinkCore1Status core4;
    const keyEventToMenuStruct *base;
    uint8_t baseValid;

    core3LinkCore1GetStatus(&link);
    core4LinkCore1GetStatus(&core4);
    if (link.peerSession != g_router.lastPeerSession)
    {
        if ((g_router.lastPeerSession != 0u) &&
            (g_router.target == UART_LINK_KVM_TARGET_CORE3))
        {
            cancelPendingEvent(UART_LINK_KVM_ACK_PEER_RESTART);
            g_router.routeAccepted = 0u;
            g_router.leaseValid = 0u;
            g_router.core3ControlPending = 0u;
            g_router.status.flags |= UART_LINK_KVM_FLAG_PEER_RESTART;
        }
        g_router.lastPeerSession = link.peerSession;
    }
    if (core4.peerSession != g_router.lastCore4PeerSession)
    {
        if ((g_router.lastCore4PeerSession != 0u) &&
            (g_router.target == UART_LINK_KVM_TARGET_CORE4))
        {
            cancelPendingEvent(UART_LINK_KVM_ACK_PEER_RESTART);
            g_router.routeAccepted = 0u;
            g_router.leaseValid = 0u;
            g_router.core3ControlPending = 0u;
            g_router.status.flags |= UART_LINK_KVM_FLAG_PEER_RESTART;
        }
        g_router.lastCore4PeerSession = core4.peerSession;
    }
    baseValid = updateBaseSnapshot(tickMs);
    base = &g_router.baseSnapshot;
    if ((baseValid != 0u) && (base->ready == CORE1_DATA_READY_MAGIC))
    {
        g_router.upstreamControlActive = base->controlActive;
        if (base->linkUp == 0u)
        {
            cancelPendingEvent(UART_LINK_KVM_ACK_NO_LEASE);
            g_router.routeAccepted = 0u;
            g_router.leaseValid = 0u;
            g_router.core3ControlPending = 0u;
        }
    }
    else if (baseValid == 0u)
    {
        cancelPendingEvent(UART_LINK_KVM_ACK_NO_LEASE);
        g_router.routeAccepted = 0u;
        g_router.leaseValid = 0u;
        g_router.core3ControlPending = 0u;
    }
    if ((g_router.leaseValid != 0u) && deadlineReached(tickMs, g_router.leaseDeadlineMs))
    {
        cancelPendingEvent(UART_LINK_KVM_ACK_NO_LEASE);
        g_router.leaseValid = 0u;
        g_router.routeAccepted = 0u;
        g_router.core3ControlPending = 0u;
    }
    enforceActiveObserverEligibility(&link, &core4);
    coreDataReadKvmIngress(&ingress);
    if ((ingress.magic == CORE1_DATA_READY_MAGIC) &&
        (ingress.updateSeq != g_router.lastIngressSeq))
    {
        g_router.lastIngressSeq = ingress.updateSeq;
        if ((ingress.flags & CORE1_KVM_INGRESS_CONTROL_VALID) != 0u)
            applyControl(&ingress, &link, &core4, tickMs);
        if (((ingress.flags & CORE1_KVM_INGRESS_EVENT_VALID) != 0u) &&
            ((ingress.eventSeq != g_router.lastIngressEventSeq) ||
             ((ingress.flags & CORE1_KVM_INGRESS_EVENT_EDGE) != 0u)))
        {
            g_router.lastIngressEventSeq = ingress.eventSeq;
            applyEvent(&ingress, &link, &core4);
        }
    }
    menuKeyRemoteSetLinkState(
        (uint8_t) ((baseValid != 0u) &&
            (base->ready == CORE1_DATA_READY_MAGIC) && (base->linkUp != 0u)),
        (uint8_t) (inputOwner() == UART_LINK_KVM_TARGET_CORE1),
        (baseValid != 0u) ? base->core2LinkLost : 1u);
}

void core1KvmRouterFinalize(uint32_t tickMs)
{
    core3LinkCore1Status link;
    core4LinkCore1Status core4;

    core3LinkCore1GetStatus(&link);
    core4LinkCore1GetStatus(&core4);
    enforceActiveObserverEligibility(&link, &core4);
    finishEvents();
    publishStatus(tickMs, &link, &core4);
    g_router.snapshotSeq++;
}

void core1KvmRouterGetSnapshot(core1KvmRouterSnapshot *out)
{
    if (out == 0) return;
    out->seq = g_router.snapshotSeq;
    out->routeSession = g_router.status.routeSession;
    out->routeEpoch = g_router.status.routeEpoch;
    out->targetSession = g_router.status.targetSession;
    out->core3AgeMs = g_router.status.core3AgeMs;
    out->desiredTarget = g_router.target;
    out->inputOwner = inputOwner();
    out->routeAccepted = g_router.routeAccepted;
    out->leaseValid = g_router.leaseValid;
    out->core1Valid = (uint8_t) ((g_router.status.flags & UART_LINK_KVM_FLAG_CORE1_VALID) != 0u);
    out->core3Valid = (uint8_t) ((g_router.status.flags & UART_LINK_KVM_FLAG_CORE3_VALID) != 0u);
    out->eventPending = (uint8_t) ((g_router.localEventPending != 0u) ||
        (g_router.core3EventPending != 0u) || (g_router.core3ControlPending != 0u));
    out->ackResult = g_router.status.ackResult;
    out->valid = 1u;
}

void core1KvmRouterGetSystemFacts(core1SystemFactsSnapshot *out)
{
    const keyEventToMenuStruct *base;
    if (out == 0) return;
    memset(out, 0, sizeof(*out));
    if (g_router.baseSnapshotValid == 0u) return;
    base = &g_router.baseSnapshot;
    out->ready = (uint8_t) (base->ready == CORE1_DATA_READY_MAGIC);
    out->linkUp = base->linkUp;
    out->core0StatusValid = base->core0StatusValid;
    out->core2LinkLost = base->core2LinkLost;
    out->core0SafetyState = base->core0SafetyState;
    out->core0StatusFlags = base->core0StatusFlags;
    out->core0RgbIntent = base->core0RgbIntent;
    out->core0SystemMode = base->core0SystemMode;
    out->core0AltReached = base->core0AltReached;
    out->baseAgeMs = g_router.baseSnapshotAgeMs;
}

uint8_t core1KvmRouterGetDisplayStateIsr(void)
{
    return g_displayState;
}
