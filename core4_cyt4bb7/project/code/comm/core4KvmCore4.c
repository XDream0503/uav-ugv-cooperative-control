#include "core4KvmCore4.h"

#include <stddef.h>
#include <string.h>

#define CORE4_KVM_KEY_COUNT       (5u)
#define CORE4_KVM_KEY_STATE_COUNT (2u)
#define CORE4_KVM_KEY1            (0u)
#define CORE4_KVM_LONG_PRESS      (1u)
#define CORE4_KVM_ACTION_SAVE     (1u)

typedef struct
{
    core4KvmCore4Status publicStatus;
    observerLinkKvmEvent event;
    observerLinkKvmAck ack;
    observerLinkKvmAck completedAck;
    uint32_t lastEventSeq;
    uint32_t screenRevision;
    uint8_t ackReady;
    uint8_t completedAckValid;
    uint8_t menuState;
    uint8_t menuFlags;
    uint8_t lastAckResult;
} core4KvmState;

static core4KvmState g_kvm;

static uint8_t deadlineReached(uint32_t nowMs, uint32_t deadlineMs)
{
    return (uint8_t) (((int32_t) (nowMs - deadlineMs)) >= 0);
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

static uint8_t routeMatchesEvent(const observerLinkKvmEvent *event)
{
    return (uint8_t) ((event->routeSession == g_kvm.publicStatus.routeSession) &&
        (event->routeEpoch == g_kvm.publicStatus.routeEpoch));
}

static uint8_t sameCompletedEvent(const observerLinkKvmEvent *event)
{
    return (uint8_t) ((g_kvm.completedAckValid != 0u) &&
        (event->targetSession == g_kvm.completedAck.targetSession) &&
        (event->routeSession == g_kvm.completedAck.routeSession) &&
        (event->routeEpoch == g_kvm.completedAck.routeEpoch) &&
        (event->eventSeq == g_kvm.completedAck.eventSeq) &&
        (event->target == g_kvm.completedAck.target));
}

static void updatePublicPending(void)
{
    g_kvm.publicStatus.ackPending = g_kvm.ackReady;
}

static void prepareAck(const observerLinkKvmEvent *event, uint8_t result)
{
    memset(&g_kvm.ack, 0, sizeof(g_kvm.ack));
    g_kvm.ack.targetSession = g_kvm.publicStatus.localSession;
    g_kvm.ack.routeSession = event->routeSession;
    g_kvm.ack.routeEpoch = event->routeEpoch;
    g_kvm.ack.eventSeq = event->eventSeq;
    g_kvm.ack.expectedSeq = g_kvm.publicStatus.expectedSeq;
    g_kvm.ack.target = event->target;
    g_kvm.ack.result = result;
    g_kvm.ack.menuState = g_kvm.menuState;
    g_kvm.ackReady = 1u;
    updatePublicPending();
}

static void clearRouteState(void)
{
    g_kvm.publicStatus.expectedSeq = 1u;
    g_kvm.publicStatus.eventPending = 0u;
    g_kvm.ackReady = 0u;
    g_kvm.completedAckValid = 0u;
    g_kvm.lastEventSeq = 0u;
    g_kvm.lastAckResult = OBSERVER_LINK_KVM_RESULT_NONE;
    updatePublicPending();
}

void core4KvmCore4Init(uint32_t localSession)
{
    memset(&g_kvm, 0, sizeof(g_kvm));
    g_kvm.publicStatus.localSession = localSession;
    g_kvm.publicStatus.expectedSeq = 1u;
}

void core4KvmCore4Poll(uint32_t tickMs)
{
    if ((g_kvm.publicStatus.leaseValid != 0u) &&
        (deadlineReached(tickMs, g_kvm.publicStatus.leaseDeadlineMs) != 0u))
    {
        g_kvm.publicStatus.leaseValid = 0u;
        g_kvm.menuFlags &= (uint8_t) ~OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID;
    }
}

void core4KvmCore4Revoke(void)
{
    g_kvm.publicStatus.routeSession = 0u;
    g_kvm.publicStatus.routeEpoch = 0u;
    g_kvm.publicStatus.leaseDeadlineMs = 0u;
    g_kvm.publicStatus.leaseValid = 0u;
    g_kvm.menuFlags &= (uint8_t) ~OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID;
    clearRouteState();
}

uint8_t core4KvmCore4ApplyControl(const observerLinkKvmControl *control, uint32_t tickMs)
{
    uint8_t routeChanged;
    if ((control == NULL) ||
        (control->targetSession != g_kvm.publicStatus.localSession) ||
        (control->target != OBSERVER_LINK_KVM_TARGET_CORE4) ||
        (control->leaseMs == 0u) ||
        (control->leaseMs > CORE4_KVM_MAX_LEASE_MS))
    {
        return 0u;
    }
    routeChanged = (uint8_t) ((control->routeSession != g_kvm.publicStatus.routeSession) ||
        (control->routeEpoch != g_kvm.publicStatus.routeEpoch));
    g_kvm.publicStatus.routeSession = control->routeSession;
    g_kvm.publicStatus.routeEpoch = control->routeEpoch;
    if (routeChanged != 0u)
    {
        clearRouteState();
    }
    g_kvm.publicStatus.leaseDeadlineMs = tickMs + control->leaseMs;
    g_kvm.publicStatus.leaseValid = 1u;
    g_kvm.menuFlags |= OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID;
    return 1u;
}

uint8_t core4KvmCore4ApplyEvent(const observerLinkKvmEvent *event, uint32_t tickMs)
{
    if (event == NULL)
    {
        return 0u;
    }
    core4KvmCore4Poll(tickMs);
    if ((g_kvm.publicStatus.eventPending != 0u) || (g_kvm.ackReady != 0u))
    {
        return 0u;
    }
    if (event->targetSession != g_kvm.publicStatus.localSession)
    {
        prepareAck(event, OBSERVER_LINK_KVM_RESULT_BAD_PAYLOAD);
        return 1u;
    }
    if (event->target != OBSERVER_LINK_KVM_TARGET_CORE4)
    {
        prepareAck(event, OBSERVER_LINK_KVM_RESULT_WRONG_TARGET);
        return 1u;
    }
    if ((g_kvm.publicStatus.routeSession != 0u) && (routeMatchesEvent(event) == 0u))
    {
        prepareAck(event, OBSERVER_LINK_KVM_RESULT_STALE_EPOCH);
        return 1u;
    }
    if ((event->keyId >= CORE4_KVM_KEY_COUNT) ||
        (event->keyState >= CORE4_KVM_KEY_STATE_COUNT) ||
        (event->flags != 0u))
    {
        prepareAck(event, OBSERVER_LINK_KVM_RESULT_BAD_PAYLOAD);
        return 1u;
    }
    if (sameCompletedEvent(event) != 0u)
    {
        g_kvm.ack = g_kvm.completedAck;
        g_kvm.ack.flags |= OBSERVER_LINK_KVM_ACK_FLAG_DUPLICATE;
        g_kvm.ackReady = 1u;
        updatePublicPending();
        return 1u;
    }
    if (g_kvm.publicStatus.leaseValid == 0u)
    {
        prepareAck(event, OBSERVER_LINK_KVM_RESULT_NO_LEASE);
        return 1u;
    }
    if ((event->eventSeq == 0u) ||
        ((event->eventSeq != g_kvm.publicStatus.expectedSeq) &&
         (eventSeqNewer(event->eventSeq, g_kvm.publicStatus.expectedSeq) == 0u)))
    {
        prepareAck(event, OBSERVER_LINK_KVM_RESULT_OLD_SEQ);
        return 1u;
    }
    if (event->eventSeq != g_kvm.publicStatus.expectedSeq)
    {
        prepareAck(event, OBSERVER_LINK_KVM_RESULT_GAP);
        return 1u;
    }
    g_kvm.event = *event;
    g_kvm.publicStatus.eventPending = 1u;
    return 1u;
}

uint8_t core4KvmCore4TakeEvent(observerLinkKvmEvent *event)
{
    if ((event == NULL) || (g_kvm.publicStatus.eventPending == 0u))
    {
        return 0u;
    }
    *event = g_kvm.event;
    return 1u;
}

uint8_t core4KvmCore4CompleteEvent(uint8_t result, uint8_t menuState,
    uint8_t homeReady, uint8_t action, uint8_t actionOk,
    uint32_t screenRevision)
{
    if (g_kvm.publicStatus.eventPending == 0u)
    {
        return 0u;
    }
    g_kvm.menuState = menuState;
    g_kvm.screenRevision = screenRevision;
    prepareAck(&g_kvm.event, result);
    if (homeReady != 0u)
    {
        g_kvm.ack.flags |= OBSERVER_LINK_KVM_ACK_FLAG_HOME_READY;
    }
    if (actionOk != 0u)
    {
        g_kvm.ack.flags |= OBSERVER_LINK_KVM_ACK_FLAG_ACTION_OK;
    }
    if (action == CORE4_KVM_ACTION_SAVE)
    {
        g_kvm.ack.flags |= OBSERVER_LINK_KVM_ACK_FLAG_ACTION_SAVE;
    }
    g_kvm.publicStatus.expectedSeq = nextEventSeq(g_kvm.publicStatus.expectedSeq);
    g_kvm.ack.expectedSeq = g_kvm.publicStatus.expectedSeq;
    g_kvm.publicStatus.eventPending = 0u;
    g_kvm.completedAck = g_kvm.ack;
    g_kvm.completedAckValid = 1u;
    g_kvm.lastEventSeq = g_kvm.event.eventSeq;
    g_kvm.lastAckResult = result;
    return 1u;
}

uint8_t core4KvmCore4TakeAck(observerLinkKvmAck *ack)
{
    if ((ack == NULL) || (g_kvm.ackReady == 0u))
    {
        return 0u;
    }
    *ack = g_kvm.ack;
    g_kvm.ackReady = 0u;
    updatePublicPending();
    return 1u;
}

void core4KvmCore4UpdateMenu(uint8_t menuState, uint8_t homeReady,
    uint8_t action, uint8_t actionOk, uint8_t feedbackActive,
    uint32_t screenRevision)
{
    uint8_t flags = 0u;
    g_kvm.menuState = menuState;
    g_kvm.screenRevision = screenRevision;
    if (homeReady != 0u)
    {
        flags |= OBSERVER_LINK_KVM_MENU_FLAG_HOME_READY;
    }
    if (feedbackActive != 0u)
    {
        flags |= OBSERVER_LINK_KVM_MENU_FLAG_FEEDBACK_ACTIVE;
    }
    if (g_kvm.publicStatus.leaseValid != 0u)
    {
        flags |= OBSERVER_LINK_KVM_MENU_FLAG_LEASE_VALID;
    }
    if (actionOk != 0u)
    {
        flags |= OBSERVER_LINK_KVM_MENU_FLAG_ACTION_OK;
    }
    if (action == CORE4_KVM_ACTION_SAVE)
    {
        flags |= OBSERVER_LINK_KVM_MENU_FLAG_ACTION_SAVE;
    }
    g_kvm.menuFlags = flags;
}

void core4KvmCore4GetMenuStatus(observerLinkKvmMenuStatus *status)
{
    if (status == NULL)
    {
        return;
    }
    memset(status, 0, sizeof(*status));
    status->targetSession = g_kvm.publicStatus.localSession;
    status->routeSession = g_kvm.publicStatus.routeSession;
    status->routeEpoch = g_kvm.publicStatus.routeEpoch;
    status->lastEventSeq = g_kvm.lastEventSeq;
    status->screenRevision = g_kvm.screenRevision;
    status->target = OBSERVER_LINK_KVM_TARGET_CORE4;
    status->menuState = g_kvm.menuState;
    status->flags = g_kvm.menuFlags;
    status->lastAckResult = g_kvm.lastAckResult;
}

void core4KvmCore4GetStatus(core4KvmCore4Status *status)
{
    if (status != NULL)
    {
        *status = g_kvm.publicStatus;
    }
}
