#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "observerKvmBindingGuard.h"

#if defined(TEST_CORE4_KVM)
#include "../../core4_cyt4bb7/project/code/comm/core4KvmCore4.c"
#define TEST_KVM_INIT              core4KvmCore4Init
#define TEST_KVM_APPLY_CONTROL     core4KvmCore4ApplyControl
#define TEST_KVM_APPLY_EVENT       core4KvmCore4ApplyEvent
#define TEST_KVM_COMPLETE_EVENT    core4KvmCore4CompleteEvent
#define TEST_KVM_TAKE_ACK          core4KvmCore4TakeAck
#define TEST_KVM_REVOKE            core4KvmCore4Revoke
#define TEST_KVM_TARGET            OBSERVER_LINK_KVM_TARGET_CORE4
#define TEST_KVM_MAX_LEASE_MS      CORE4_KVM_MAX_LEASE_MS
#define TEST_KVM_LABEL             "core4"
#else
#include "../../core3_cyt4bb7/project/code/comm/core3KvmCore3.c"
#define TEST_KVM_INIT              core3KvmCore3Init
#define TEST_KVM_APPLY_CONTROL     core3KvmCore3ApplyControl
#define TEST_KVM_APPLY_EVENT       core3KvmCore3ApplyEvent
#define TEST_KVM_COMPLETE_EVENT    core3KvmCore3CompleteEvent
#define TEST_KVM_TAKE_ACK          core3KvmCore3TakeAck
#define TEST_KVM_REVOKE            core3KvmCore3Revoke
#define TEST_KVM_TARGET            OBSERVER_LINK_KVM_TARGET_CORE3
#define TEST_KVM_MAX_LEASE_MS      CORE3_KVM_MAX_LEASE_MS
#define TEST_KVM_LABEL             "core3"
#endif

int main(void)
{
    observerLinkKvmControl control;
    observerLinkKvmEvent event;
    observerLinkKvmAck ack;

    TEST_KVM_INIT(5u);
    memset(&control, 0, sizeof(control));
    control.targetSession = 5u;
    control.routeSession = 7u;
    control.routeEpoch = 8u;
    control.leaseMs = TEST_KVM_MAX_LEASE_MS;
    control.target = TEST_KVM_TARGET;
    assert(TEST_KVM_APPLY_CONTROL(&control, 0u) == 1u);

    g_kvm.publicStatus.expectedSeq = UINT32_MAX;
    memset(&event, 0, sizeof(event));
    event.targetSession = 5u;
    event.routeSession = 7u;
    event.routeEpoch = 8u;
    event.eventSeq = UINT32_MAX;
    event.target = TEST_KVM_TARGET;
    event.keyId = 1u;
    assert(TEST_KVM_APPLY_EVENT(&event, 1u) == 1u);
    assert(TEST_KVM_COMPLETE_EVENT(OBSERVER_LINK_KVM_RESULT_EXECUTED,
        0u, 1u, 0u, 0u, 1u) == 1u);
    assert(g_kvm.publicStatus.expectedSeq == 1u);
    assert(TEST_KVM_TAKE_ACK(&ack) == 1u && ack.expectedSeq == 1u);

    /* 完成后的同一事件必须返回缓存ACK，不能再次交付菜单。 */
    assert(TEST_KVM_APPLY_EVENT(&event, 2u) == 1u);
    assert(TEST_KVM_TAKE_ACK(&ack) == 1u);
    assert((ack.flags & OBSERVER_LINK_KVM_ACK_FLAG_DUPLICATE) != 0u);
    assert(ack.eventSeq == UINT32_MAX && ack.expectedSeq == 1u);

    event.eventSeq = 0u;
    assert(TEST_KVM_APPLY_EVENT(&event, 3u) == 1u);
    assert(TEST_KVM_TAKE_ACK(&ack) == 1u);
    assert(ack.result == OBSERVER_LINK_KVM_RESULT_OLD_SEQ);

    event.eventSeq = 2u;
    assert(TEST_KVM_APPLY_EVENT(&event, 4u) == 1u);
    assert(TEST_KVM_TAKE_ACK(&ack) == 1u);
    assert(ack.result == OBSERVER_LINK_KVM_RESULT_GAP);

    /* route/epoch变化必须把expectedSeq和完成ACK身份重置到新route。 */
    control.routeEpoch++;
    assert(TEST_KVM_APPLY_CONTROL(&control, 5u) == 1u);
    assert(g_kvm.publicStatus.expectedSeq == 1u);
    event.routeEpoch = control.routeEpoch;
    event.eventSeq = 1u;
    assert(TEST_KVM_APPLY_EVENT(&event, 6u) == 1u);
    assert(TEST_KVM_COMPLETE_EVENT(OBSERVER_LINK_KVM_RESULT_EXECUTED,
        0u, 1u, 0u, 0u, 6u) == 1u);
    assert(TEST_KVM_TAKE_ACK(&ack) == 1u);
    assert(ack.eventSeq == 1u && ack.expectedSeq == 2u);

    /* 同ownerSession冷重绑可能跳过中间offline快照；bindingEpoch仍必须
     * 形成运行态KVM边界并撤销route、expectedSeq、完成ACK和在途事件。 */
    {
        observerKvmBindingGuard guard;
        observerKvmBindingAction action;
        observerKvmBindingGuardInit(&guard);
        assert(observerKvmBindingGuardObserve(&guard, 77u, 1u) ==
            OBSERVER_KVM_BINDING_INITIAL);
        assert(observerKvmBindingGuardObserve(&guard, 77u, 1u) ==
            OBSERVER_KVM_BINDING_UNCHANGED);
        event.eventSeq = 2u;
        assert(TEST_KVM_APPLY_EVENT(&event, 7u) == 1u);
        assert(g_kvm.publicStatus.eventPending == 1u);
        action = observerKvmBindingGuardObserve(&guard, 77u, 2u);
        assert(action == OBSERVER_KVM_BINDING_REBOUND);
        if (action == OBSERVER_KVM_BINDING_REBOUND) TEST_KVM_REVOKE();
        assert(g_kvm.publicStatus.routeSession == 0u);
        assert(g_kvm.publicStatus.routeEpoch == 0u);
        assert(g_kvm.publicStatus.leaseValid == 0u);
        assert(g_kvm.publicStatus.eventPending == 0u);
        assert(g_kvm.publicStatus.expectedSeq == 1u);
        assert(TEST_KVM_TAKE_ACK(&ack) == 0u);
    }

    printf("kvm_sequence_wrap_test (%s): PASS\n", TEST_KVM_LABEL);
    return 0;
}
