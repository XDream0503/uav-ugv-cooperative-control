from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


runtime3 = read("core3_cyt4bb7/project/code/app/core3Runtime.c")
runtime = read("core4_cyt4bb7/project/code/app/core4Runtime.c")
pipeline = read("core4_cyt4bb7/project/code/app/core4VisionPipeline.c")
proxy = read("core4_cyt4bb7/project/code/comm/core4LinkProxy.c")
shared = read("core4_cyt4bb7/project/code/comm/core4CoreDataTransfer.h")
shared3 = read("core3_cyt4bb7/project/code/comm/core3CoreDataTransfer.h")
link_loop = read("core4_cyt4bb7/project/code/app/core0Loop.c")
physical = read("core4_cyt4bb7/project/code/comm/core4LinkCore4.c")
core1_isr = read("core1_cyt4bb7/project/user/cm7_1_isr.c")
core3_isr = read("core3_cyt4bb7/project/user/cm7_0_isr.c")
core4_isr = read("core4_cyt4bb7/project/user/cm7_0_isr.c")
endpoint = read("core1_cyt4bb7/project/code/comm/observerLinkCore1Endpoint.c")
physical3 = read("core3_cyt4bb7/project/code/comm/core3LinkCore3.c")
binding_guard3 = read("core3_cyt4bb7/project/code/app/observerKvmBindingGuard.c")
binding_guard4 = read("core4_cyt4bb7/project/code/app/observerKvmBindingGuard.c")
binding_guard_h3 = read("core3_cyt4bb7/project/code/app/observerKvmBindingGuard.h")
binding_guard_h4 = read("core4_cyt4bb7/project/code/app/observerKvmBindingGuard.h")
assert binding_guard3 == binding_guard4
assert binding_guard_h3 == binding_guard_h4


def assert_owner_session_fence(core: int, loop: str, link_proxy: str, runtime_source: str) -> None:
    prefix = f"core{core}"
    owner_edge = loop[loop.index("status.ownerSession != g_linkShared.status.ownerSession") :]
    owner_edge = owner_edge[: owner_edge.index("g_linkShared.status = status;")]
    assert "clearSessionPending();" in owner_edge
    assert f"{prefix}CoreDataResetIngress(g_linkShared.bootGeneration);" in owner_edge
    assert f"{prefix}CoreDataSyncEgressConsumer(g_visionGeneration);" in owner_edge
    assert "status.bindingEpoch != g_linkShared.status.bindingEpoch" in owner_edge

    proxy_edge = link_proxy[link_proxy.index("else if (bindingChanged != 0u)") :]
    proxy_edge = proxy_edge[: proxy_edge.index("g_link = incoming;")]
    assert f"{prefix}CoreDataSyncIngressConsumer(incoming.bootGeneration);" in proxy_edge
    assert f"{prefix}CoreDataResetEgress(g_vision.bootGeneration);" not in proxy_edge
    assert "clearKvmQueues();" in proxy_edge
    assert "g_vision.appliedOwnerSession = 0u;" in proxy_edge

    # owner只改变协议所有权，不改变cm7_1 producer generation。cm7_0已把tail同步到旧head；
    # 此处若把同代head重置为0，uint32_t(head-tail)会下溢并让队列永久判满。
    assert f"{prefix}CoreDataSyncEgressConsumer" not in proxy_edge

    old_head = 3
    consumer_tail = old_head
    monotonic_head = old_head
    assert ((monotonic_head - consumer_tail) & 0xFFFFFFFF) == 0
    reset_head = 0
    assert ((reset_head - consumer_tail) & 0xFFFFFFFF) > 4

    # 清队列后仍提交新owner+bindingEpoch快照，Runtime必须在未采到中间offline
    # 时也能以epoch边沿撤销旧route与在途事件。
    assert link_proxy.index("else if (bindingChanged != 0u)") < link_proxy.index("g_link = incoming;")
    runtime_edge = runtime_source[runtime_source.index("observerKvmBindingGuardObserve") :]
    runtime_edge = runtime_edge[: runtime_edge.index(f"{prefix}KvmCore{core}Poll")]
    assert "linkStatus.ownerSession, linkStatus.bindingEpoch" in runtime_edge
    assert "bindingAction == OBSERVER_KVM_BINDING_REBOUND" in runtime_edge
    assert f"{prefix}KvmCore{core}Revoke();" in runtime_edge
    assert f"{prefix}RuntimeClearKvmPending();" in runtime_edge

    applied = link_proxy[link_proxy.index(f"uint8_t {prefix}LinkCore{core}MarkConfigApplied") :]
    assert "g_link.appliedConsumedSeq != g_vision.appliedSeq" in applied
    assert "g_vision.appliedOwnerSession == ownerSession" in applied


def applied_publish_allowed(seq: int, consumed: int, pending_owner: int, new_owner: int) -> bool:
    return seq == 0 or consumed == seq or pending_owner != new_owner


loop3 = read("core3_cyt4bb7/project/code/app/core0Loop.c")
proxy3 = read("core3_cyt4bb7/project/code/comm/core3LinkProxy.c")
assert_owner_session_fence(3, loop3, proxy3, runtime3)
assert_owner_session_fence(4, link_loop, proxy, runtime)
assert not applied_publish_allowed(7, 6, 0x31, 0x31)
assert applied_publish_allowed(7, 6, 0x31, 0x42)
assert applied_publish_allowed(7, 7, 0x31, 0x31)

for loop, bridge_prefix in ((loop3, "core3"), (link_loop, "core4")):
    while_body = loop[loop.index("void whileProcess(void)") :]
    assert while_body.index("consumeKvmEgress();") < while_body.index(
        "consumeVisionSnapshot();"
    )
    merge_body = loop[loop.index("static uint8_t mergePendingBorderRejections") :]
    assert f"{bridge_prefix}CoreBorderRejectionMerge" in merge_body
    assert "commitPendingBorderRejections(delivered);" in loop

for source, prefix in ((proxy3, "CORE3"), (proxy, "CORE4")):
    assert f"{prefix}_CORE_REJECTION_BACKLOG_MAX (1024u)" in source
    assert "clearPendingBorderRejections();" in source
    assert "event->rejectedCount" in source
    assert "flushPendingBorderRejections();" in source

# 三个错相cohort可在600ms/50fps内每帧产生一批32个新拒绝ID。
backlog = set()
for batch in range(30):
    backlog.update(range(batch * 32 + 1, batch * 32 + 33))
assert len(backlog) == 960
assert len(backlog) <= 1024

assert "core4RuntimePublishHealth(tickMs);" in runtime
assert "health.sourceId = OBSERVER_LINK_SOURCE_CORE4;" in runtime
assert "g_observation.sourceId = OBSERVER_LINK_SOURCE_CORE4;" in pipeline
assert "core4LinkCore4PublishHealth(&health)" in runtime

assert "g_vision.health = *health;" in proxy
assert "g_vision.healthSeq++;" in proxy
assert "uint32_t healthSeq;" in shared
assert "uint32_t healthConsumedSeq;" not in shared
assert "uint32_t appliedConsumedSeq;" in shared
assert "CORE4_CORE_ABI_VERSION        (7u)" in shared
assert "uint32_t paramGlobalStateConsumedSeq;" in shared
assert "CORE3_CORE_ABI_VERSION        (7u)" in shared3
assert "uint32_t paramGlobalStateConsumedSeq;" in shared3

# cm7_0重启后，cm7_1必须保留当前APPLIED tuple、换新mailbox seq并等待真实消费确认。
boot_replay = proxy[proxy.index("incoming.bootGeneration != g_link.bootGeneration") :]
assert boot_replay.index("g_vision.appliedSeq++;") < boot_replay.index("g_link = incoming;")
assert "markVisionDirty();" in boot_replay[: boot_replay.index("g_link = incoming;")]
apply_mailbox = proxy[proxy.index("uint8_t core4LinkCore4MarkConfigApplied") :]
assert "g_link.appliedConsumedSeq != g_vision.appliedSeq" in apply_mailbox

consume = link_loop[link_loop.index("if ((vision.healthSeq != 0u)") :]
assert "core4LinkCore4PublishHealth(&vision.health)" in consume
assert "g_linkShared.healthConsumedSeq" not in consume
assert "g_healthSeq = 0u;" in link_loop

assert "uint8_t core4LinkCore4PublishHealth" in physical
assert "health->sourceId != OBSERVER_LINK_SOURCE_CORE4" in physical
assert "OBSERVER_LINK_HEALTH_FLAG_BRIDGE_FRESH" in physical
assert "g_healthPending = 1u;" in physical

assert "observerLinkDecodeHealth" in endpoint
assert "health.sourceId == endpoint->descriptor.sourceId" in endpoint
assert "health.ownerSession == endpoint->status.localSession" in endpoint

for receiver in (endpoint, physical3, physical):
    assert "observerLinkRxSessionClassify" in receiver
    assert "OBSERVER_LINK_RX_SESSION_REBIND" in receiver
    timeout = receiver[receiver.index("lastValidRxTickMs") :]
    assert "rxPacketSeqPrimed = 0u;" in timeout or "g_rxPacketSeqPrimed = 0u;" in timeout

for receiver in (physical3, physical):
    assert "failPendingParamGlobalRequest(uint8_t error)" in receiver
    global_state = receiver[
        receiver.index("OBSERVER_LINK_MSG_PARAM_GLOBAL_STATE") :
    ]
    global_state = global_state[: global_state.index("static void pollHardwareRxErrors")]
    assert "paramSyncGlobalStateMatchesRequest(&next," in global_state
    assert "paramSyncGlobalStateReady(&next) == 0u" in global_state
    assert "failPendingParamGlobalRequest(paramGlobalBusyError(&next));" in global_state

assert "g_status.bindingEpoch++;" in physical3
assert "g_status.bindingEpoch++;" in physical


def uart_isr_body(source: str, uart: int) -> str:
    start = source.index(f"void uart{uart}_isr")
    body = source[start:]
    next_isr = body.find("\nvoid ", 1)
    return body if next_isr < 0 else body[:next_isr]


assert "core3LinkCore1RxIsr();" in uart_isr_body(core1_isr, 5)
assert "core4LinkCore1RxIsr();" in uart_isr_body(core1_isr, 6)
assert "core4LinkCore1RxIsr();" not in uart_isr_body(core1_isr, 2)
assert "core3LinkCore3RxIsr();" in uart_isr_body(core3_isr, 5)
assert "core3LinkCore3RxIsr();" not in uart_isr_body(core3_isr, 6)
assert "core4LinkCore4RxIsr();" in uart_isr_body(core4_isr, 5)
assert "core4LinkCore4RxIsr();" not in uart_isr_body(core4_isr, 6)
assert "core4LinkCore4PublishHealth" not in uart_isr_body(core4_isr, 5)

print("core4 observer HEALTH end-to-end static checks passed")
