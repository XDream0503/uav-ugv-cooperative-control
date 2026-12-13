
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def function_body(text: str, signature: str) -> str:
    start = text.index(signature)
    brace = text.index("{", start)
    depth = 0
    for index in range(brace, len(text)):
        if text[index] == "{":
            depth += 1
        elif text[index] == "}":
            depth -= 1
            if depth == 0:
                return text[brace : index + 1]
    raise AssertionError(f"unterminated function: {signature}")


core1_data = read("core1_cyt4bb7/project/code/comm/coreDataTransfer.c")
core1_menu = read("core1_cyt4bb7/project/code/app/menuInput.c")
core1_gateway = read("core1_cyt4bb7/project/code/comm/paramSyncGateway.c")
core1_link_loop = read("core1_cyt4bb7/project/code/app/core0Loop.c")
core1_observer_router = read(
    "core1_cyt4bb7/project/code/comm/paramSyncObserverRouter.c"
)
core1_boot = function_body(
    core1_data, "uint32_t coreDataGetPlanBootGeneration(void)"
)
core1_request = function_body(
    core1_menu,
    "static uint8_t requestGlobalParamAction(uint8_t action, uint8_t slot)\n{",
)
assert "planBootGenerationRetained" in core1_boot
assert "planBootGenerationInverseRetained" in core1_boot
assert "coreDataGetPlanBootGeneration()" in core1_request
assert "coordinatorBootGeneration ^" not in core1_request
for forbidden in (
    "core3LinkCore1GetStatus",
    "core4LinkCore1GetStatus",
    "core3LinkCore1TakeParamGlobalRequest",
    "core4LinkCore1TakeParamGlobalRequest",
    "core3LinkCore1QueueParamGlobalState",
    "core4LinkCore1QueueParamGlobalState",
):
    assert forbidden not in core1_gateway
for forbidden in ("core3LinkCore1GetStatus", "core4LinkCore1GetStatus"):
    assert forbidden not in core1_link_loop
assert "coreDataWriteParamObserverBridge" in core1_observer_router
assert "coreDataTryReadParamObserverBridge" in core1_link_loop
assert "CORE1_DATA_PARAM_OBSERVER3_ADDR" in read(
    "core1_cyt4bb7/project/code/comm/coreDataTransfer.h"
)
assert "CORE1_DATA_PARAM_OBSERVER4_ADDR" in read(
    "core1_cyt4bb7/project/code/comm/coreDataTransfer.h"
)

core2_owner = read("core2_cyt4bb7/project/code/app/paramSyncOwnerService.c")
core2_loop = read("core2_cyt4bb7/project/code/app/core0Loop.c")
core2_boot = function_body(
    core2_owner, "uint32_t core2ParamSyncOwnerBootGeneration(void)"
)
core2_request = function_body(
    core2_loop,
    "uint8_t core2RuntimeRequestGlobalParamAction(uint8_t action, uint8_t slot)",
)
assert "core2ParamSyncOwnerBootRetained" in core2_boot
assert "core2ParamSyncOwnerBootInverseRetained" in core2_boot
assert "core2ParamSyncOwnerBootGeneration()" in core2_request
assert "coordinatorBootGeneration ^" not in core2_request

owner_init_contracts = (
    (
        "core0_cyt4bb7/project/code/app/paramSyncOwnerService.c",
        "void paramSyncOwnerServiceInit(void)",
        "core0_cyt4bb7/project/code/app/core1Loop.c",
        "paramSyncOwnerServiceInit();",
    ),
    (
        "core1_cyt4bb7/project/code/comm/paramSyncOwnerService.c",
        "void paramSyncOwnerServiceInit(void)",
        "core1_cyt4bb7/project/code/app/core1Loop.c",
        "paramSyncOwnerServiceInit();",
    ),
    (
        "core2_cyt4bb7/project/code/app/paramSyncOwnerService.c",
        "void core2ParamSyncOwnerServiceInit(void)",
        "core2_cyt4bb7/project/code/app/core0Loop.c",
        "core2ParamSyncOwnerServiceInit();",
    ),
    (
        "core3_cyt4bb7/project/code/comm/paramSyncOwnerService.c",
        "void core3ParamSyncOwnerServiceInit(void)",
        "core3_cyt4bb7/project/code/app/core1Loop.c",
        "core3ParamSyncOwnerServiceInit();",
    ),
    (
        "core4_cyt4bb7/project/code/comm/paramSyncOwnerService.c",
        "void core4ParamSyncOwnerServiceInit(void)",
        "core4_cyt4bb7/project/code/app/core1Loop.c",
        "core4ParamSyncOwnerServiceInit();",
    ),
)
for owner_path, signature, loop_path, call in owner_init_contracts:
    owner_source = read(owner_path)
    init_body = function_body(owner_source, signature)
    assert "paramSyncMailboxTryReadRequest" in init_body
    assert "retainedRequestMayResume" in init_body
    assert "PARAM_SYNC_STATUS_BUSY" in init_body
    assert call in read(loop_path)

core0_persistence = read(
    "core0_cyt4bb7/project/code/app/menuPersistence.c"
)
for signature in (
    "uint8_t menuParamSlotsAbortPendingActivation(void)",
    "uint8_t menuParamSlotsFinishPendingActivation(void)",
):
    body = function_body(core0_persistence, signature)
    assert "PARAM_SLOT_EMPTY" in body and "return 1u" in body

for core in (3, 4):
    prefix = f"core{core}"
    menu = read(f"{prefix}_cyt4bb7/project/code/app/{prefix}Menu.c")
    proxy = read(f"{prefix}_cyt4bb7/project/code/comm/{prefix}LinkProxy.c")
    physical = read(f"{prefix}_cyt4bb7/project/code/comm/{prefix}LinkCore{core}.c")
    getter = f"uint32_t {prefix}LinkCore{core}GetLocalBootGeneration(void)"
    request = function_body(
        menu, "static uint8_t requestGlobalParamAction(uint8_t action, uint8_t slot)"
    )
    assert f"{prefix}LinkCore{core}GetLocalBootGeneration()" in request
    assert "coordinatorBootGeneration ^" not in request
    assert "return g_vision.bootGeneration;" in function_body(proxy, getter)
    assert "return g_status.localSession;" in function_body(physical, getter)

print("parameter global requester identity static checks passed")
