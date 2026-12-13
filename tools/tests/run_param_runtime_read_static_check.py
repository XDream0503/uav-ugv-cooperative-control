import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


mailboxes = [
    f"core{core}_cyt4bb7/project/code/comm/paramSyncMailbox.h"
    for core in range(5)
]
globals_ = [
    f"core{core}_cyt4bb7/project/code/comm/paramSyncGlobal.h"
    for core in range(5)
]

expected_ops = {
    "PARAM_SYNC_OP_NONE", "PARAM_SYNC_OP_READ_META",
    "PARAM_SYNC_OP_READ_CHUNK", "PARAM_SYNC_OP_QUERY",
    "PARAM_SYNC_OP_PREPARE_BEGIN", "PARAM_SYNC_OP_PREPARE_CHUNK",
    "PARAM_SYNC_OP_PREPARE_VERIFY", "PARAM_SYNC_OP_COMMIT",
    "PARAM_SYNC_OP_ACTIVATE", "PARAM_SYNC_OP_ABORT",
    "PARAM_SYNC_OP_FINISH", "PARAM_SYNC_OP_RECOVERY",
    "PARAM_SYNC_OP_LOCK", "PARAM_SYNC_OP_READ_RUNTIME_META",
    "PARAM_SYNC_OP_READ_RUNTIME_CHUNK",
    "PARAM_SYNC_OP_PREPARE_LIBRARY_FROM_LIVE",
    "PARAM_SYNC_OP_PREPARE_RUNTIME_FROM_SLOT", "PARAM_SYNC_OP_RESERVED_18",
    "PARAM_SYNC_OP_COMMIT_RUNTIME", "PARAM_SYNC_OP_APPLY_RUNTIME",
    "PARAM_SYNC_OP_DECIDE",
}
for path in mailboxes:
    text = read(path)
    assert set(re.findall(r"\b(PARAM_SYNC_OP_[A-Z0-9_]+)\b", text)) == expected_ops, path
    assert "RESTORE_DEFAULT" not in text, path

global_texts = [read(path) for path in globals_]
assert len(set(global_texts)) == 1, "paramSyncGlobal.h mirror drift"
assert "PARAM_SYNC_GLOBAL_ACTION_INSPECT_LIBRARY = 3u" in global_texts[0]
assert "PARAM_SYNC_GLOBAL_ERROR_REJECTED = 2u" in global_texts[0]
for forbidden in ("RESTORE_DEFAULT", "ERROR_UNSAFE"):
    assert forbidden not in global_texts[0], forbidden

store_h = read("core0_cyt4bb7/project/code/util/paramSlotStore.h")
store_c = read("core0_cyt4bb7/project/code/util/paramSlotStore.c")
for required in (
    "#define PARAM_SLOT_COUNT (5u)", "paramSlotStoreReadRuntime",
    "paramSlotStorePrepareRuntimeFromSlot", "paramSlotStoreCommitRuntime",
    "PARAM_SLOT_DATA_PAGE_FIRST", "PARAM_SLOT_DATA_PAGE_LAST",
    "PARAM_RUNTIME_DATA_PAGE_A",
    "PARAM_RUNTIME_SELECTOR_PAGE_B", "SCB_CleanDCache_by_Addr",
):
    assert required in store_h + store_c, required

for removed in (
    "core0_cyt4bb7/project/code/app/menuParamRuntime.h",
    "core0_cyt4bb7/project/code/util/paramRuntimeStore.c",
    "core0_cyt4bb7/project/code/util/paramRuntimeStore.h",
    "core1_cyt4bb7/project/code/vision/visionParamRuntimeStore.c",
    "core2_cyt4bb7/project/code/config/chassisParamRuntimeStore.c",
):
    assert not (ROOT / removed).exists(), removed

menu_paths = (
    "core0_cyt4bb7/project/code/app/menuModel.c",
    "core1_cyt4bb7/project/code/app/menuModel.c",
    "core2_cyt4bb7/project/code/app/chassisMenuModel.c",
    "core3_cyt4bb7/project/code/app/core3Menu.c",
    "core4_cyt4bb7/project/code/app/core4Menu.c",
)
for path in menu_paths:
    assert "Param Slots" in read(path), path

core0_owner = read("core0_cyt4bb7/project/code/app/paramSyncOwnerService.c")
core1_owner = read("core1_cyt4bb7/project/code/comm/paramSyncOwnerService.c")
assert core0_owner.count("menuParamSlotsHasPending()") >= 2, (
    "Core0 persistent pending must guard both the menu mutation lock and LOCK op"
)
assert core1_owner.count("persistentMutationPending()") >= 2, (
    "Core1 persistent pending must guard both the menu mutation lock and LOCK op"
)

gateway_h = read("core1_cyt4bb7/project/code/comm/paramSyncGateway.h")
gateway_c = read("core1_cyt4bb7/project/code/comm/paramSyncGateway.c")
for value in ("READ_META = 5u", "META = 6u", "READ_CHUNK = 7u",
              "CHUNK = 8u", "READ_RUNTIME_META = 17u",
              "RUNTIME_META = 18u", "READ_RUNTIME_CHUNK = 19u",
              "RUNTIME_CHUNK = 20u"):
    assert value in gateway_h, value
assert "PARAM_GATEWAY_CAP_LIBRARY_RUNTIME_SPLIT" in gateway_c
assert "PARAM_GATEWAY_CAP_WRITE" not in gateway_c

protocol_py = read("tools/param_sync/protocol.py")
for value in ("READ_META = 5", "META = 6", "READ_CHUNK = 7", "CHUNK = 8",
              "READ_RUNTIME_META = 17", "RUNTIME_META = 18",
              "READ_RUNTIME_CHUNK = 19", "RUNTIME_CHUNK = 20"):
    assert value in protocol_py, value
for forbidden in ("PREPARE =", "COMMIT =", "ACTIVATE =", "RESTORE_DEFAULT"):
    assert forbidden not in protocol_py, forbidden

all_source = "\n".join(
    path.read_text(encoding="utf-8", errors="ignore")
    for root in (ROOT / "core0_cyt4bb7", ROOT / "core1_cyt4bb7",
                 ROOT / "core2_cyt4bb7", ROOT / "core3_cyt4bb7",
                 ROOT / "core4_cyt4bb7")
    for path in root.rglob("*") if path.suffix in {".c", ".h"}
)
assert "coreDataReadFlightToVision" not in all_source
assert "uint8_t coreDataTryReadFlightToVision" in all_source

print("Five-slot library plus runtime read-only surface static checks passed")
