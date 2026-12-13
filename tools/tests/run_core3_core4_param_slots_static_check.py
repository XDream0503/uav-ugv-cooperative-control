from pathlib import Path


REPO = Path(__file__).resolve().parents[2]


def read(relative: str) -> str:
    return (REPO / relative).read_text(encoding="utf-8")


def require(source: str, token: str, label: str) -> None:
    if token not in source:
        raise AssertionError(f"{label}: missing {token}")


def reject(source: str, token: str, label: str) -> None:
    if token in source:
        raise AssertionError(f"{label}: forbidden {token}")


def check_core(core: str) -> None:
    upper = core.upper()
    root = f"{core}_cyt4bb7/project"
    menu = read(f"{root}/code/app/{core}Menu.c")
    owner = read(f"{root}/code/comm/paramSyncOwnerService.c")
    owner_header = read(f"{root}/code/comm/paramSyncOwnerService.h")
    persistence = read(f"{root}/code/config/{core}VisionParamsPersistence.c")
    persistence_header = read(
        f"{root}/code/config/{core}VisionParamsPersistence.h"
    )
    storage = read(f"{root}/code/config/{core}VisionParamsStorage.h")
    projects = "\n".join(
        read(f"{root}/iar/project_config/{name}")
        for name in ("cyt4bb7_cm_7_0.ewp", "cyt4bb7_cm_7_1.ewp")
    )

    require(persistence_header, f"{upper}_VISION_PARAMS_SLOT_COUNT (5u)", core)
    require(persistence, f"{upper}_RUNTIME_DATA_PAGE_A      (14u)", core)
    require(persistence, f"{upper}_RUNTIME_SELECTOR_PAGE_B  (17u)", core)
    require(persistence, "SCB_CleanDCache_by_Addr", core)
    require(persistence, "SCB_InvalidateDCache_by_Addr", core)

    require(menu, "PARAM_SYNC_GLOBAL_ACTION_SAVE_LIBRARY", core)
    require(menu, "PARAM_SYNC_GLOBAL_ACTION_LOAD_RUNTIME", core)
    require(menu, f"{core}VisionParamsGetRevision()", core)
    require(menu, "g_workValuesRevision", core)
    require(menu, "g_externalParamTransactionActive", core)
    require(menu, "setParamGlobalExternal(1u)", core)
    require(menu, "observeNewTerminal", core)
    require(menu, "scheduleParamSlotInspect();", core)
    if menu.count(f"{core}ParamSyncOwnerServiceMutationLocked() != 0u") != 3:
        raise AssertionError(
            f"{core}: transaction lock must guard load, save, and editing"
        )
    reject(menu, "PARAM_SYNC_GLOBAL_ACTION_RESTORE_DEFAULTS", core)
    reject(menu, "ServiceMutationSafe", core)

    require(owner, "case PARAM_SYNC_OP_PREPARE_LIBRARY_FROM_LIVE", core)
    require(owner, "case PARAM_SYNC_OP_PREPARE_RUNTIME_FROM_SLOT", core)
    require(owner, "case PARAM_SYNC_OP_COMMIT_RUNTIME", core)
    require(owner, "case PARAM_SYNC_OP_APPLY_RUNTIME", core)
    require(owner, f"{core}VisionParamsFlashMutationPending()", core)
    if owner.count(f"{core}VisionParamsFlashMutationPending()") != 2:
        raise AssertionError(
            f"{core}: persistent pending must guard both menu lock and LOCK op"
        )
    require(persistence_header,
        f"uint8_t {core}VisionParamsFlashMutationPending(void);", core)
    require(persistence, "g_selector.pendingTransactionId != 0u", core)
    require(persistence, "g_runtimeSelector.pending != 0u", core)
    require(persistence, "g_selectorReady == 0u", core)
    require(persistence, "g_runtimeSelectorReady == 0u", core)
    require(persistence, "g_selectorUncertain != 0u", core)
    require(persistence, "g_runtimeSelectorUncertain != 0u", core)
    for operation in (
        "PREPARE_BEGIN",
        "PREPARE_CHUNK",
        "PREPARE_VERIFY",
        "ACTIVATE",
    ):
        require(owner, f"case PARAM_SYNC_OP_{operation}", core)
    reject(owner, "case PARAM_SYNC_OP_PREPARE_RUNTIME_DEFAULTS", core)
    reject(owner, "ServiceMutationSafe", core)
    reject(owner_header, "ServiceMutationSafe", core)
    reject(persistence, "FlashPrepareRuntimeDefaults", core)
    reject(persistence, "FlashRestoreActiveDefaults", core)
    reject(persistence_header, "FlashPrepareRuntimeDefaults", core)
    reject(persistence_header, "FlashRestoreActiveDefaults", core)

    require(projects, f"{core}VisionParamsStorage.c", core)
    require(projects, f"{core}VisionParamsPersistence.c", core)
    reject(projects, "VisionParamRuntimeStore", core)


for target in ("core3", "core4"):
    check_core(target)

global3 = read("core3_cyt4bb7/project/code/comm/paramSyncGlobal.h")
global4 = read("core4_cyt4bb7/project/code/comm/paramSyncGlobal.h")
if global3 != global4:
    raise AssertionError("Core3/Core4 paramSyncGlobal.h wire copies differ")

print("Core3/Core4 five-slot parameter static checks PASS")
