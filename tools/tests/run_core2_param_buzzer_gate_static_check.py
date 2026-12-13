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


loop = read("core2_cyt4bb7/project/code/app/core0Loop.c")
owner = read("core2_cyt4bb7/project/code/app/paramSyncOwnerService.c")
params = read("core2_cyt4bb7/project/code/config/chassisParams.c")
menu = read("core2_cyt4bb7/project/code/app/chassisMenu.c")
pit_body = function_body(loop, "void pitProcess0(void)")

normal_buzzer = pit_body.index("buzzerSetPattern(buzCode);")
assert pit_body.index("buzzerTick();", normal_buzzer) > normal_buzzer
assert "core2ControlRuntime.paramGlobalReady" not in pit_body
assert "MutationLocked" not in pit_body
assert "paramSyncGlobalStateRuntimeReady" not in pit_body
assert "PARAM_SYNC_OP_PREPARE_LIBRARY_FROM_LIVE" in owner
assert "PARAM_SYNC_OP_COMMIT_RUNTIME" in owner
assert "uint32_t chassisParamsGetRevision(void)" in params
assert "chassisMenuSyncWorkingCopy()" in menu
assert "persistentPendingLocked" in owner
apply_body = function_body(owner, "static void handleApplyRuntime(")
assert "core2RuntimeSubmitParams" not in apply_body
assert "stagedApplyRequestValid = 1u" in apply_body
service_apply = function_body(owner, "static void serviceStagedApply(void)")
assert "core2RuntimeParamsApplyReady()" in service_apply
assert "core2RuntimeParamsApplied()" in service_apply
abort_body = function_body(owner, "static void handleAbort(")
assert "stagedAbortRequestValid = 1u" in abort_body
abort_finish = function_body(owner, "static void finishDeferredAbort(void)")
assert abort_finish.index("core2RuntimeParamsApplyReady()") < abort_finish.index(
    "core2RuntimeSubmitParams")
assert abort_finish.index("core2RuntimeParamsApplied()") < abort_finish.index(
    "chassisParamsAbortPreparedSlot")
finish_service = function_body(owner, "static void finishDeferredFinish(void)")
assert finish_service.index("core2RuntimeParamsApplyReady()") < finish_service.index(
    "core2RuntimeSubmitParams")
assert finish_service.index("core2RuntimeParamsApplied()") < finish_service.index(
    "chassisParamsFinishPreparedSlot")
owner_poll = function_body(owner, "void core2ParamSyncOwnerServicePoll(void)")
assert owner_poll.index("processRequest(&request)") < owner_poll.index(
    "finishDeferredAbort()") < owner_poll.index("serviceStagedApply()")
factory_reset = function_body(loop, "uint8_t core2RuntimeRequestFactoryReset(void)")
assert factory_reset.index("chassisParamsLoadDefaults(&defaults);") < factory_reset.index(
    "chassisParamsSaveRuntime(&defaults)")
home_keys = function_body(menu, "static void handleHomeKeys(void)")
assert "requestSettingsSave(); flashFeedback" not in home_keys
assert "requestSettingsClear();\n        flashFeedback" not in home_keys
flash_service = function_body(menu, "static void serviceFlashAction(void)")
assert "success = chassisMenuSaveSettings();" in flash_service
assert "success = chassisMenuClearFlash();" in flash_service
assert "core2RuntimeParamsApplied()" in flash_service
input_tick = function_body(menu, "void chassisMenuInputTick(void)")
assert "localFlashFeedback(cancelledAction, 0u);" in input_tick
print("Core2 buzzer arbitration static checks passed")
