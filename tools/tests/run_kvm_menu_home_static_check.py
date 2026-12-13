import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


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


core0_app = ROOT / "core0_cyt4bb7" / "project" / "code" / "app"
core0_menu = (core0_app / "menu.c").read_text(encoding="utf-8")
core0_input = (core0_app / "menuInput.c").read_text(encoding="utf-8")
core0_model = (core0_app / "menuModel.c").read_text(encoding="utf-8")
core0_service = function_body(core0_menu, "void menuServiceInput(void)")
core0_remote = function_body(core0_input, "void handleRemoteForward(void)")
core0_discard = function_body(core0_menu, "static void discardAllMenuKeys(void)")
core0_build_pages = function_body(core0_model, "void menuBuildPages(void)")
assert "paramSyncOwnerServiceMutationLocked" not in core0_service
assert "menuKeyDiscardUntilRelease" in core0_discard
assert "menuKeyClear" not in core0_discard
assert "discardAllPhysicalKeysUntilRelease();" in core0_remote
assert "clearAllPhysicalKeys" not in core0_input
assert "remoteRouteRestartPending = 1u;" in core0_remote
page_names = re.findall(r'addPage\("([^"]+)"\);', core0_build_pages)
assert page_names[-2:] == ["System", "Param Slots"]
system_page = core0_build_pages.index('addPage("System");')
param_slots_page = core0_build_pages.index('addPage("Param Slots");')
param_slots_bind = core0_build_pages.index(
    "paramSlotPageIndex = menuPageCount;"
)
assert system_page < param_slots_page < param_slots_bind
assert 'addOpt("SysMode",' in core0_build_pages[system_page:param_slots_page]
assert "addOpt(" not in core0_build_pages[param_slots_page:param_slots_bind]
assert "paramSlotPageIndex = (uint8_t) (menuPageCount - 1u);" not in core0_build_pages


for core in ("core3", "core4"):
    code = ROOT / f"{core}_cyt4bb7" / "project" / "code" / "app"
    runtime = (code / f"{core}Runtime.c").read_text(encoding="utf-8")
    menu = (code / f"{core}Menu.c").read_text(encoding="utf-8")
    upper = core.upper()

    publish = function_body(runtime, f"static void {core}RuntimePublishMenuKvmRoute(void)")
    assert "if (g_status.controlStatusValid != 0u)" in publish
    assert "g_status.kvmControlOwned != 0u" in publish
    assert "g_menuConfirmedSwitchedAway = 1u" in publish
    assert "g_menuConfirmedSwitchedAway == 0u" in publish
    assert f"OBSERVER_LINK_KVM_TARGET_{upper}" in publish
    assert runtime.count(f"{core}MenuSetKvmRoute(") == 2

    process = function_body(runtime, f"void {core}RuntimeProcess(void)")
    assert process.index(f"{core}RuntimePublishMenuKvmRoute();") < process.index(
        f"{core}RuntimeProcessKvm(tickMs);"
    )

    submit = function_body(menu, f"uint8_t {core}MenuSubmitKey(")
    assert "g_lastValidDesiredTargetPrimed == 0u" in submit
    assert f"g_lastValidDesiredTarget != OBSERVER_LINK_KVM_TARGET_{upper}" in submit

print("KVM menu HOME static checks passed")
