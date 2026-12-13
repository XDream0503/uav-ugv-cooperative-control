from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "core0_cyt4bb7/project/code/app/menuRender.c").read_text(encoding="utf-8")
assert '(flightRx.primaryReason == 4u) ? "C2 ATT"' in source
page = source[source.index("void renderFaultReasonPage"):]
page = page[:page.index("/* ============================================================", 1)]

reason = page[page.index("if (reasonChanged != 0u)"):page.index("if (stateChanged != 0u)")]
state = page[page.index("if (stateChanged != 0u)"):]

assert reason.index("ips114_set_font(IPS114_8X16_FONT);") < reason.index(
    "ips114_show_string(52u, 56u, faultReasonText(reason));")
assert "fillRect(52u, 56u, 144u, 16u, RGB565_BLACK);" in reason
assert "fillRect(12u, 72u, 120u, 8u, RGB565_BLACK);" in reason
assert reason.rindex("ips114_set_font(IPS114_6X8_FONT);") < reason.index(
    "ips114_show_string(12u, 72u, faultSourceText(reason));")
assert state.index("ips114_set_font(IPS114_8X16_FONT);") < state.index(
    "ips114_show_string(68u, 80u, safetyStateText(state));")
assert "fillRect(68u, 80u, 96u, 16u, RGB565_BLACK);" in state

print("core0 fault page static checks passed")
