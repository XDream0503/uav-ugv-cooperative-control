from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
TARGETS = [ROOT / f"core{core}_cyt4bb7" for core in range(5)]


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8-sig", errors="ignore")


forbidden_symbols = (
    "JustFloat",
    "serialDebugRegister",
    "serialDebugSetMode",
    "serialDebugDispatch",
    "serialDebugJustFloatSendBuffer",
    "modeFlightDebugPack",
    "velocityEstimatorDebugPack",
    "visionDebugPack",
    "tuneDebugPack",
    "loraNavControlDebugPack",
    "beaconDebugPack",
    "SERIAL_DEBUG_MODE_",
    "SERIAL_DEBUG_BUS_OCCUPANCY_PCT",
    "CORE2_PRODUCTION_SERIAL_DEBUG_ENABLE",
)

for target in TARGETS:
    code_root = target / "project" / "code"
    for path in (*code_root.rglob("*.c"), *code_root.rglob("*.h")):
        if "libraries" in path.parts:
            continue
        text = read(path)
        for symbol in forbidden_symbols:
            assert symbol not in text, (path.relative_to(ROOT), symbol)

deleted_paths = (
    "core0_cyt4bb7/project/code/util/debug.c",
    "core0_cyt4bb7/project/code/util/debug.h",
    "core0_cyt4bb7/project/code/flight/visionDebug.c",
    "core0_cyt4bb7/project/code/flight/visionDebug.h",
    "core1_cyt4bb7/project/code/util/debug.c",
    "core1_cyt4bb7/project/code/util/debug.h",
    "core2_cyt4bb7/project/code/util/debug.c",
    "core2_cyt4bb7/project/code/util/debug.h",
)
for rel_path in deleted_paths:
    assert not (ROOT / rel_path).exists(), rel_path

flow_calib = ROOT / "tools" / "flow_calib"
assert not flow_calib.exists() or not any(flow_calib.iterdir())

ewp_text = "\n".join(
    read(path)
    for target in TARGETS
    for path in (target / "project" / "iar" / "project_config").glob("*.ewp")
).replace("/", "\\").lower()
for rel_path in deleted_paths:
    project_tail = rel_path.split("/project/", 1)[1].replace("/", "\\").lower()
    assert project_tail not in ewp_text, rel_path

for core in range(5):
    config = read(
        ROOT
        / f"core{core}_cyt4bb7"
        / "project"
        / "code"
        / "config"
        / "configSerialDebug.h"
    )
    for required in (
        "SERIAL_DEBUG_UART_INDEX",
        "SERIAL_DEBUG_UART_BAUDRATE",
        "SERIAL_DEBUG_UART_TX_PIN",
        "SERIAL_DEBUG_UART_RX_PIN",
    ):
        assert required in config, (core, required)
    for symbol in forbidden_symbols:
        assert symbol not in config, (core, symbol)

active_docs = (
    ROOT / "docs" / "diagnostics" / "SERIAL_CHANNELS.md",
    ROOT / "tools" / "README.md",
    *(target / "project" / "code" / "PROJECT.md" for target in TARGETS),
    *(target / "project" / "code" / "ARCHITECTURE.md" for target in TARGETS),
    *(target / "project" / "code" / "INTERACTION.md" for target in TARGETS),
)
for path in active_docs:
    text = read(path)
    for forbidden in ("JustFloat", "serialDebugDispatch", "tools/flow_calib"):
        assert forbidden not in text, (path.relative_to(ROOT), forbidden)

print("JustFloat removal static check passed")
