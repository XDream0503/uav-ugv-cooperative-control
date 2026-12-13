"""Generate the five parameter schemas from the current persistence DTOs.

The generated JSON is committed/bundled, while this script is the auditable
source of field ordering, stable ids and source-default bindings.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / "schemas"
GENERATED = Path(__file__).resolve().parent / "generated"


def _function(path: Path, name: str) -> str:
    text = path.read_text(encoding="utf-8")
    start = text.index("void " + name)
    body = text[start:]
    depth = 0
    entered = False
    for index, char in enumerate(body):
        if char == "{":
            depth += 1
            entered = True
        elif char == "}":
            depth -= 1
            if entered and depth == 0:
                return body[: index + 1]
    raise ValueError(f"function body incomplete: {path}:{name}")


def _assignments(path: Path, function: str, prefix: str) -> dict[str, str | None]:
    body = _function(path, function)
    result: dict[str, str | None] = {}
    pattern = re.compile(re.escape(prefix) + r"([A-Za-z_]\w*(?:\.[A-Za-z_]\w*)?)\s*=\s*([^;]+);")
    for field, expression in pattern.findall(body):
        macros = re.findall(r"\b[A-Z][A-Z0-9_]*\b", expression)
        result[field] = macros[-1] if macros else None
    return result


def _field(param_id: int, name: str, value_type: str, offset: int,
           source_path: str | None = None, macro: str | None = None,
           record_class: str = "parameter", unit: str = "",
           source_literal_type: str | None = None) -> dict:
    item = {"id": param_id, "name": name, "type": value_type, "unit": unit,
            "offset": offset, "record_class": record_class}
    if source_path and macro:
        item["source"] = {"path": source_path.replace("\\", "/"), "macro": macro,
                          "literal_type": source_literal_type or value_type}
    return item


def _parse_struct(path: Path, typedef_name: str,
                  nested: dict[str, list[tuple[str, str]]] | None = None) -> list[tuple[str, str]]:
    text = path.read_text(encoding="utf-8")
    blocks = re.findall(r"typedef\s+struct\s*\{(.*?)\}\s*(\w+)\s*;", text, re.S)
    block = next(body for body, name in blocks if name == typedef_name)
    output: list[tuple[str, str]] = []
    for raw in block.splitlines():
        line = raw.split("/*", 1)[0].split("//", 1)[0].strip()
        match = re.match(r"(\w+)\s+([A-Za-z_]\w*)(?:\[(\d+)\])?\s*;", line)
        if not match:
            continue
        field_type, name, count_text = match.groups()
        count = int(count_text or 1)
        if nested and field_type in nested:
            for outer_index in range(count):
                outer = name if count == 1 else f"{name}[{outer_index}]"
                output.extend((f"{outer}.{inner}", inner_type) for inner, inner_type in nested[field_type])
        else:
            output.extend((name if count == 1 else f"{name}[{index}]", field_type)
                          for index in range(count))
    return output


def _source_path(core: int, macro: str, repo_root: Path = ROOT) -> str:
    root = repo_root / f"core{core}_cyt4bb7" / "project" / "code"
    matches = []
    pattern = re.compile(r"^\s*#\s*define\s+" + re.escape(macro) + r"\b", re.M)
    for path in root.rglob("*"):
        if path.suffix.lower() not in {".h", ".c"}:
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue
        if pattern.search(text):
            matches.append(path)
    if len(matches) != 1:
        raise ValueError(f"Core{core} macro must have one definition: {macro}: {matches}")
    return matches[0].relative_to(repo_root).as_posix()


def _document(core: int, flash_version: int, blob_bytes: int, flash_magic: int,
              parameters: list[dict]) -> dict:
    document = {"format_version": 1, "core_id": core, "flash_version": flash_version,
                "blob_bytes": blob_bytes, "flash_magic": f"0x{flash_magic:08X}",
                "crc_offset": blob_bytes - 4, "parameters": parameters}
    canonical = json.dumps(document, ensure_ascii=False, sort_keys=True,
                           separators=(",", ":")).encode("utf-8")
    document["schema_hash"] = f"0x{int.from_bytes(hashlib.sha256(canonical).digest()[:4], 'little'):08X}"
    return document


def core0(repo_root: Path = ROOT) -> dict:
    code = repo_root / "core0_cyt4bb7/project/code"
    flight_path = code / "flight/flightParams.h"
    pid = _parse_struct(flight_path, "flightPidParamStruct")
    flight = _parse_struct(flight_path, "flightParamsStruct", {"flightPidParamStruct": pid})
    flight = [(name, typ) for name, typ in flight if name != "padding[0]" and name != "padding[1]"]
    flight_macros = _assignments(code / "flight/flightParams.c", "flightParamsLoadDefaults", "p->")

    visual = [
        ("vision.targetCenterX", "VISION_TARGET_CENTER_X"), ("vision.targetCenterY", "VISION_TARGET_CENTER_Y"),
        ("vision.targetAngleRad", "VISION_TARGET_ANGLE_RAD"), ("vision.errXSign", "VISION_ERR_X_SIGN"),
        ("vision.errYSign", "VISION_ERR_Y_SIGN"), ("vision.yawErrSign", "VISION_YAW_ERR_SIGN"),
        ("vision.deadzoneEnterPct", "VISION_DEADZONE_ENTER_PCT_DEFAULT"),
        ("vision.deadzoneExitPct", "VISION_DEADZONE_EXIT_PCT_DEFAULT"),
        ("vision.lostFreezeMs", "VISION_LOST_FREEZE_MS_DEFAULT"),
        ("vision.lostExtrapDiameterPx", "VISION_LOST_EXTRAP_DIAMETER_PX_DEFAULT"),
        ("cannyLow", "VISION_CANNY_LOW_DEFAULT"), ("cannyHigh", "VISION_CANNY_HIGH_DEFAULT"),
        ("exposure", "VISION_EXPOSURE_DEFAULT"), ("detectMode", "VISION_DETECT_MODE_DEFAULT"),
        ("binaryLow", "VISION_BINARYCC_LOW_DEFAULT"), ("binaryHigh", "VISION_BINARYCC_HIGH_DEFAULT"),
        ("binaryAreaMin", "VISION_BINARYCC_AREA_MIN_DEFAULT"),
        ("binaryAreaMax", "VISION_BINARYCC_AREA_MAX_DEFAULT"),
        ("binaryBrightnessMin", "VISION_BINARYCC_BRIGHT_MIN_DEFAULT"),
        ("binaryEccMax", "VISION_BINARYCC_ECC_MAX_DEFAULT"),
        ("binaryFillMin", "VISION_BINARYCC_FILL_MIN_DEFAULT"),
        ("binaryHuMax", "VISION_BINARYCC_HU_MAX_DEFAULT"),
        ("binaryOrientBrightMin", "VISION_BINARYCC_ORI_BRIGHT_MIN_DEFAULT"),
        ("binaryOrientBorderMargin", "VISION_BINARYCC_ORI_BORDER_MARGIN_DEFAULT"),
        ("binaryOrientConfidenceMin", "VISION_BINARYCC_ORI_CONF_MIN_DEFAULT"),
        ("binaryOrientHoldFrames", "VISION_BINARYCC_ORI_HOLD_FRAMES_DEFAULT"),
        ("orientJumpMax", "OM_ORIENTATION_JUMP_MAX"),
        ("orientRecover", "OM_ORIENTATION_RECOVER_RAD"),
        ("orientConfirmFrames", "OM_ORIENTATION_CONFIRM_FRAMES"),
        ("contourSizeMin", "VISION_CONTOUR_SIZE_MIN_DEFAULT"),
        ("contourSizeMax", "VISION_CONTOUR_SIZE_MAX_DEFAULT"),
        ("contourHuLost", "VISION_CONTOUR_HU_LOST_DEFAULT"),
        ("contourBrightnessMax", "VISION_CONTOUR_BRIGHTNESS_MAX_DEF"),
    ]
    parameters: list[dict] = []
    visual_u32 = {
        "cannyLow", "cannyHigh", "exposure", "detectMode", "binaryLow",
        "binaryHigh", "binaryAreaMin", "binaryAreaMax", "binaryBrightnessMin",
        "binaryOrientBrightMin", "binaryOrientBorderMargin",
        "binaryOrientHoldFrames", "orientConfirmFrames", "contourSizeMin",
        "contourSizeMax", "contourBrightnessMax",
    }
    visual_i32 = {"vision.targetCenterX", "vision.targetCenterY"}
    pid_value = 1
    for index, (name, macro) in enumerate(visual):
        literal_type = "u32" if name in visual_u32 else (
            "i32" if name in visual_i32 else "f32")
        parameters.append(_field(pid_value, name, "f32", 12 + index * 4,
                                 _source_path(0, macro, repo_root), macro,
                                 source_literal_type=literal_type))
        pid_value += 1
    calibration_offset = 144
    calibration = [("legacyCalibValid", "u32")]
    calibration += [(f"legacyCalibHu[{i}]", "f32") for i in range(7)]
    calibration += [("legacyCalibSizeMin", "f32"), ("legacyCalibSizeMax", "f32"),
                    ("binaryCalibValid", "u32")]
    calibration += [(f"binaryCalibHu[{i}]", "f32") for i in range(7)]
    calibration += [("binaryCalibSizeMin", "f32"), ("binaryCalibSizeMax", "f32")]
    cursor = calibration_offset
    for name, value_type in calibration:
        parameters.append(_field(pid_value, name, value_type, cursor,
                                 record_class="calibration"))
        cursor += 4
        pid_value += 1
    cursor = 224
    for name, value_type in flight:
        if name == "visionPosErrEnable":
            offset, wire_type = cursor, "u8"
        elif name == "systemMode":
            offset, wire_type = cursor + 1, "u8"
            cursor += 4
        else:
            offset, wire_type = cursor, "f32"
            cursor += 4
        macro = flight_macros[name]
        if macro is None:
            raise ValueError(f"Core0 flight default missing: {name}")
        parameters.append(_field(pid_value, f"flight.{name}", wire_type, offset,
                                 _source_path(0, macro, repo_root), macro))
        pid_value += 1
    return _document(0, 42, 648, 0x4D314B30, parameters)


def core1(repo_root: Path = ROOT) -> dict:
    code = repo_root / "core1_cyt4bb7/project/code"
    fields = _parse_struct(code / "vision/visionParams.h", "visionParamsStruct")
    macros = _assignments(code / "vision/visionParams.c", "visionParamsLoadDefaults", "visionParams.")
    sizes = {"uint32_t": 4, "float": 4, "uint16_t": 2, "uint8_t": 1, "int8_t": 1}
    types = {"uint32_t": "u32", "float": "f32", "uint16_t": "u16", "uint8_t": "u8", "int8_t": "i8"}
    cursor = 12
    parameters = []
    for param_id, (name, ctype) in enumerate(fields, 1):
        record_class = "derived" if name in {"sharedConfigRevision", "sharedConfigHash"} else "parameter"
        macro = macros.get(name)
        fresh_macros = {
            "c1FreshGateMs": "C1_SOURCE_FRESH_GATE_MS_DEFAULT",
            "c3FreshGateMs": "C3_SOURCE_FRESH_GATE_MS_DEFAULT",
            "c4FreshGateMs": "C4_SOURCE_FRESH_GATE_MS_DEFAULT",
        }
        if name in fresh_macros:
            # These three persisted fields are independent.  The firmware change
            # must split the former SOURCE_FRESH_GATE_MS_DEFAULT before source
            # updates are enabled; keeping the planned names here prevents a CSV
            # from silently collapsing three board values into one macro.
            macro = fresh_macros[name]
            source_path = "core1_cyt4bb7/project/code/config/configBeaconFusion.h"
        else:
            source_path = _source_path(1, macro, repo_root) if record_class == "parameter" and macro else None
        parameters.append(_field(param_id, name, types[ctype], cursor, source_path, macro,
                                 record_class=record_class))
        cursor += sizes[ctype]
    # v48 carries three compiler padding bytes after the final int8 field; they are
    # deliberately not a parameter record.
    if cursor != 333:
        raise ValueError(f"Core1 layout drift: {cursor}")
    return _document(1, 48, 340, 0x43314256, parameters)


def core2(repo_root: Path = ROOT) -> dict:
    code = repo_root / "core2_cyt4bb7/project/code"
    gains = _parse_struct(code / "config/chassisParams.h", "chassisPidGainStruct")
    fields = _parse_struct(code / "config/chassisParams.h", "chassisParamStruct",
                           {"chassisPidGainStruct": gains})
    macros = _assignments(code / "config/chassisParams.c", "chassisParamsLoadDefaults", "p->")
    parameters = []
    for index, (name, _ctype) in enumerate(fields):
        macro = macros[name]
        parameters.append(_field(index + 1, name, "f32", 12 + index * 4,
                                 _source_path(2, macro, repo_root), macro))
    return _document(2, 9, 176, 0x4D324B30, parameters)


def observer(core: int, version: int, repo_root: Path = ROOT) -> dict:
    code = repo_root / f"core{core}_cyt4bb7/project/code"
    prefix = f"core{core}VisionParams"
    fields = _parse_struct(code / f"config/{prefix}.h", f"core{core}VisionParamsStruct")
    macros = _assignments(code / f"config/{prefix}.c", f"core{core}VisionParamsLoadDefaults", "params->")
    offsets = [12, 14, 18, 22, 26, 28, 30, 32]
    types = {"uint16_t": "u16", "uint32_t": "u32"}
    parameters = []
    for index, ((name, ctype), offset) in enumerate(zip(fields, offsets), 1):
        macro = macros[name]
        parameters.append(_field(index, name, types[ctype], offset,
                                 _source_path(core, macro, repo_root), macro))
    return _document(core, version, 38, 0x43335650 if core == 3 else 0x43345650, parameters)


def documents(repo_root: Path = ROOT) -> list[dict]:
    return [core0(repo_root), core1(repo_root), core2(repo_root),
            observer(3, 8, repo_root), observer(4, 2, repo_root)]


def render_firmware_schema(document: dict) -> str:
    lines = ["/* Generated by generate_schemas.py; do not edit. */",
             "/* Define PARAM_SYNC_FIELD(id, type, offset, record_class, name) before include. */"]
    for item in document["parameters"]:
        lines.append(f"PARAM_SYNC_FIELD({item['id']}u, {item['type'].upper()}, "
                     f"{item['offset']}u, {item['record_class'].upper()}, \"{item['name']}\")")
    return "\n".join(lines) + "\n"


def generate(output: Path = OUT, generated: Path = GENERATED,
             repo_root: Path = ROOT) -> None:
    output.mkdir(parents=True, exist_ok=True)
    generated.mkdir(parents=True, exist_ok=True)
    for document in documents(repo_root):
        path = output / f"core{document['core_id']}.json"
        path.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        (generated / f"core{document['core_id']}_schema.inc").write_text(
            render_firmware_schema(document), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--generated", type=Path, default=GENERATED)
    parser.add_argument("--repo", type=Path, default=ROOT)
    args = parser.parse_args()
    generate(args.output, args.generated, args.repo)


if __name__ == "__main__":
    main()
