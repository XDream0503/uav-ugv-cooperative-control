#!/usr/bin/env python3
"""Validate Core0-Core4 IAR linked-build and linked-download configuration."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


CORES = tuple(f"core{i}_cyt4bb7" for i in range(5))
CPU0_PROJECT = "cyt4bb7_cm_7_0.ewp"
CPU1_PROJECT = "cyt4bb7_cm_7_1.ewp"
CPU1_HEX = "cyt4bb7_cm_7_1.hex"


def configurations(path: Path) -> dict[str, ET.Element]:
    root = ET.parse(path).getroot()
    return {
        config.findtext("name", default=""): config
        for config in root.findall("configuration")
    }


def option(config: ET.Element | None, name: str) -> str | None:
    if config is None:
        return None
    for item in config.findall(".//option"):
        if item.findtext("name") == name:
            return item.findtext("state")
    return None


def resolve_proj_path(project_dir: Path, value: str) -> Path:
    relative = value.replace("$PROJ_DIR$", "").lstrip("\\/")
    return (project_dir / Path(relative.replace("\\", "/"))).resolve()


def check_core(root: Path, core: str, require_artifacts: bool) -> list[str]:
    errors: list[str] = []
    iar_dir = root / core / "project" / "iar"
    project_dir = iar_dir / "project_config"

    workspace = ET.parse(iar_dir / "cyt4bb7.eww").getroot()
    workspace_projects = {
        node.findtext("path", default="") for node in workspace.findall("project")
    }
    for project in (CPU0_PROJECT, CPU1_PROJECT):
        expected = f"$WS_DIR$\\project_config\\{project}"
        if expected not in workspace_projects:
            errors.append(f"{core}: workspace missing {project}")

    cpu0 = configurations(project_dir / CPU0_PROJECT)
    cpu1 = configurations(project_dir / CPU1_PROJECT)
    if cpu0.keys() != cpu1.keys():
        errors.append(f"{core}: cm7_0/cm7_1 configuration sets differ")

    for config_name, config in cpu0.items():
        matching = []
        for action in config.findall(".//buildAction"):
            command = action.findtext("cmdline", default="")
            if (
                CPU1_PROJECT in command
                and f"-make {config_name}" in command
                and action.findtext("buildSequence") == "preCompile"
            ):
                matching.append(action)
                if '"$TOOLKIT_DIR$\\..\\common\\bin\\IarBuild.exe"' not in command:
                    errors.append(
                        f"{core}/{config_name}: linked build must use TOOLKIT_DIR IarBuild"
                    )
        if len(matching) != 1:
            errors.append(
                f"{core}/{config_name}: expected one cm7_1 preCompile action"
            )

    cpu1_debug = cpu1.get("Debug")
    cpu1_exe_path = option(cpu1_debug, "ExePath") if cpu1_debug is not None else None
    cpu1_hex_name = (
        option(cpu1_debug, "OOCOutputFile") if cpu1_debug is not None else None
    )
    if option(cpu1_debug, "OOCObjCopyEnable") != "1" or cpu1_hex_name != CPU1_HEX:
        errors.append(f"{core}: cm7_1 Debug HEX generation is not enabled")
    elif require_artifacts:
        if not cpu1_exe_path:
            errors.append(f"{core}: cm7_1 Debug HEX output directory is undefined")
        elif not (resolve_proj_path(project_dir, cpu1_exe_path) / CPU1_HEX).is_file():
            errors.append(f"{core}: cm7_1 Debug HEX artifact is missing")

    # Debug is the repository-wide joint-download entry. Core3/Core4 Release
    # remains a linked-build configuration but deliberately has no EWD session.
    debug = configurations(project_dir / "cyt4bb7_cm_7_0.ewd").get("Debug")
    if debug is None:
        errors.append(f"{core}: cm7_0 EWD missing Debug")
        return errors
    if option(debug, "OCDownloadSuppressDownload") != "0":
        errors.append(f"{core}: primary image download is suppressed")
    if option(debug, "OCDownloadExtraImage") != "1":
        errors.append(f"{core}: secondary image download is disabled")
    if option(debug, "OCImagesUse1") != "1" or option(debug, "OCImagesUse2") != "1":
        errors.append(f"{core}: primary/secondary image slots are not both enabled")

    image_value = option(debug, "OCImagesPath2")
    session_value = option(debug, "OCMulticoreSessionFile")
    if not image_value or not image_value.endswith(
        f"Debug_m7_1\\Exe\\{CPU1_HEX}"
    ):
        errors.append(f"{core}: secondary image path does not target cm7_1 Debug HEX")
    elif require_artifacts and not resolve_proj_path(project_dir, image_value).is_file():
        errors.append(f"{core}: linked-download cm7_1 HEX artifact is missing")

    if not session_value:
        errors.append(f"{core}: multicore session path missing")
        return errors
    session_path = resolve_proj_path(project_dir, session_value)
    if not session_path.is_file():
        errors.append(f"{core}: multicore session file missing")
        return errors

    partners = ET.parse(session_path).getroot().findall("partner")
    if len(partners) != 2:
        errors.append(f"{core}: multicore session must contain two partners")
    else:
        if not any(
            partner.findtext("project") == "$PROJ_PATH$"
            and partner.findtext("config") == "Debug"
            for partner in partners
        ):
            errors.append(f"{core}: cm7_0 Debug primary partner missing")
        if not any(
            partner.findtext("project") == "cyt4bb7_cm_7_1"
            and partner.findtext("config") == "Debug"
            and partner.findtext("attachToRunningTarget") == "true"
            and partner.findtext("workspace")
            == "$WS_DIR$\\project_config\\cyt4bb7_cm_7_1.eww"
            for partner in partners
        ):
            errors.append(f"{core}: cm7_1 Debug attach partner missing")
        if not (project_dir / "cyt4bb7_cm_7_1.eww").is_file():
            errors.append(f"{core}: cm7_1 partner workspace file missing")

    return errors


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--require-artifacts",
        action="store_true",
        help="also require linked-download cm7_1 HEX files produced by IAR",
    )
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    errors: list[str] = []
    for core in CORES:
        core_errors = check_core(root, core, args.require_artifacts)
        errors.extend(core_errors)
        print(f"{core}: {'FAIL' if core_errors else 'PASS'}")
    if errors:
        for message in errors:
            print(f"ERROR: {message}", file=sys.stderr)
        return 1
    print("IAR multicore linked-build/download configuration: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
