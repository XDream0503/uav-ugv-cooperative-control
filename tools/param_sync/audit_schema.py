"""Audit generated schema coverage and source-default bindings."""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

from generate_schemas import GENERATED, ROOT, documents, render_firmware_schema

EXPECTED = {0: (159, 139, 20, 0), 1: (137, 135, 0, 2),
            2: (40, 40, 0, 0), 3: (8, 8, 0, 0), 4: (8, 8, 0, 0)}
PLANNED_FRESH = {"C1_SOURCE_FRESH_GATE_MS_DEFAULT",
                 "C3_SOURCE_FRESH_GATE_MS_DEFAULT",
                 "C4_SOURCE_FRESH_GATE_MS_DEFAULT"}
OWNER_HASH_BINDINGS = {
    0: ("core0_cyt4bb7/project/code/app/paramSyncOwnerService.c", "CORE0_PARAM_SCHEMA_HASH"),
    1: ("core1_cyt4bb7/project/code/comm/paramSyncOwnerService.c", "CORE1_SCHEMA_HASH"),
    2: ("core2_cyt4bb7/project/code/app/paramSyncOwnerService.c", "CORE2_SCHEMA_HASH"),
    3: ("core3_cyt4bb7/project/code/comm/paramSyncOwnerService.c", "CORE3_PARAM_SYNC_SCHEMA_HASH"),
    4: ("core4_cyt4bb7/project/code/comm/paramSyncOwnerService.c", "CORE4_PARAM_SYNC_SCHEMA_HASH"),
}


def audit(schema_dir: Path, repo_root: Path = ROOT,
          generated_dir: Path | None = None) -> list[str]:
    errors: list[str] = []
    warnings: list[str] = []
    generated_root = generated_dir or (repo_root / "tools/param_sync/generated")
    regenerated = {int(doc["core_id"]): doc for doc in documents(repo_root)}
    all_source_keys: set[tuple[str, str]] = set()
    for core_id in range(5):
        path = schema_dir / f"core{core_id}.json"
        if not path.is_file():
            errors.append(f"missing {path}")
            continue
        actual = json.loads(path.read_text(encoding="utf-8"))
        if actual != regenerated[core_id]:
            errors.append(f"generated schema drift: {path}")
        firmware_path = generated_root / f"core{core_id}_schema.inc"
        if (not firmware_path.is_file() or
                firmware_path.read_text(encoding="utf-8") != render_firmware_schema(regenerated[core_id])):
            errors.append(f"generated firmware schema drift: {firmware_path}")
        owner_path_text, owner_macro = OWNER_HASH_BINDINGS[core_id]
        owner_path = repo_root / owner_path_text
        owner_match = re.search(r"^\s*#\s*define\s+" + re.escape(owner_macro) +
                                r"\s+\(?(0x[0-9A-Fa-f]+)[uUlL]*\)?",
                                owner_path.read_text(encoding="utf-8"), re.M)
        if owner_match is None or int(owner_match.group(1), 16) != int(actual["schema_hash"], 0):
            errors.append(f"firmware schema hash drift: {owner_path}:{owner_macro}")
        params = actual["parameters"]
        classes = {name: sum(item.get("record_class") == name for item in params)
                   for name in ("parameter", "calibration", "derived")}
        expected = EXPECTED[core_id]
        found = (len(params), classes["parameter"], classes["calibration"], classes["derived"])
        if found != expected:
            errors.append(f"Core{core_id} counts {found} != {expected}")
        ids = [int(item["id"]) for item in params]
        if len(ids) != len(set(ids)) or ids != list(range(1, len(ids) + 1)):
            errors.append(f"Core{core_id} ids are not stable contiguous unique ids")
        for item in params:
            if item.get("record_class") != "parameter":
                if "source" in item:
                    errors.append(f"non-parameter has source: Core{core_id}/{item['name']}")
                continue
            source = item.get("source")
            if not source:
                errors.append(f"parameter has no source: Core{core_id}/{item['name']}")
                continue
            key = (source["path"], source["macro"])
            if key in all_source_keys:
                errors.append(f"source macro reused: {key}")
            all_source_keys.add(key)
            source_path = repo_root / source["path"]
            if not source_path.is_file():
                errors.append(f"source file missing: {source_path}")
                continue
            pattern = re.compile(r"^\s*#\s*define\s+" + re.escape(source["macro"]) + r"\b", re.M)
            count = len(pattern.findall(source_path.read_text(encoding="utf-8")))
            if count != 1:
                if source["macro"] in PLANNED_FRESH and count == 0:
                    warnings.append(f"pending Core1 fresh-gate macro split: {source['macro']}")
                else:
                    errors.append(f"source macro count={count}: {key}")
    if sum(value[0] for value in EXPECTED.values()) != 352:
        errors.append("internal expected total is not 352")
    for warning in warnings:
        print("WARN", warning)
    return errors


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--schema-dir", type=Path,
                        default=Path(__file__).resolve().parent / "schemas")
    parser.add_argument("--repo", type=Path, default=ROOT)
    parser.add_argument("--generated-dir", type=Path)
    args = parser.parse_args()
    errors = audit(args.schema_dir, args.repo, args.generated_dir)
    for error in errors:
        print("ERROR", error)
    if errors:
        raise SystemExit(1)
    print("PASS schemas=5 records=352 source_defaults=330 calibration=20 derived=2")


if __name__ == "__main__":
    main()
