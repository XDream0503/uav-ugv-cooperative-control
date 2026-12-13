#!/usr/bin/env python3
"""Run core1 beacon BinaryCC detector over recorder PGM frames."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
from pathlib import Path

from native_path_bridge import native_io_paths


def read_frames_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as fp:
        return list(csv.DictReader(fp))


def run_one(args: argparse.Namespace, row: dict[str, str]) -> dict:
    frame_name = row.get("file", "")
    if not frame_name:
        raise ValueError("frames.csv row is missing file column")

    frame_id = row.get("seq") or Path(frame_name).stem
    input_path = args.frames_dir / frame_name
    mask_path = (args.mask_dir / frame_name) if args.mask_dir is not None else None
    if mask_path is not None:
        mask_path.parent.mkdir(parents=True, exist_ok=True)

    with native_io_paths(input_path, mask_path) as (native_input_path, native_mask_path):
        input_arg = str(native_input_path).replace("\\", "/")
        cmd = [
            str(args.detector),
            "--input",
            input_arg,
            "--low",
            str(args.low),
            "--high",
            str(args.high),
            "--area-min",
            str(args.area_min),
            "--area-max",
            str(args.area_max),
            "--brightness-min",
            str(args.brightness_min),
            "--peak-min",
            str(args.peak_min),
            "--ecc-max",
            str(args.ecc_max),
            "--fill-min",
            str(args.fill_min),
            "--scene",
            "beacon",
            "--capture",
            args.capture,
            "--frame",
            str(frame_id),
        ]
        if args.hu_template:
            cmd.extend(["--hu-template", args.hu_template])
        if args.hu_max > 0.0:
            cmd.extend(["--hu-max", str(args.hu_max)])
        if args.hu_area_min > 0:
            cmd.extend(["--hu-area-min", str(args.hu_area_min)])
        if native_mask_path is not None:
            cmd.extend(["--mask-out", str(native_mask_path)])

        result = subprocess.run(cmd, check=False, capture_output=True, text=True)
        if result.returncode != 0:
            raise RuntimeError(
                f"detector failed for {input_path} with exit {result.returncode}: {result.stderr.strip()}"
            )

    obj = json.loads(result.stdout)
    obj["input"] = str(input_path)
    obj["host_time"] = row.get("host_time", "")
    obj["recorder_seq"] = row.get("seq", "")
    obj["camera_type"] = row.get("camera_type", "")
    return obj


def longest_run(values: list[int], target: int) -> int:
    best = 0
    current = 0
    for value in values:
        if value == target:
            current += 1
            best = max(best, current)
        else:
            current = 0
    return best


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--detector", type=Path, default=Path("tools/vision_sim/native_beaconcc/native_beaconcc.exe"))
    parser.add_argument("--frames-csv", type=Path, required=True)
    parser.add_argument("--frames-dir", type=Path, required=True)
    parser.add_argument("--out-jsonl", type=Path, required=True)
    parser.add_argument("--capture", required=True)
    parser.add_argument("--low", type=int, required=True)
    parser.add_argument("--high", type=int, default=255)
    parser.add_argument("--area-min", type=int, default=1)
    parser.add_argument("--area-max", type=int, default=5000)
    parser.add_argument("--brightness-min", type=float, default=0.0)
    parser.add_argument("--peak-min", type=float, default=0.0)
    parser.add_argument("--ecc-max", type=float, default=0.0)
    parser.add_argument("--fill-min", type=float, default=0.0)
    parser.add_argument("--hu-template", default="")
    parser.add_argument("--hu-max", type=float, default=0.0)
    parser.add_argument("--hu-area-min", type=int, default=4)
    parser.add_argument("--mask-dir", type=Path)
    args = parser.parse_args()

    if not args.detector.exists():
        raise FileNotFoundError(f"detector not found: {args.detector}")

    rows = read_frames_csv(args.frames_csv)
    args.out_jsonl.parent.mkdir(parents=True, exist_ok=True)

    width_set: set[str] = set()
    height_set: set[str] = set()
    accepted_counts: list[int] = []
    component_counts: list[int] = []
    overflow_total = 0

    with args.out_jsonl.open("w", encoding="utf-8", newline="\n") as fp:
        for index, row in enumerate(rows, start=1):
            width_set.add(row.get("width", ""))
            height_set.add(row.get("height", ""))
            obj = run_one(args, row)
            accepted_counts.append(int(obj.get("acceptedCount", 0)))
            component_counts.append(int(obj.get("componentCount", 0)))
            overflow_total += int(obj.get("componentOverflowCount", 0))
            fp.write(json.dumps(obj, ensure_ascii=False, separators=(",", ":")))
            fp.write("\n")
            if (index % 100) == 0:
                print(f"processed {index}/{len(rows)} frames")

    summary = {
        "frames": len(rows),
        "widths": sorted(width_set),
        "heights": sorted(height_set),
        "out": str(args.out_jsonl),
        "low": args.low,
        "high": args.high,
        "accepted_min": min(accepted_counts) if accepted_counts else 0,
        "accepted_max": max(accepted_counts) if accepted_counts else 0,
        "accepted_mean": (sum(accepted_counts) / len(accepted_counts)) if accepted_counts else 0.0,
        "component_max": max(component_counts) if component_counts else 0,
        "zero_accepted_frames": sum(1 for value in accepted_counts if value == 0),
        "longest_zero_accepted_run": longest_run(accepted_counts, 0),
        "overflow_total": overflow_total,
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
