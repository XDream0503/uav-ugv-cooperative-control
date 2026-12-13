#!/usr/bin/env python3
"""Run native BinaryCC detector over recorder PGM frames."""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

from native_path_bridge import native_io_paths



def wrap_degrees(angle: float) -> float:
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def angle_delta_degrees(angle: float, reference: float) -> float:
    return wrap_degrees(angle - reference)


def align_orientation_degrees(raw_angle: float, reference: float) -> float:
    raw_angle = wrap_degrees(raw_angle)
    flipped = wrap_degrees(raw_angle + 180.0)
    if abs(angle_delta_degrees(flipped, reference)) < abs(angle_delta_degrees(raw_angle, reference)):
        return flipped
    return raw_angle


def write_published_orientation(obj: dict, angle: float, valid: bool, held: bool, updated: bool) -> None:
    obj["publishedOrientationValid"] = bool(valid)
    obj["publishedOrientationDeg"] = float(angle)
    obj["publishedOrientationHeld"] = bool(held)
    obj["publishedOrientationUpdated"] = bool(updated)


def annotate_published_orientation(obj: dict, state: dict, args: argparse.Namespace) -> None:
    obj["publishedOrientationConfidenceMin"] = args.publish_orientation_confidence_min
    obj["publishedOrientationHoldFrames"] = args.publish_orientation_hold_frames
    write_published_orientation(obj, 0.0, False, False, False)

    accepted = [cand for cand in obj.get("candidates", []) if cand.get("accepted")]
    if not accepted:
        state["unreliable_frames"] += 1
        if state["valid"] and state["unreliable_frames"] <= args.publish_orientation_hold_frames:
            write_published_orientation(obj, float(state["angle"]), True, True, False)
        else:
            state["valid"] = False
            state["angle"] = 0.0
        return

    cand = accepted[0]
    raw_angle = wrap_degrees(float(cand.get("orientationDeg", 0.0)))
    confidence = float(cand.get("orientationConfidence", 0.0))
    min_confidence = float(args.publish_orientation_confidence_min)
    edge_clipped = bool(cand.get("orientationEdgeClipped", False))
    sample_valid = (not edge_clipped) and (confidence >= min_confidence)
    cand["publishedOrientationReliableSample"] = sample_valid
    cand["publishedOrientationUnavailable"] = False

    if sample_valid:
        aligned = align_orientation_degrees(raw_angle, float(state["angle"])) if state["valid"] else raw_angle
        state["angle"] = aligned
        state["valid"] = True
        state["unreliable_frames"] = 0
        write_published_orientation(obj, aligned, True, False, True)
        cand["publishedOrientationValid"] = True
        cand["publishedOrientationDeg"] = float(aligned)
        cand["publishedOrientationHeld"] = False
        cand["publishedOrientationUpdated"] = True
        return

    state["unreliable_frames"] += 1
    if state["valid"] and state["unreliable_frames"] <= args.publish_orientation_hold_frames:
        aligned = float(state["angle"])
        write_published_orientation(obj, aligned, True, True, False)
        cand["publishedOrientationValid"] = True
        cand["publishedOrientationDeg"] = float(aligned)
        cand["publishedOrientationHeld"] = True
        cand["publishedOrientationUpdated"] = False
    else:
        state["valid"] = False
        state["angle"] = 0.0
        cand["publishedOrientationValid"] = False
        cand["publishedOrientationDeg"] = 0.0
        cand["publishedOrientationHeld"] = False
        cand["publishedOrientationUpdated"] = False
        cand["publishedOrientationUnavailable"] = True

def read_frames_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as fp:
        return list(csv.DictReader(fp))


def run_one(args: argparse.Namespace, row: dict[str, str]) -> dict:
    frame_name = row.get("file", "")
    if not frame_name:
        raise ValueError("frames.csv row is missing file column")

    input_path = args.frames_dir / frame_name
    frame_id = row.get("seq") or Path(frame_name).stem
    mask_path = (args.mask_dir / frame_name) if args.mask_dir is not None else None
    if mask_path is not None:
        mask_path.parent.mkdir(parents=True, exist_ok=True)

    with native_io_paths(input_path, mask_path) as (native_input_path, native_mask_path):
        cmd = [
            str(args.detector),
            "--input",
            str(native_input_path),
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
            "--ecc-max",
            str(args.ecc_max),
            "--fill-min",
            str(args.fill_min),
            "--scene",
            args.scene,
            "--capture",
            args.capture,
            "--frame",
            str(frame_id),
            "--rotate180",
            "on" if args.rotate180 else "off",
        ]

        if args.hu_template:
            cmd.extend(["--hu-template", args.hu_template])
        if args.hu_max > 0.0:
            cmd.extend(["--hu-max", str(args.hu_max)])
        if args.orientation_confidence_min > 0.0:
            cmd.extend(["--orientation-confidence-min", str(args.orientation_confidence_min)])
        if args.orientation_bright_min > 0:
            cmd.extend(["--orientation-bright-min", str(args.orientation_bright_min)])
        if args.orientation_border_margin > 0:
            cmd.extend(["--orientation-border-margin", str(args.orientation_border_margin)])
        if args.orientation_min_deg is not None and args.orientation_max_deg is not None:
            cmd.extend(["--orientation-min-deg", str(args.orientation_min_deg),
                        "--orientation-max-deg", str(args.orientation_max_deg)])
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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--detector", type=Path, default=Path("tools/vision_sim/native_binarycc/native_binarycc.exe"))
    parser.add_argument("--frames-csv", type=Path, required=True)
    parser.add_argument("--frames-dir", type=Path, required=True)
    parser.add_argument("--out-jsonl", type=Path, required=True)
    parser.add_argument("--scene", choices=["chevron", "beacon"], required=True)
    parser.add_argument("--capture", required=True)
    parser.add_argument("--low", type=int, required=True)
    parser.add_argument("--high", type=int, required=True)
    parser.add_argument("--area-min", type=int, default=1)
    parser.add_argument("--area-max", type=int, default=0)
    parser.add_argument("--brightness-min", type=float, default=0.0)
    parser.add_argument("--ecc-max", type=float, default=0.0)
    parser.add_argument("--fill-min", type=float, default=0.0)
    parser.add_argument("--hu-template", default="")
    parser.add_argument("--hu-max", type=float, default=0.0)
    parser.add_argument("--orientation-confidence-min", type=float, default=0.0)
    parser.add_argument("--orientation-bright-min", type=int, default=0)
    parser.add_argument("--orientation-border-margin", type=int, default=0)
    parser.add_argument("--orientation-min-deg", type=float)
    parser.add_argument("--orientation-max-deg", type=float)
    parser.add_argument("--publish-orientation-confidence-min", type=float, default=0.0)
    parser.add_argument("--publish-orientation-hold-frames", type=int, default=5)
    parser.add_argument("--rotate180", action="store_true")
    parser.add_argument("--mask-dir", type=Path)
    args = parser.parse_args()

    if not args.detector.exists():
        print(f"detector not found: {args.detector}", file=sys.stderr)
        return 2

    rows = read_frames_csv(args.frames_csv)
    args.out_jsonl.parent.mkdir(parents=True, exist_ok=True)

    width_set: set[str] = set()
    height_set: set[str] = set()
    orientation_state = {"valid": False, "angle": 0.0, "unreliable_frames": 0}
    with args.out_jsonl.open("w", encoding="utf-8", newline="\n") as fp:
        for index, row in enumerate(rows, start=1):
            width_set.add(row.get("width", ""))
            height_set.add(row.get("height", ""))
            obj = run_one(args, row)
            annotate_published_orientation(obj, orientation_state, args)
            fp.write(json.dumps(obj, ensure_ascii=False, separators=(",", ":")))
            fp.write("\n")
            if (index % 100) == 0:
                print(f"processed {index}/{len(rows)} frames", file=sys.stderr)

    print(
        json.dumps(
            {
                "frames": len(rows),
                "widths": sorted(width_set),
                "heights": sorted(height_set),
                "out": str(args.out_jsonl),
            },
            ensure_ascii=False,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
