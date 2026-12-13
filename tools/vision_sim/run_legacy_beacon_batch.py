#!/usr/bin/env python3
"""Replay the current Core1 Legacy-Canny beacon mirror on recorder PGM frames.

This path uses OpenCV Canny and is therefore an approximation, not a bit-exact
firmware replay. All filtered candidates enter the tracker, matching current
production behavior. Candidate counts are not recognition-precision measurements.
"""

from __future__ import annotations

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from vision_sim import (
    BeaconSimConfig,
    VisionSimConfig,
    beacon_detect,
    run_canny,
)


def read_frames_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as fp:
        return list(csv.DictReader(fp))


def read_gray(path: Path) -> np.ndarray:
    """Use byte decoding so Windows paths containing Chinese remain readable."""
    data = np.fromfile(path, dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(path)
    return image


def longest_zero_run(counts: list[int]) -> int:
    best = 0
    current = 0
    for count in counts:
        current = current + 1 if count == 0 else 0
        best = max(best, current)
    return best


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames-csv", type=Path, required=True)
    parser.add_argument("--frames-dir", type=Path, required=True)
    parser.add_argument("--out-jsonl", type=Path, required=True)
    parser.add_argument("--capture", required=True)
    parser.add_argument("--sigma", type=float, default=0.75)
    parser.add_argument("--low", type=int, default=150)
    parser.add_argument("--high", type=int, default=200)
    parser.add_argument("--size-min", type=int, default=1)
    parser.add_argument("--size-max", type=int, default=5000)
    parser.add_argument("--ecc-max", type=float, default=8.0)
    parser.add_argument("--brightness-min", type=int, default=40)
    parser.add_argument("--max-endpoints", type=int, default=20)
    args = parser.parse_args()

    if not (0 <= args.low <= args.high <= 65535):
        raise ValueError("expected 0 <= low <= high <= 65535")
    if args.size_min < 0 or args.size_max < args.size_min:
        raise ValueError("invalid size range")
    if args.ecc_max < 1.0:
        raise ValueError("ecc-max must be >=1")

    rows = read_frames_csv(args.frames_csv)
    args.out_jsonl.parent.mkdir(parents=True, exist_ok=True)
    canny_cfg = VisionSimConfig(
        sigma=args.sigma,
        canny_low=args.low,
        canny_high=args.high,
    )
    beacon_cfg = BeaconSimConfig(
        sigma=args.sigma,
        canny_low=args.low,
        canny_high=args.high,
        size_min=args.size_min,
        size_max=args.size_max,
        ecc_max=args.ecc_max,
        brightness_min=args.brightness_min,
        max_endpoints=args.max_endpoints,
    )

    raw_counts: list[int] = []
    output_counts: list[int] = []
    with args.out_jsonl.open("w", encoding="utf-8", newline="\n") as fp:
        for index, row in enumerate(rows, start=1):
            frame_name = row.get("file", "")
            if not frame_name:
                raise ValueError("frames.csv row is missing file column")
            input_path = args.frames_dir / frame_name
            gray = read_gray(input_path)
            _, edges = run_canny(gray, canny_cfg)
            detected = beacon_detect(edges, gray, beacon_cfg)
            raw = list(detected.beacons)
            raw_counts.append(len(raw))
            output_counts.append(len(raw))
            obj = {
                "input": str(input_path),
                "capture": args.capture,
                "frame": row.get("seq") or Path(frame_name).stem,
                "host_time": row.get("host_time", ""),
                "width": int(row.get("width", gray.shape[1])),
                "height": int(row.get("height", gray.shape[0])),
                "algorithm": "core1_legacy_canny_python_mirror",
                "modelFidelity": "recorded-input-replay/opencv-canny-approximation",
                "firmwareBitExact": False,
                "low": args.low,
                "high": args.high,
                "rawBeaconCount": len(raw),
                "acceptedCount": len(raw),
                "candidates": [
                    {
                        "centerX": candidate.centerX,
                        "centerY": candidate.centerY,
                        "area": candidate.contourSize,
                        "brightness": candidate.brightness,
                    }
                    for candidate in raw
                ],
            }
            fp.write(json.dumps(obj, ensure_ascii=False, separators=(",", ":")))
            fp.write("\n")
            if (index % 100) == 0:
                print(f"processed {index}/{len(rows)} frames")

    summary = {
        "frames": len(rows),
        "capture": args.capture,
        "modelFidelity": "recorded-input-replay/opencv-canny-approximation",
        "rawCountHist": dict(sorted(Counter(raw_counts).items())),
        "acceptedCountHist": dict(sorted(Counter(output_counts).items())),
        "rawMean": (sum(raw_counts) / len(raw_counts)) if raw_counts else 0.0,
        "acceptedMean": (sum(output_counts) / len(output_counts)) if output_counts else 0.0,
        "zeroAcceptedFrames": output_counts.count(0),
        "longestZeroAcceptedRun": longest_zero_run(output_counts),
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
