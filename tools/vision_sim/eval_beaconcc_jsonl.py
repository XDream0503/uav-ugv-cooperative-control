#!/usr/bin/env python3
"""Summarize core1 beacon BinaryCC JSONL and export per-frame CSV."""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path


def read_jsonl(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8") as fp:
        return [json.loads(line) for line in fp if line.strip()]


def longest_zero_run(counts: list[int]) -> int:
    best = 0
    current = 0
    for count in counts:
        if count == 0:
            current += 1
            best = max(best, current)
        else:
            current = 0
    return best


def nearest_track_stats(rows: list[dict], max_dist: float) -> dict[str, int | float]:
    """Greedy nearest-neighbor continuity check for threshold tuning only."""
    tracks: list[dict[str, float | int]] = []
    next_id = 1
    matched_total = 0
    new_total = 0
    max_jump = 0.0

    for row in rows:
        candidates = [c for c in row.get("candidates", []) if c.get("accepted")]
        used: set[int] = set()
        for cand in sorted(candidates, key=lambda c: (-float(c.get("area", 0)), -float(c.get("peakBrightness", 0)))):
            cx = float(cand.get("centroidX", 0.0))
            cy = float(cand.get("centroidY", 0.0))
            best_index = -1
            best_dist = max_dist + 1.0
            for index, track in enumerate(tracks):
                if index in used:
                    continue
                dist = math.hypot(cx - float(track["x"]), cy - float(track["y"]))
                if dist < best_dist:
                    best_index = index
                    best_dist = dist

            if best_index >= 0 and best_dist <= max_dist:
                tracks[best_index]["x"] = cx
                tracks[best_index]["y"] = cy
                tracks[best_index]["lastFrame"] = int(row.get("frame", 0) or 0)
                used.add(best_index)
                matched_total += 1
                max_jump = max(max_jump, best_dist)
            else:
                tracks.append({"id": next_id, "x": cx, "y": cy, "lastFrame": int(row.get("frame", 0) or 0)})
                next_id += 1
                new_total += 1

    return {
        "nearestMaxDist": max_dist,
        "nearestMatched": matched_total,
        "nearestNewTracks": new_total,
        "nearestTrackCount": len(tracks),
        "nearestMaxJump": max_jump,
    }


def write_frame_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = [
        "frame",
        "recorder_seq",
        "accepted_count",
        "component_count",
        "hu_reject_count",
        "best_center_x",
        "best_center_y",
        "best_area",
        "best_peak",
        "best_mean_brightness",
    ]
    with path.open("w", encoding="utf-8", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            accepted = [c for c in row.get("candidates", []) if c.get("accepted")]
            hu_reject_count = sum(1 for c in row.get("candidates", []) if c.get("rejectReason") == "hu_high")
            best = max(accepted, key=lambda c: (float(c.get("area", 0)), float(c.get("peakBrightness", 0))), default={})
            writer.writerow(
                {
                    "frame": row.get("frame", ""),
                    "recorder_seq": row.get("recorder_seq", ""),
                    "accepted_count": row.get("acceptedCount", 0),
                    "component_count": row.get("componentCount", 0),
                    "hu_reject_count": hu_reject_count,
                    "best_center_x": best.get("centerX", ""),
                    "best_center_y": best.get("centerY", ""),
                    "best_area": best.get("area", ""),
                    "best_peak": best.get("peakBrightness", ""),
                    "best_mean_brightness": best.get("meanBrightness", ""),
                }
            )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jsonl", type=Path, required=True)
    parser.add_argument("--out-summary", type=Path, required=True)
    parser.add_argument("--out-frames-csv", type=Path, required=True)
    parser.add_argument("--nearest-max-dist", type=float, default=15.0)
    args = parser.parse_args()

    rows = read_jsonl(args.jsonl)
    accepted_counts = [int(row.get("acceptedCount", 0)) for row in rows]
    component_counts = [int(row.get("componentCount", 0)) for row in rows]
    reject_reasons = Counter(
        str(c.get("rejectReason", ""))
        for row in rows
        for c in row.get("candidates", [])
    )
    accepted = [c for row in rows for c in row.get("candidates", []) if c.get("accepted")]

    summary = {
        "jsonl": str(args.jsonl),
        "frames": len(rows),
        "widths": sorted({row.get("width", "") for row in rows}),
        "heights": sorted({row.get("height", "") for row in rows}),
        "low": rows[0].get("low") if rows else None,
        "high": rows[0].get("high") if rows else None,
        "areaMin": rows[0].get("areaMin") if rows else None,
        "areaMax": rows[0].get("areaMax") if rows else None,
        "huEnabled": rows[0].get("huEnabled") if rows else None,
        "huMax": rows[0].get("huMax") if rows else None,
        "huAreaMin": rows[0].get("huAreaMin") if rows else None,
        "acceptedCountHist": dict(sorted(Counter(accepted_counts).items())),
        "componentCountMax": max(component_counts) if component_counts else 0,
        "zeroAcceptedFrames": sum(1 for value in accepted_counts if value == 0),
        "longestZeroAcceptedRun": longest_zero_run(accepted_counts),
        "rejectReasons": dict(sorted(reject_reasons.items())),
        "acceptedAreaMin": min((int(c.get("area", 0)) for c in accepted), default=0),
        "acceptedAreaMax": max((int(c.get("area", 0)) for c in accepted), default=0),
        "acceptedPeakMin": min((int(c.get("peakBrightness", 0)) for c in accepted), default=0),
        "acceptedPeakMax": max((int(c.get("peakBrightness", 0)) for c in accepted), default=0),
    }
    summary.update(nearest_track_stats(rows, args.nearest_max_dist))

    args.out_summary.parent.mkdir(parents=True, exist_ok=True)
    args.out_summary.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    write_frame_csv(args.out_frames_csv, rows)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
