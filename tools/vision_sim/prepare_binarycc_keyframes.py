#!/usr/bin/env python3
"""Create a keyframe GT CSV template for BinaryCC evaluation."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


FIELDS = ["scene", "capture", "frame", "visible", "target_count", "cx", "cy", "angle_deg", "target_id", "notes"]


def read_frames(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as fp:
        return list(csv.DictReader(fp))


def pick_evenly(rows: list[dict[str, str]], count: int) -> list[dict[str, str]]:
    if count <= 0 or not rows:
        return []
    if count >= len(rows):
        return rows

    picks: list[dict[str, str]] = []
    last = -1
    for i in range(count):
        index = round(i * (len(rows) - 1) / max(1, count - 1))
        if index == last and index + 1 < len(rows):
            index += 1
        picks.append(rows[index])
        last = index
    return picks


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames-csv", type=Path, required=True)
    parser.add_argument("--scene", choices=["chevron", "beacon"], required=True)
    parser.add_argument("--capture", required=True)
    parser.add_argument("--count", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    rows = pick_evenly(read_frames(args.frames_csv), args.count)
    args.out.parent.mkdir(parents=True, exist_ok=True)

    with args.out.open("w", encoding="utf-8", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=FIELDS)
        writer.writeheader()
        for row in rows:
            frame_id = row.get("seq") or Path(row.get("file", "")).stem
            writer.writerow(
                {
                    "scene": args.scene,
                    "capture": args.capture,
                    "frame": frame_id,
                    "visible": "",
                    "target_count": "",
                    "cx": "",
                    "cy": "",
                    "angle_deg": "" if args.scene == "chevron" else "",
                    "target_id": "" if args.scene == "chevron" else "0",
                    "notes": row.get("file", ""),
                }
            )

    print(f"wrote {len(rows)} keyframe rows to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
