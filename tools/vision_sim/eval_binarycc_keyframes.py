#!/usr/bin/env python3
"""Evaluate BinaryCC JSONL output against keyframe GT CSV."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean


def parse_bool(text: str) -> bool:
    return str(text).strip().lower() in {"1", "true", "yes", "y", "visible"}


def parse_float(text: str) -> float | None:
    text = str(text).strip()
    if not text:
        return None
    return float(text)


def percentile(values: list[float], pct: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = math.ceil((pct / 100.0) * len(ordered)) - 1
    index = max(0, min(index, len(ordered) - 1))
    return ordered[index]


def angle_error_deg(a: float, b: float) -> float:
    diff = (a - b + 180.0) % 360.0 - 180.0
    return abs(diff)


def load_jsonl(path: Path) -> dict[str, dict]:
    out: dict[str, dict] = {}
    with path.open("r", encoding="utf-8") as fp:
        for line in fp:
            if not line.strip():
                continue
            obj = json.loads(line)
            out[str(obj.get("frame", ""))] = obj
    return out


def accepted_candidates(frame_obj: dict) -> list[dict]:
    candidates = [c for c in frame_obj.get("candidates", []) if c.get("accepted")]
    return sorted(candidates, key=lambda c: c.get("area", 0), reverse=True)


def full_frame_stats(detections: dict[str, dict]) -> dict:
    counts: list[int] = []
    longest_zero_run = 0
    current_zero_run = 0

    def frame_sort_key(item: tuple[str, dict]) -> tuple[int, str]:
        frame, _ = item
        try:
            return int(frame), frame
        except ValueError:
            return 0, frame

    for _, frame_obj in sorted(detections.items(), key=frame_sort_key):
        count = len(accepted_candidates(frame_obj))
        counts.append(count)
        if count == 0:
            current_zero_run += 1
            longest_zero_run = max(longest_zero_run, current_zero_run)
        else:
            current_zero_run = 0

    return {
        "total_frames": len(counts),
        "accepted_count_min": min(counts) if counts else None,
        "accepted_count_max": max(counts) if counts else None,
        "accepted_count_mean": mean(counts) if counts else None,
        "longest_zero_accepted_run": longest_zero_run,
    }


def load_gt(path: Path) -> dict[str, list[dict[str, str]]]:
    grouped: dict[str, list[dict[str, str]]] = {}
    with path.open("r", encoding="utf-8-sig", newline="") as fp:
        for row in csv.DictReader(fp):
            frame = str(row.get("frame", "")).strip()
            if not frame:
                continue
            grouped.setdefault(frame, []).append(row)
    return grouped


def eval_chevron(detections: dict[str, dict], gt: dict[str, list[dict[str, str]]]) -> dict:
    visible_count = 0
    visible_detected = 0
    invisible_frames = 0
    false_positive_frames = 0
    center_errors: list[float] = []
    angle_errors: list[float] = []
    flips = 0

    for frame, rows in gt.items():
        row = rows[0]
        if not str(row.get("visible", "")).strip():
            continue
        visible = parse_bool(row.get("visible", ""))
        candidates = accepted_candidates(detections.get(frame, {}))

        if visible:
            visible_count += 1
            if candidates:
                visible_detected += 1
                cx = parse_float(row.get("cx", ""))
                cy = parse_float(row.get("cy", ""))
                angle = parse_float(row.get("angle_deg", ""))
                best = candidates[0]
                if cx is not None and cy is not None:
                    bx, by = best.get("centroid", [None, None])
                    if bx is not None and by is not None:
                        center_errors.append(math.hypot(float(bx) - cx, float(by) - cy))
                if angle is not None and best.get("orientationDeg") is not None:
                    err = angle_error_deg(float(best["orientationDeg"]), angle)
                    angle_errors.append(err)
                    if err > 90.0:
                        flips += 1
        else:
            invisible_frames += 1
            if candidates:
                false_positive_frames += 1

    detect_rate = visible_detected / visible_count if visible_count else None
    fp_per_frame = false_positive_frames / invisible_frames if invisible_frames else 0.0
    return {
        "visible_keyframes": visible_count,
        "visible_detected": visible_detected,
        "detection_rate": detect_rate,
        "false_positive_frames": false_positive_frames,
        "false_positive_per_invisible_keyframe": fp_per_frame,
        "center_error_p90": percentile(center_errors, 90.0),
        "center_error_mean": mean(center_errors) if center_errors else None,
        "angle_error_p90": percentile(angle_errors, 90.0),
        "angle_error_mean": mean(angle_errors) if angle_errors else None,
        "orientation_flip_count": flips,
        "pass": (
            (detect_rate is not None)
            and (detect_rate >= 0.95)
            and (fp_per_frame <= 0.1)
            and ((percentile(center_errors, 90.0) or 9999.0) <= 6.0)
            and ((percentile(angle_errors, 90.0) or 9999.0) <= 12.0)
            and (0 == flips)
        ),
    }


def greedy_match(gt_points: list[tuple[float, float]], candidates: list[dict], max_dist: float) -> tuple[int, int, int]:
    unmatched = set(range(len(candidates)))
    matches = 0

    for gx, gy in gt_points:
        best_index = None
        best_dist = max_dist
        for index in list(unmatched):
            cx, cy = candidates[index].get("centroid", [None, None])
            if cx is None or cy is None:
                continue
            dist = math.hypot(float(cx) - gx, float(cy) - gy)
            if dist <= best_dist:
                best_dist = dist
                best_index = index
        if best_index is not None:
            matches += 1
            unmatched.remove(best_index)

    false_pos = len(unmatched)
    false_neg = len(gt_points) - matches
    return matches, false_pos, false_neg


def eval_beacon(detections: dict[str, dict], gt: dict[str, list[dict[str, str]]]) -> dict:
    total_matches = 0
    total_fp = 0
    total_fn = 0
    keyframes = 0
    count_correct = 0

    for frame, rows in gt.items():
        candidates = accepted_candidates(detections.get(frame, {}))
        points: list[tuple[float, float]] = []
        expected_count = None
        has_labeled_rows = False

        for row in rows:
            if not str(row.get("visible", "")).strip():
                continue
            has_labeled_rows = True
            expected_count = int(parse_float(row.get("target_count", "")) or 0)
            if not parse_bool(row.get("visible", "")):
                expected_count = 0
                continue
            cx = parse_float(row.get("cx", ""))
            cy = parse_float(row.get("cy", ""))
            if cx is not None and cy is not None:
                points.append((cx, cy))

        if (not has_labeled_rows) or (expected_count is None):
            continue

        keyframes += 1
        if len(candidates) == expected_count:
            count_correct += 1

        if points:
            matches, fp, fn = greedy_match(points, candidates, 15.0)
        else:
            matches = min(expected_count, len(candidates))
            fp = max(0, len(candidates) - expected_count)
            fn = max(0, expected_count - len(candidates))

        total_matches += matches
        total_fp += fp
        total_fn += fn

    precision = total_matches / (total_matches + total_fp) if (total_matches + total_fp) else None
    recall = total_matches / (total_matches + total_fn) if (total_matches + total_fn) else None
    fp_per_frame = total_fp / keyframes if keyframes else None
    count_accuracy = count_correct / keyframes if keyframes else None
    return {
        "keyframes": keyframes,
        "matches": total_matches,
        "false_positive": total_fp,
        "false_negative": total_fn,
        "precision": precision,
        "recall": recall,
        "false_positive_per_keyframe": fp_per_frame,
        "target_count_accuracy": count_accuracy,
        "pass": (
            (precision is not None)
            and (recall is not None)
            and (fp_per_frame is not None)
            and (count_accuracy is not None)
            and (precision >= 0.95)
            and (recall >= 0.90)
            and (fp_per_frame <= 0.15)
            and (count_accuracy >= 0.90)
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jsonl", type=Path, required=True)
    parser.add_argument("--gt", type=Path, required=True)
    parser.add_argument("--scene", choices=["chevron", "beacon"], required=True)
    parser.add_argument("--out-report", type=Path, required=True)
    parser.add_argument("--enforce", action="store_true")
    args = parser.parse_args()

    detections = load_jsonl(args.jsonl)
    gt = load_gt(args.gt)
    report = eval_chevron(detections, gt) if args.scene == "chevron" else eval_beacon(detections, gt)
    report["full_frame_stats"] = full_frame_stats(detections)
    report["scene"] = args.scene
    report["jsonl"] = str(args.jsonl)
    report["gt"] = str(args.gt)

    args.out_report.parent.mkdir(parents=True, exist_ok=True)
    args.out_report.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if (report.get("pass") or not args.enforce) else 1


if __name__ == "__main__":
    raise SystemExit(main())
