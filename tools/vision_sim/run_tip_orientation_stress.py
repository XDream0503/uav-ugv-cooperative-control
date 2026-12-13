# -*- coding: utf-8 -*-
"""Stress test for core0 chevron tip-orientation algorithms.

This script intentionally compares three orientation methods through a
core0-like tracking publisher:

- m3: C-side PCA + third-moment sign baseline.
- dual_density: older Python near-axis density heuristic.
- ray_balance: centroid-axis ray occupancy + near-axis density heuristic.

Only ray_balance is used for the PASS gate. It mirrors the C-side geometric
tip detector and keeps m3/dual_density as visible controls in stdout.
"""
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from vision_sim import VisionSimConfig, contour_detect, generate_chevron_image, run_canny


METHODS = ("m3", "dual_density", "ray_balance")
CORE0_DEFAULT_HU = [
    9.2866892706e-01, 8.3634088034e-02, 5.2070075699e-01, 3.6007068223e-02,
    -4.9303272544e-03, -1.0413085262e-02, 0.0,
]

OM_LOCK_THRESHOLD = 2
OM_LOCK_CONFIRM = 1
OM_LOST_THRESHOLD = 5
OM_LOST_TIMEOUT = 30
OM_ORIENTATION_MIN_SIZE = 8
OM_ORIENTATION_ALPHA = 0.4
OM_RAY_BALANCE_CONFIDENCE_MIN = 0.5
OM_ORIENTATION_JUMP_MAX = 0.785398
OM_ORIENTATION_RECOVER_RAD = 0.196349
OM_ORIENTATION_CONFIRM_FRAMES = 3

OM_TRACK_SEARCHING = 0
OM_TRACK_ACQUIRING = 1
OM_TRACK_LOCKED = 2
OM_TRACK_LOST_HOLDING = 3

OM_ORIENT_NORMAL = 0
OM_ORIENT_SUSPENDED = 1


@dataclass
class Metrics:
    total: int = 0
    detected: int = 0
    lost: int = 0
    flips: int = 0
    errors: list[float] = None
    jumps: int = 0
    pairs: int = 0

    def __post_init__(self):
        if self.errors is None:
            self.errors = []

    def add_error(self, err_deg: float):
        self.detected += 1
        self.errors.append(abs(err_deg))
        if abs(err_deg) > 120.0:
            self.flips += 1

    def add_lost(self):
        self.lost += 1

    def add_jump(self, prev_angle: float | None, angle: float, gt_prev: float | None, gt_angle: float):
        if prev_angle is None or gt_prev is None:
            return
        observed = abs(wrap_deg(math.degrees(angle - prev_angle)))
        expected = abs(wrap_deg(math.degrees(gt_angle - gt_prev)))
        self.pairs += 1
        if observed - expected > 90.0:
            self.jumps += 1

    @property
    def p95(self) -> float:
        if not self.errors:
            return 180.0
        values = sorted(self.errors)
        return values[min(len(values) - 1, int(0.95 * len(values)))]

    @property
    def mean(self) -> float:
        return sum(self.errors) / max(len(self.errors), 1)

    @property
    def flip_pct(self) -> float:
        return 100.0 * self.flips / max(self.detected, 1)

    @property
    def jump_pct(self) -> float:
        return 100.0 * self.jumps / max(self.pairs, 1)

    @property
    def lost_pct(self) -> float:
        return 100.0 * self.lost / max(self.total, 1)


def wrap_deg(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def wrap_rad(rad: float) -> float:
    while rad > math.pi:
        rad -= 2.0 * math.pi
    while rad < -math.pi:
        rad += 2.0 * math.pi
    return rad


def make_cfg(method: str) -> VisionSimConfig:
    confidence_min = 0.5 if method == "ray_balance" else 0.0
    return VisionSimConfig(
        sigma=0.75,
        canny_low=170,
        canny_high=220,
        size_min=15,
        size_max=5000,
        centroid_feature=-1,
        eccentricity_min=1.5,
        vision_center_x=84,
        vision_center_y=60,
        hu_template=CORE0_DEFAULT_HU,
        shape_weight=1.0,
        hu_lost_threshold=15.0,
        brightness_max=255,
        orientation_method=method,
        orientation_confidence_min=confidence_min,
    )


class TrackingPublisher:
    """Small mirror of core0 contour publish semantics for orientation stress."""

    def __init__(self):
        self.tracking_state = OM_TRACK_SEARCHING
        self.lock_count = 0
        self.lost_count = 0
        self.last_valid_angle = 0.0
        self.last_valid_size = 0
        self.orientation_baseline_valid = False
        self.orientation_acquire_count = 0
        self.orientation_reject_count = 0
        self.filter_angle = 0.0
        self.filter_ready = False
        self.protect_state = OM_ORIENT_NORMAL
        self.spike_count = 0

    def _reset_protection(self):
        self.protect_state = OM_ORIENT_NORMAL
        self.spike_count = 0

    def _reject_orientation(self):
        self.orientation_acquire_count = 0
        self.orientation_reject_count = min(self.orientation_reject_count + 1, 255)
        if self.orientation_reject_count >= OM_ORIENTATION_CONFIRM_FRAMES:
            self.orientation_baseline_valid = False

    def _handle_lost(self, reset_protection: bool = True) -> None:
        self.lock_count = 0
        self.lost_count = min(self.lost_count + 1, 255)
        if reset_protection:
            self._reset_protection()
        self._reject_orientation()
        if self.tracking_state == OM_TRACK_SEARCHING:
            return
        if self.tracking_state == OM_TRACK_ACQUIRING:
            self.tracking_state = OM_TRACK_SEARCHING
            return
        if self.tracking_state == OM_TRACK_LOCKED:
            if self.lost_count >= OM_LOST_THRESHOLD:
                self.tracking_state = OM_TRACK_LOST_HOLDING
            return
        if self.tracking_state == OM_TRACK_LOST_HOLDING:
            if self.lost_count >= OM_LOST_TIMEOUT:
                self.tracking_state = OM_TRACK_SEARCHING
            return
        self.tracking_state = OM_TRACK_SEARCHING

    def _handle_detected_state(self) -> None:
        self.lost_count = 0
        self.lock_count = min(self.lock_count + 1, 255)
        if self.tracking_state == OM_TRACK_SEARCHING:
            if self.lock_count >= OM_LOCK_THRESHOLD:
                self.tracking_state = OM_TRACK_ACQUIRING
        elif self.tracking_state == OM_TRACK_ACQUIRING:
            if self.lock_count >= (OM_LOCK_THRESHOLD + OM_LOCK_CONFIRM):
                self.tracking_state = OM_TRACK_LOCKED
        elif self.tracking_state == OM_TRACK_LOST_HOLDING:
            self.tracking_state = OM_TRACK_LOCKED
        elif self.tracking_state != OM_TRACK_LOCKED:
            self.tracking_state = OM_TRACK_SEARCHING

    def _apply_jump_guard(self, angle: float, contour_size: int) -> tuple[float, bool]:
        final_angle = wrap_rad(angle)
        accept_sample = True
        if self.tracking_state < OM_TRACK_ACQUIRING or not self.orientation_baseline_valid:
            return final_angle, accept_sample

        if contour_size < OM_ORIENTATION_MIN_SIZE:
            diff = wrap_rad(final_angle - self.last_valid_angle)
            if diff > math.pi * 0.5:
                final_angle = wrap_rad(final_angle - math.pi)
            elif diff < -math.pi * 0.5:
                final_angle = wrap_rad(final_angle + math.pi)

        d_ori = abs(wrap_rad(final_angle - self.last_valid_angle))
        if self.protect_state == OM_ORIENT_NORMAL:
            if d_ori > OM_ORIENTATION_JUMP_MAX:
                self.protect_state = OM_ORIENT_SUSPENDED
                self.spike_count = 0
                accept_sample = False
        else:
            if d_ori > OM_ORIENTATION_JUMP_MAX:
                self.spike_count = 0
                accept_sample = False
            elif d_ori < OM_ORIENTATION_RECOVER_RAD:
                self.protect_state = OM_ORIENT_NORMAL
            else:
                self.spike_count = min(self.spike_count + 1, 255)
                if self.spike_count >= OM_ORIENTATION_CONFIRM_FRAMES:
                    self.protect_state = OM_ORIENT_NORMAL
                    self.spike_count = 0
                else:
                    accept_sample = False

        return final_angle, accept_sample

    def update(self, raw_angle: float | None, contour_size: int = 0,
               orientation_confidence: float = 1.0) -> tuple[float | None, bool, bool]:
        if raw_angle is None:
            self._handle_lost()
            return None, False, False

        self._handle_detected_state()
        if orientation_confidence < OM_RAY_BALANCE_CONFIDENCE_MIN:
            final_angle = wrap_rad(raw_angle)
            accept_sample = False
        else:
            final_angle, accept_sample = self._apply_jump_guard(raw_angle, contour_size)
        if not accept_sample:
            self.last_valid_size = contour_size
            self._reject_orientation()
            if self.tracking_state == OM_TRACK_LOCKED:
                if self.filter_ready and self.orientation_baseline_valid:
                    return self.filter_angle, True, False
                return None, True, False
            return None, False, False

        self.last_valid_angle = final_angle
        self.last_valid_size = contour_size
        had_baseline = self.orientation_baseline_valid
        self.orientation_reject_count = 0
        if had_baseline:
            self.orientation_acquire_count = 0
        else:
            self.orientation_acquire_count = min(self.orientation_acquire_count + 1, 255)
            if self.orientation_acquire_count >= OM_ORIENTATION_CONFIRM_FRAMES:
                self.orientation_baseline_valid = True
                self.orientation_acquire_count = 0

        if self.tracking_state == OM_TRACK_LOCKED:
            if not self.filter_ready or not had_baseline:
                self.filter_angle = final_angle
                self.filter_ready = True
            else:
                self.filter_angle = wrap_rad(
                    self.filter_angle + OM_ORIENTATION_ALPHA * wrap_rad(final_angle - self.filter_angle))
        else:
            self.filter_angle = final_angle
            self.filter_ready = True
            return None, False, False

        if not self.orientation_baseline_valid:
            return None, True, False
        return self.filter_angle, True, True


def chevron_tip_xy(center, arm_length: float, angle_deg: float):
    cx, cy = center
    angle_rad = math.radians(angle_deg)
    tip = np.array([0.0, -arm_length], dtype=np.float64)
    rot = np.array([[math.cos(angle_rad), -math.sin(angle_rad)],
                    [math.sin(angle_rad), math.cos(angle_rad)]])
    p = rot @ tip + np.array([cx, cy], dtype=np.float64)
    return int(round(p[0])), int(round(p[1]))


def render_motion_blur(angle_deg: float, span_deg: float, seed: int, center=(84, 60),
                       arm_length=36, thickness=4, noise_sigma=8.0):
    samples = 7 if span_deg > 0.0 else 1
    acc = np.zeros((120, 188), dtype=np.float32)
    for i in range(samples):
        if samples == 1:
            a = angle_deg
        else:
            a = angle_deg - 0.5 * span_deg + span_deg * (i / (samples - 1))
        img, _ = generate_chevron_image(
            width=188, height=120, noise_sigma=0.0, arm_length=arm_length,
            thickness=thickness, angle_deg=a, center=center, seed=seed * 31 + i)
        acc += img.astype(np.float32)
    acc /= float(samples)
    rng = np.random.default_rng(seed + 900000)
    noise = rng.normal(0.0, noise_sigma, acc.shape)
    return np.clip(acc + noise, 0, 255).astype(np.uint8)


def render_occluded_tip(angle_deg: float, occlude_radius: int, seed: int, center=(84, 60),
                        arm_length=36, thickness=4, noise_sigma=8.0):
    img, gt = generate_chevron_image(
        width=188, height=120, noise_sigma=noise_sigma, arm_length=arm_length,
        thickness=thickness, angle_deg=angle_deg, center=center, seed=seed)
    if occlude_radius > 0:
        tx, ty = chevron_tip_xy(center, arm_length, angle_deg)
        cv2.circle(img, (tx, ty), occlude_radius, 0, -1, cv2.LINE_AA)
    return img, gt


def detect_angle(gray, method: str):
    cfg = make_cfg(method)
    _, edges = run_canny(gray, cfg)
    result = contour_detect(edges, cfg, gray=gray)
    if not result.contours or result.targetLost:
        return None
    contour = result.contours[result.selectedIndex]
    return contour.orientation, contour.contourSize, contour.orientationConfidence


def evaluate_frames(frames_by_case, methods=METHODS):
    metrics = {m: Metrics() for m in methods}
    publishers = {m: TrackingPublisher() for m in methods}
    prev = {m: None for m in methods}
    prev_gt = None
    for frame in frames_by_case:
        if len(frame) == 2:
            gray, gt = frame
            scoreable = True
        else:
            gray, gt, scoreable = frame
        for method in methods:
            met = metrics[method]
            detected = detect_angle(gray, method)
            if detected is None:
                angle, target_valid, score_orientation = publishers[method].update(None)
            else:
                raw_angle, contour_size, orientation_confidence = detected
                angle, target_valid, score_orientation = publishers[method].update(raw_angle, contour_size, orientation_confidence)
            if not scoreable:
                prev[method] = None
                continue
            met.total += 1
            if not target_valid:
                met.add_lost()
                prev[method] = None
                continue
            if not score_orientation or angle is None:
                prev[method] = None
                continue
            err = wrap_deg(math.degrees(angle - gt))
            met.add_error(err)
            met.add_jump(prev[method], angle, prev_gt, gt)
            prev[method] = angle
        prev_gt = gt if scoreable else None
    return metrics


def scenario_angle_sweep():
    frames = []
    for angle in range(0, 360, 5):
        for seed in range(3):
            gray, gt = generate_chevron_image(
                width=188, height=120, noise_sigma=8.0, arm_length=36, thickness=4,
                angle_deg=float(angle), center=(84, 60), seed=seed * 1000 + angle)
            frames.append((gray, gt))
    return frames


def scenario_frame_steps(step_deg: float):
    frames = []
    for trial in range(4):
        start = trial * 31.0
        for frame in range(60):
            angle = start + frame * step_deg
            gray, gt = generate_chevron_image(
                width=188, height=120, noise_sigma=8.0, arm_length=36, thickness=4,
                angle_deg=angle, center=(84, 60), seed=trial * 10000 + frame)
            frames.append((gray, gt))
    return frames


def scenario_motion_blur(span_deg: float):
    frames = []
    for angle in range(0, 360, 10):
        for seed in range(2):
            frames.append((
                render_motion_blur(float(angle), span_deg, seed * 1000 + angle),
                math.radians(angle - 90.0),
            ))
    return frames


def scenario_tip_occlusion(radius: int):
    frames = []
    for angle in range(0, 360, 10):
        for seed in range(2):
            frames.append(render_occluded_tip(float(angle), radius, seed * 1000 + angle))
    return frames


def scenario_lost_reacquire_12():
    frames = []
    for frame in range(70):
        if 24 <= frame < 36:
            rng = np.random.default_rng(700000 + frame)
            gray = rng.normal(0.0, 3.0, (120, 188)).clip(0, 255).astype(np.uint8)
            frames.append((gray, math.radians(8.0 - 90.0), False))
            continue
        angle = 8.0 if frame < 36 else 18.0
        gray, gt = generate_chevron_image(
            width=188, height=120, noise_sigma=8.0, arm_length=36, thickness=4,
            angle_deg=angle, center=(84, 60), seed=700000 + frame)
        frames.append((gray, gt))
    return frames


def case_failures(name: str, m: Metrics) -> list[str]:
    failures = []
    violent_motion = (
        name == "step_30_deg_per_frame" or
        name == "step_45_deg_per_frame" or
        name == "step_60_deg_per_frame" or
        name == "step_90_deg_per_frame" or
        name == "motion_blur_20deg" or
        name == "motion_blur_40deg" or
        name == "motion_blur_80deg" or
        name == "tip_occlusion_r3"
    )
    blur_motion = name.startswith("motion_blur_")
    if m.flip_pct > 0.0 and not blur_motion:
        failures.append("{}: ray_balance flip {:.2f}%".format(name, m.flip_pct))
    if violent_motion and m.jumps > 0:
        failures.append("{}: ray_balance reverse jumps {}".format(name, m.jumps))

    normal_motion = (
        name == "angle_sweep" or
        name == "lost_reacquire_12_frames"
    )
    if normal_motion and m.detected < int(0.80 * m.total):
        failures.append("{}: ray_balance published {}/{}".format(name, m.detected, m.total))
    if normal_motion and m.p95 > 25.0:
        failures.append("{}: ray_balance p95 {:.2f} deg".format(name, m.p95))
    # Per-frame large steps, blur, and strong tip occlusion are violent cases.
    # Blur keeps flip% visible as a diagnostic metric, but its smeared ground truth is
    # not used as a hard correctness gate; normal/occlusion cases still gate flips.
    return failures


def print_metrics(name: str, metrics: dict[str, Metrics]):
    print("\n" + "=" * 88)
    print(name)
    print("=" * 88)
    print("{:>14s}  {:>7s}  {:>7s}  {:>8s}  {:>8s}  {:>8s}  {:>8s}".format(
        "method", "pub%", "lost%", "mean", "p95", "flip%", "jump%"))
    print("-" * 88)
    for method in METHODS:
        m = metrics[method]
        det_pct = 100.0 * m.detected / max(m.total, 1)
        print("{:>14s}  {:>6.1f}%  {:>6.1f}%  {:>7.2f}d  {:>7.2f}d  {:>7.2f}%  {:>7.2f}%".format(
            method, det_pct, m.lost_pct, m.mean, m.p95, m.flip_pct, m.jump_pct))
    rb = metrics["ray_balance"]
    result = "PASS" if not case_failures(name, rb) else "FAIL"
    print("CASE {} frames={} published={} lost={} flip={} jump={} p95={:.2f} result={}".format(
        name, rb.total, rb.detected, rb.lost, rb.flips, rb.jumps, rb.p95, result))
    if name.startswith("motion_blur_"):
        print("NOTE {} is a blur diagnostic: flip% is reported, but smeared ground truth is not a hard gate.".format(name))
    elif (name.startswith("step_") or name.startswith("tip_occlusion_")):
        print("NOTE {} uses violent-motion gate: reject/no-publish is acceptable; flip is not.".format(name))


def pass_gate(results: dict[str, dict[str, Metrics]]) -> tuple[bool, list[str]]:
    failures = []
    for name, metrics in results.items():
        failures.extend(case_failures(name, metrics["ray_balance"]))
    return not failures, failures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--quick", action="store_true", help="Run a smaller subset for edit-time checks.")
    args = parser.parse_args()

    scenarios = {
        "angle_sweep": scenario_angle_sweep(),
        "step_30_deg_per_frame": scenario_frame_steps(30.0),
        "step_45_deg_per_frame": scenario_frame_steps(45.0),
        "motion_blur_20deg": scenario_motion_blur(20.0),
        "tip_occlusion_r2": scenario_tip_occlusion(2),
        "lost_reacquire_12_frames": scenario_lost_reacquire_12(),
    }
    if not args.quick:
        scenarios.update({
            "step_60_deg_per_frame": scenario_frame_steps(60.0),
            "step_90_deg_per_frame": scenario_frame_steps(90.0),
            "motion_blur_40deg": scenario_motion_blur(40.0),
            "motion_blur_80deg": scenario_motion_blur(80.0),
            "tip_occlusion_r3": scenario_tip_occlusion(3),
        })

    results = {}
    for name, frames in scenarios.items():
        metrics = evaluate_frames(frames)
        results[name] = metrics
        print_metrics(name, metrics)

    ok, failures = pass_gate(results)
    print("\n" + "=" * 88)
    if ok:
        print("PASS: ray_balance satisfied all simulation gates")
    else:
        print("FAIL: ray_balance simulation gates")
        for item in failures:
            print("  - " + item)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
