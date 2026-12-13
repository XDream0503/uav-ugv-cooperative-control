# -*- coding: utf-8 -*-
"""
Beacon temporal-consistency tracking prototype + anti-glint validation.

Validates the "时间一致性跟踪" layer planned on top of single-frame om_beacon:
single-frame beacon_detect has occasional FP (transient glint that happens to
look round) and FN (small/fragmented real beacon momentarily missed). This
prototype adds cross-frame association + position/size continuity gating +
stability counting (confirm after N consecutive hits, drop after M misses) and
measures whether it removes single-frame FP/FN.

This is a PC prototype to fix the tracking design BEFORE porting to firmware
(core1 vision/beaconTrack.c). Mirrors what the C tracker will do.

Usage:
    .venv/Scripts/python tools/vision_sim/run_beacon_tracking_test.py
"""
from __future__ import annotations

import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from vision_sim import BeaconSimConfig, beacon_detect, run_canny, VisionSimConfig

# Reuse the retained synthetic fixture (IR beacons + non-closed artifacts).
from beacon_scene_fixture import (
    W, H, SIGMA, LOW, HIGH, SIZE_MIN, SIZE_MAX, ECC_MAX,
    BRIGHTNESS_MIN, MAX_ENDPOINTS,
    draw_filled_ellipse as _draw_filled_ellipse,
    draw_streak as _draw_streak,
    bounce_clamp as _bounce_clamp,
    NOISE_SIGMA,
)
from beacon_tracking_model import (
    EDGE_BANDS_C1,
    EDGE_BANDS_C3,
    EDGE_HOLD_MS,
    BeaconTracker as SharedBeaconTracker,
    Detection as SharedDetection,
)


ROOT = Path(__file__).resolve().parents[2]
CORE1_CODE = ROOT / "core1_cyt4bb7" / "project" / "code"


def _macro_number(text: str, name: str) -> float:
    match = re.search(
        rf"^\s*#define\s+{re.escape(name)}\s+\(\s*([-+0-9.eE]+)f?u?\s*\)",
        text,
        re.MULTILINE,
    )
    assert match is not None, f"missing macro {name}"
    return float(match.group(1))


def verify_core1_photo_defaults() -> None:
    detect = (CORE1_CODE / "config" / "configBeaconDetect.h").read_text(encoding="utf-8")
    track = (CORE1_CODE / "config" / "configBeaconTrack.h").read_text(encoding="utf-8")
    planning = (CORE1_CODE / "config" / "configBeaconPlanning.h").read_text(encoding="utf-8")
    fusion = (CORE1_CODE / "config" / "configBeaconFusion.h").read_text(encoding="utf-8")
    schema = (CORE1_CODE / "vision" / "visionParamsFlashSchemaInternal.h").read_text(encoding="utf-8")
    params = (CORE1_CODE / "vision" / "visionParams.c").read_text(encoding="utf-8")
    persistence = (CORE1_CODE / "vision" / "visionParamsPersistence.c").read_text(encoding="utf-8")
    navigator = (CORE1_CODE / "planning" / "beaconNavigator.c").read_text(encoding="utf-8")
    menu = (CORE1_CODE / "app" / "menuModel.c").read_text(encoding="utf-8")
    core3_owner = (CORE1_CODE / "comm" / "observerLinkConfigCore1.c").read_text(encoding="utf-8")
    protocol = (CORE1_CODE / "comm" / "observerLinkProtocol.c").read_text(encoding="utf-8")
    core3_protocol = (
        ROOT / "core3_cyt4bb7" / "project" / "code" / "comm" / "observerLinkProtocol.c"
    ).read_text(encoding="utf-8")
    core4_protocol = (
        ROOT / "core4_cyt4bb7" / "project" / "code" / "comm" / "observerLinkProtocol.c"
    ).read_text(encoding="utf-8")
    core3_pipeline = (
        ROOT / "core3_cyt4bb7" / "project" / "code" / "app" / "core3VisionPipeline.c"
    ).read_text(encoding="utf-8")

    assert "VISION_DETECT_MODE_DEFAULT       VISION_DETECT_MODE_LEGACY_CANNY" in detect
    for text, macro, expected in (
        (detect, "VISION_DETECT_MODE_LEGACY_CANNY", 1.0),
        (detect, "VISION_BINARY_LOW_DEFAULT", 40.0),
        (detect, "VISION_BINARY_HIGH_DEFAULT", 255.0),
        (detect, "VISION_LEGACY_CANNY_LOW_DEFAULT", 150.0),
        (detect, "VISION_LEGACY_CANNY_HIGH_DEFAULT", 200.0),
        (detect, "VISION_EXPOSURE_DEFAULT", 300.0),
        (detect, "VISION_BEACON_SIZE_MIN_DEFAULT", 1.0),
        (detect, "VISION_BEACON_SIZE_MAX_DEFAULT", 5000.0),
        (detect, "VISION_BEACON_ECC_MAX_DEFAULT", 8.0),
        (detect, "VISION_BEACON_BRIGHTNESS_MIN_DEFAULT", 40.0),
        (detect, "VISION_BEACON_MAX_ENDPOINTS_DEFAULT", 20.0),
        (detect, "VISION_BEACON_FILL_MIN_DEFAULT", 0.05),
        (detect, "VISION_BEACON_HU_MAX_DEFAULT", 60.0),
        (detect, "VISION_BEACON_HU_AREA_MIN_DEFAULT", 1.0),
        (track, "VISION_TRACK_MAX_ASSOC_DIST_DEFAULT", 14.0),
        (track, "VISION_TRACK_SIZE_RATIO_MAX_DEFAULT", 3.0),
        (track, "VISION_TRACK_CONFIRM_HITS_DEFAULT", 3.0),
        (track, "VISION_TRACK_DROP_MISSES_DEFAULT", 4.0),
        (track, "VISION_TRACK_COAST_MISSES_DEFAULT", 2.0),
        (track, "VISION_TRACK_POSITION_ALPHA_DEFAULT", 1.0),
        (track, "VISION_TRACK_SIZE_ALPHA_DEFAULT", 1.0),
        (track, "VISION_TRACK_AREA_VEL_ALPHA_DEFAULT", 0.35),
        (track, "VISION_TRACK_ASSOC_SCORE_MAX_DEFAULT", 1.75),
        (track, "VISION_TRACK_ASSOC_AREA_WEIGHT_DEFAULT", 0.45),
        (track, "VISION_TRACK_ASSOC_AREA_VEL_WEIGHT_DEFAULT", 0.35),
        (track, "VISION_TRACK_EDGE_PREDICTION_HOLD_MS_DEFAULT", 500.0),
        (track, "VISION_TRACK_BORDER_ENTER_LEFT_DEFAULT", 0.0),
        (track, "VISION_TRACK_BORDER_EXIT_LEFT_DEFAULT", 0.0),
        (track, "VISION_TRACK_BORDER_ENTER_RIGHT_DEFAULT", 0.0),
        (track, "VISION_TRACK_BORDER_EXIT_RIGHT_DEFAULT", 0.0),
        (track, "VISION_TRACK_BORDER_ENTER_TOP_DEFAULT", 0.0),
        (track, "VISION_TRACK_BORDER_EXIT_TOP_DEFAULT", 0.0),
        (track, "VISION_TRACK_BORDER_ENTER_BOTTOM_DEFAULT", 0.0),
        (track, "VISION_TRACK_BORDER_EXIT_BOTTOM_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C1_LEFT_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C1_RIGHT_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C1_TOP_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C1_BOTTOM_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_ENTER_LEFT_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_EXIT_LEFT_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_ENTER_RIGHT_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_EXIT_RIGHT_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_ENTER_TOP_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_EXIT_TOP_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_ENTER_BOTTOM_DEFAULT", 0.0),
        (track, "VISION_TRACK_CORE3_BORDER_EXIT_BOTTOM_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C3_LEFT_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C3_RIGHT_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C3_TOP_DEFAULT", 0.0),
        (track, "VISION_TRACK_EDGE_BAND_C3_BOTTOM_DEFAULT", 0.0),
        (planning, "PLANNING_KP_VX_DEFAULT", 0.0370000266),
        (planning, "PLANNING_KP_VY_DEFAULT", 0.0430000164),
        (planning, "CORE3_PLANNING_KP_VX_DEFAULT", 0.0200000014),
        (planning, "CORE3_PLANNING_KP_VY_DEFAULT", 0.0240000039),
        (planning, "PLANNING_VX_MAX_DEFAULT", 1.79999995),
        (planning, "PLANNING_VY_MAX_DEFAULT", 1.89999986),
        (planning, "PLANNING_WZ_MAX_DEFAULT", 7.80),
        (planning, "PLANNING_VX_MIN_DEFAULT", 7.4505806e-09),
        (planning, "PLANNING_VY_MIN_DEFAULT", 7.4505806e-09),
        (planning, "PLANNING_WZ_MIN_DEFAULT", 0.00),
        (planning, "PLANNING_TD_RVX_DEFAULT", 383.0),
        (planning, "PLANNING_TD_RVY_DEFAULT", 348.0),
        (planning, "PLANNING_TD_RWZ_DEFAULT", 170.0),
        (planning, "PLANNING_TD_N_DEFAULT", 5.0),
        (planning, "PLANNING_TD_VX_ENABLE_DEFAULT", 0.0),
        (planning, "PLANNING_TD_VY_ENABLE_DEFAULT", 0.0),
        (planning, "PLANNING_TD_WZ_ENABLE_DEFAULT", 0.0),
        (planning, "PLANNING_DEADZONE_ENTER_DEFAULT", 1.0),
        (planning, "PLANNING_DEADZONE_EXIT_DEFAULT", 0.0),
        (planning, "PLANNING_CORE0_POSE_MIN_CONF_DEFAULT", 0.05),
        (planning, "PLANNING_CORE0_POSE_OFFSET_X_DEFAULT", 5.0),
        (planning, "PLANNING_CORE0_POSE_OFFSET_Y_DEFAULT", -4.0),
        (planning, "PLANNING_CORE0_POSE_HEADING_OFFSET_DEFAULT", 0.0),
        (planning, "PLANNING_CORE0_POSE_HEADING_SIGN_DEFAULT", 1.0),
        (planning, "PLANNING_CORE0_POSE_HOLD_MS_DEFAULT", 3000.0),
        (planning, "PLANNING_VX_SIGN_DEFAULT", 1.0),
        (planning, "PLANNING_VY_SIGN_DEFAULT", -1.0),
        (planning, "PLANNING_WZ_SIGN_DEFAULT", -1.0),
        (fusion, "CORE3_CORE0_POSE_OFFSET_X_DEFAULT", 46.0),
        (fusion, "CORE3_CORE0_POSE_OFFSET_Y_DEFAULT", -115.0),
        (fusion, "CORE3_PLANNING_VX_SIGN_DEFAULT", -1.0),
        (fusion, "CORE3_PLANNING_VY_SIGN_DEFAULT", -1.0),
        (fusion, "CORE4_CALIBRATION_YAW_RAD_DEFAULT", 1.57079633),
        (fusion, "CORE4_CALIBRATION_MIRROR_X_DEFAULT", 0.0),
        (fusion, "CORE4_CALIBRATION_FWD_SIGN_DEFAULT", 1.0),
        (fusion, "CORE4_CALIBRATION_RIGHT_SIGN_DEFAULT", -1.0),
        (fusion, "CORE4_CORE0_POSE_OFFSET_X_DEFAULT", -11.5),
        (fusion, "CORE4_CORE0_POSE_OFFSET_Y_DEFAULT", 100.0),
        (fusion, "BEACON_MAX_BEACONS_DEFAULT", 3.0),
    ):
        assert _macro_number(text, macro) == expected, f"photo default mismatch: {macro}"

    assert _macro_number(schema, "VISION_FLASH_VERSION") == 48.0
    assert _macro_number(planning, "PLANNING_FIRST_BEACON_FORWARD_ENABLE_DEFAULT") == 0.0
    assert "stored->version == VISION_FLASH_VERSION" in persistence
    assert "recognizeV45" not in persistence and "recognizeV46" not in persistence
    assert "paramSlotStoreInit(" in persistence
    assert "paramSlotStoreInitCompatible" not in persistence
    assert "migrateCore4LegacyDefaultTuple" not in persistence
    assert "visionParamsLoadDefaults();" in persistence
    assert "VISION_PARAMS_V39_BYTES" not in persistence
    assert not (CORE1_CODE / "planning" / "beaconTargetSelector.c").exists()
    assert '"AcqCtrW"' not in menu and '"AcqCtrR"' not in menu
    assert "beaconTargetContinuityStep" in (CORE1_CODE / "app" / "core1Loop.c").read_text(encoding="utf-8")
    assert "visionParams.trackMaxAssocDist = VISION_TRACK_MAX_ASSOC_DIST_DEFAULT" in params
    assert "beaconTrackSetParams(visionParams.trackMaxAssocDist" in params
    assert "navigator.planningKpVx = visionParams.planningKpVx" in params
    assert "navigator.planningKpVy = visionParams.planningKpVy" in params
    assert "navigator.planningKpWz" not in params
    assert "navigator.core3PlanningKpVx = visionParams.core3PlanningKpVx" in params
    assert "navigator.core3PlanningKpVy = visionParams.core3PlanningKpVy" in params
    assert "navigator.core3PlanningKpWz = visionParams.core3PlanningKpWz" in params
    assert "navigator.core4PlanningKpWz = visionParams.core4PlanningKpWz" in params
    assert "navigator.planningVxMax = visionParams.planningVxMax" in params
    assert "navigator.planningVyMax = visionParams.planningVyMax" in params
    assert "navigator.planningWzMax = visionParams.planningWzMax" in params
    assert "navigator.planningVxSlewPerS = visionParams.planningVxSlewPerS" in params
    assert "navigator.planningVySlewPerS = visionParams.planningVySlewPerS" in params
    assert "navigator.planningWzSlewPerS = visionParams.planningWzSlewPerS" in params
    assert '"VxSlew"' in menu and '"VySlew"' in menu and '"WzSlew"' in menu
    assert "navigator.planningFirstBeaconForwardEnable" in params
    assert '"FirstGo"' in menu
    assert "(float) wzSign * kpWz * ey" in navigator
    assert "atan2f(nav.errRight, nav.errFwd)" not in navigator
    assert "static uint8_t yawDynamicsCanContinue" in navigator
    assert "static uint8_t sameSourceSessionChanged" in navigator
    assert "candidate->sourceId == BEACON_SOURCE_CORE1) hardZeroYaw();" in navigator
    assert "candidate->intentScale" in navigator
    assert "command->pose->motionPermitted == 0u" in navigator
    assert "core0PoseSupervisorStep" in (CORE1_CODE / "app" / "core1Loop.c").read_text(encoding="utf-8")
    assert "params->c4BorderEnterLeft : params->observerBorderEnterLeft" in core3_owner
    assert "params->c4EdgeBandBottom : params->observerEdgeBandBottom" in core3_owner
    shared_fields = (
        "observerBorderEnterLeft", "observerBorderEnterRight", "observerBorderEnterTop", "observerBorderEnterBottom",
        "observerBorderExitLeft", "observerBorderExitRight", "observerBorderExitTop", "observerBorderExitBottom",
        "c1EdgeBandLeft", "c1EdgeBandRight", "c1EdgeBandTop", "c1EdgeBandBottom",
        "observerEdgeBandLeft", "observerEdgeBandRight", "observerEdgeBandTop", "observerEdgeBandBottom",
    )
    for offset, field in enumerate(shared_fields, start=112):
        assert f"payload[{offset}] = config->{field}" in protocol
        assert f"config->{field} = payload[{offset}]" in protocol
    assert protocol == core3_protocol == core4_protocol, \
        "Core1/Core3/Core4 shared-config codecs must stay identical"
    for phase, title in (("enter", "Enter"), ("exit", "Exit")):
        for side in ("left", "right", "top", "bottom"):
            assert f"border.{phase}.{side} = sharedConfig->observerBorder{title}{side.title()}" in core3_pipeline
    for side in ("left", "right", "top", "bottom"):
        assert f"edge.bands.{side} = sharedConfig->observerEdgeBand{side.title()}" in core3_pipeline
    assert "g_activeShared.revision != sharedConfig->revision" in core3_pipeline
    assert "g_activeShared.hash != sharedConfig->hash" in core3_pipeline


def verify_assoc_distance_14_behavior() -> None:
    disabled_border = (0, 0, 0, 0)
    tracker = SharedBeaconTracker(
        confirm_hits=1,
        border_enter_px=disabled_border,
        border_exit_px=disabled_border,
        edge_hold_ms=0,
    )
    tracker.update([SharedDetection(50.0, 60.0, 40.0, "single")])
    out = tracker.update([SharedDetection(62.0, 60.0, 40.0, "single")])
    assert len(out) == 1 and out[0].track_id == 1, (
        "12px displacement within the 14px association gate must retain the track")

    tracker = SharedBeaconTracker(
        confirm_hits=1,
        border_enter_px=disabled_border,
        border_exit_px=disabled_border,
        edge_hold_ms=0,
    )
    tracker.update([
        SharedDetection(50.0, 60.0, 40.0, "left"),
        SharedDetection(70.0, 60.0, 40.0, "right"),
    ])
    tracker.update([
        SharedDetection(58.0, 60.0, 40.0, "left"),
        SharedDetection(62.0, 60.0, 40.0, "right"),
    ])
    by_id = {track.track_id: track for track in tracker.tracks}
    assert len(by_id) == 2 and by_id[1].last_raw_x == 58.0 and by_id[2].last_raw_x == 62.0, (
        "nearby dual targets must use the lowest-score one-to-one association without swapping")


def run_tracking_sequence(n_frames=75):
    """Generate moving beacons + artifacts, compare single-frame vs tracked."""
    N_B = 3
    b_cx = [20.0, 50.0, 75.0]
    b_cy = [15.0, 35.0, 25.0]
    b_vx = [0.6, -0.4, 0.3]
    b_vy = [0.3, 0.5, -0.4]
    b_a = [8, 7, 5]
    b_b = [5, 5, 4]
    b_bri = [220.0, 200.0, 210.0]
    b_rot = [0.0, 45.0, 90.0]
    b_rv = [1.5, -2.0, 1.0]

    N_A = 2
    a_cx = [30.0, 65.0]
    a_cy = [45.0, 12.0]
    a_vx = [-0.3, 0.5]
    a_vy = [0.4, -0.3]
    a_len = [10, 14]
    a_ang = [30.0, 120.0]
    a_bri = [160.0, 175.0]

    tracker = SharedBeaconTracker(edge_hold_ms=0)

    sf_tp = sf_fp = sf_fn = 0
    tk_tp = tk_fp = tk_fn = 0

    for fi in range(n_frames):
        t = fi / max(n_frames - 1, 1)
        for bi in range(N_B):
            b_cx[bi] += b_vx[bi]; b_cy[bi] += b_vy[bi]; b_rot[bi] += b_rv[bi]
            m = max(b_a[bi], b_b[bi]) + 5
            b_cx[bi], b_vx[bi] = _bounce_clamp(b_cx[bi], m, W - m, b_vx[bi])
            b_cy[bi], b_vy[bi] = _bounce_clamp(b_cy[bi], m, H - m, b_vy[bi])
        for ai in range(N_A):
            a_cx[ai] += a_vx[ai]; a_cy[ai] += a_vy[ai]
            m = a_len[ai] // 2 + 5
            a_cx[ai], a_vx[ai] = _bounce_clamp(a_cx[ai], m, W - m, a_vx[ai])
            a_cy[ai], a_vy[ai] = _bounce_clamp(a_cy[ai], m, H - m, a_vy[ai])

        rng = np.random.default_rng(fi * 13 + 5678)
        gray = rng.normal(15, NOISE_SIGMA, (H, W)).clip(0, 255).astype(np.uint8)

        gt = []
        for bi in range(N_B):
            icx, icy = int(round(b_cx[bi])), int(round(b_cy[bi]))
            scale = 0.8 + 0.4 * math.sin(2 * math.pi * t * (1 + bi))
            ca = max(4, int(round(b_a[bi] * scale)))
            cb = max(3, int(round(b_b[bi] * scale)))
            if ca < cb:
                ca, cb = cb, ca
            _draw_filled_ellipse(gray, icx, icy, ca, cb, b_rot[bi], b_bri[bi])
            gt.append((icx, icy, max(ca, cb)))
        for ai in range(N_A):
            icx, icy = int(round(a_cx[ai])), int(round(a_cy[ai]))
            _draw_streak(gray, icx, icy, a_len[ai], a_ang[ai] + fi * 0.5, a_bri[ai])

        _, edges = run_canny(gray, VisionSimConfig(sigma=SIGMA, canny_low=LOW, canny_high=HIGH))
        res = beacon_detect(edges, gray, BeaconSimConfig(
            sigma=SIGMA, canny_low=LOW, canny_high=HIGH,
            size_min=SIZE_MIN, size_max=SIZE_MAX, ecc_max=ECC_MAX,
            brightness_min=BRIGHTNESS_MIN, max_endpoints=MAX_ENDPOINTS))
        dets = [(b.centerX, b.centerY, b.contourSize) for b in res.beacons]

        m_gt = set()
        for d in dets:
            for gi, g in enumerate(gt):
                if gi in m_gt:
                    continue
                if math.hypot(d[0] - g[0], d[1] - g[1]) < g[2] + 5:
                    m_gt.add(gi); break
        sf_tp += len(m_gt); sf_fn += N_B - len(m_gt); sf_fp += len(dets) - len(m_gt)

        tracked = tracker.update([SharedDetection(d[0], d[1], d[2], "det") for d in dets])
        m_gt2 = set()
        for d in tracked:
            for gi, g in enumerate(gt):
                if gi in m_gt2:
                    continue
                if math.hypot(d.center_x - g[0], d.center_y - g[1]) < g[2] + 5:
                    m_gt2.add(gi); break
        tk_tp += len(m_gt2); tk_fn += N_B - len(m_gt2); tk_fp += len(tracked) - len(m_gt2)

    return (sf_tp, sf_fp, sf_fn), (tk_tp, tk_fp, tk_fn)


def verify_border_hysteresis():
    def warm(x, y=60.0, enter=8, exit_=3):
        tracker = SharedBeaconTracker(confirm_hits=1,
                                      border_enter_px=enter,
                                      border_exit_px=exit_)
        detection = SharedDetection(x, y, 40.0, "border")
        tracker.update([detection])
        out = tracker.update([detection])
        return tracker, out

    _, out = warm(7.0)
    assert not out, "new target at 7px must be ineligible"
    tracker, out = warm(8.0)
    assert len(out) == 1, "new target at 8px must be eligible"
    out = tracker.update([SharedDetection(4.0, 60.0, 40.0, "border")])
    assert len(out) == 1, "eligible target at 4px must retain eligibility"
    out = tracker.update([SharedDetection(2.0, 60.0, 40.0, "border")])
    assert len(out) == 1, "first outside-exit frame must be held"
    out = tracker.update([SharedDetection(2.0, 60.0, 40.0, "border")])
    assert len(out) == 1 and out[0].border_rejected, (
        "second consecutive outside-exit frame must publish one rejection")
    old_id = out[0].track_id
    assert not tracker.tracks, "border-rejected track must retire immediately"
    for x in (3.0, 7.0):
        out = tracker.update([SharedDetection(x, 60.0, 40.0, "border")])
        assert not out, "target in hysteresis band must not reacquire"
    out = tracker.update([SharedDetection(8.0, 60.0, 40.0, "border")])
    assert not out, "re-entry must satisfy ConfirmHits again"
    out = tracker.update([SharedDetection(8.0, 60.0, 40.0, "border")])
    assert len(out) == 1 and out[0].track_id != old_id, (
        "re-entry must allocate a new confirmed track")

    for x, y in ((180.0, 60.0), (94.0, 7.0), (94.0, 112.0), (7.0, 7.0)):
        _, out = warm(x, y)
        assert not out, f"new target outside enter rectangle accepted: {(x, y)}"
    for x, y in ((179.0, 8.0), (8.0, 111.0), (8.0, 8.0), (179.0, 111.0)):
        _, out = warm(x, y)
        assert len(out) == 1, f"enter rectangle boundary rejected: {(x, y)}"

    exit_sequences = (
        ((8.0, 60.0), (4.0, 60.0), (2.0, 60.0)),
        ((179.0, 60.0), (183.0, 60.0), (185.0, 60.0)),
        ((94.0, 8.0), (94.0, 4.0), (94.0, 2.0)),
        ((94.0, 111.0), (94.0, 115.0), (94.0, 117.0)),
        ((8.0, 8.0), (4.0, 8.0), (2.0, 8.0)),
        ((179.0, 111.0), (183.0, 111.0), (185.0, 111.0)),
    )
    for start, hold, leave in exit_sequences:
        tracker, _ = warm(*start)
        out = tracker.update([SharedDetection(*hold, 40.0, "border")])
        assert len(out) == 1, f"eligible target lost inside exit rectangle: {hold}"
        out = tracker.update([SharedDetection(*leave, 40.0, "border")])
        assert len(out) == 1, f"target did not hold first outside-exit frame: {leave}"
        out = tracker.update([SharedDetection(*leave, 40.0, "border")])
        assert len(out) == 1 and out[0].border_rejected, (
            f"target outside exit rectangle lacked rejection: {leave}")

    tracker, _ = warm(8.0)
    tracker.tracks[0].vel_x = -6.0
    tracker.tracks[0].velocity_primed = True
    out = tracker.update([])
    assert len(out) == 1 and tracker.tracks[0].border_eligible, (
        "first coast prediction crossing exit border must be held")
    out = tracker.update([])
    assert len(out) == 1 and out[0].border_rejected and not tracker.tracks, (
        "second coast prediction crossing exit border must reject and retire")
    out = tracker.update([])
    assert not out, "retired coast track must not reappear"

    tracker, _ = warm(8.0)
    tracker.set_border_margins(12, 5)
    out = tracker.update([SharedDetection(8.0, 60.0, 40.0, "border")])
    assert len(out) == 1, "hot reload preserves an eligible track inside exit border"
    out = tracker.update([SharedDetection(4.0, 60.0, 40.0, "border")])
    assert len(out) == 1, "hot reload exit border must hold first outside-exit observation"
    out = tracker.update([SharedDetection(4.0, 60.0, 40.0, "border")])
    assert len(out) == 1 and out[0].border_rejected, (
        "hot reload exit border must reject after two outside-exit observations")

    tracker, _ = warm(8.0)
    for _ in range(tracker.drop_misses + 1):
        tracker.update([])
    tracker.update([SharedDetection(7.0, 60.0, 40.0, "reused-slot")])
    out = tracker.update([SharedDetection(7.0, 60.0, 40.0, "reused-slot")])
    assert not out, "a reused tracker slot must not retain border eligibility"

    c1_enter = (14, 14, 0, 8)
    c1_exit = (5, 5, 0, 3)
    _, out = warm(94.0, 0.0, c1_enter, c1_exit)
    assert len(out) == 1, "Core1 disabled top border must accept y=0"
    _, out = warm(7.0, 60.0, c1_enter, c1_exit)
    assert not out, "Core1 enabled left border must still reject x=7"

    c3_enter = (14, 14, 8, 0)
    c3_exit = (5, 5, 3, 0)
    _, out = warm(94.0, 119.0, c3_enter, c3_exit)
    assert len(out) == 1, "Core3 disabled bottom border must accept y=119"
    _, out = warm(94.0, 7.0, c3_enter, c3_exit)
    assert not out, "Core3 enabled top border must still reject y=7"

    independent_enter = (12, 20, 4, 16)
    independent_exit = (5, 6, 1, 7)
    _, out = warm(12.0, 16.0, independent_enter, independent_exit)
    assert len(out) == 1, "independent left/bottom enter boundaries must pass"
    _, out = warm(168.0, 4.0, independent_enter, independent_exit)
    assert not out, "independent right enter margin must reject x=168"


def verify_photo_edge_band_directions() -> None:
    assert EDGE_HOLD_MS == 500
    assert EDGE_BANDS_C1 == (0, 0, 0, 0)
    assert EDGE_BANDS_C3 == (0, 0, 0, 14)

    def first_miss_edge_grace(bands, x: float, y: float) -> int:
        tracker = SharedBeaconTracker(
            confirm_hits=1,
            border_enter_px=(0, 0, 0, 0),
            border_exit_px=(0, 0, 0, 0),
            edge_hold_ms=EDGE_HOLD_MS,
            edge_band_px=bands,
        )
        det = SharedDetection(x, y, 40.0, "photo-band")
        tracker.update([det])
        tracker.update([det])
        out = tracker.update([])
        assert len(out) == 1
        return out[0].edge_grace

    assert first_miss_edge_grace(EDGE_BANDS_C1, 94.0, 4.0) == 0
    assert first_miss_edge_grace(EDGE_BANDS_C1, 4.0, 60.0) == 0
    assert first_miss_edge_grace(EDGE_BANDS_C1, 184.0, 60.0) == 0
    assert first_miss_edge_grace(EDGE_BANDS_C3, 94.0, 116.0) == 1
    assert first_miss_edge_grace(EDGE_BANDS_C3, 94.0, 4.0) == 0
    assert first_miss_edge_grace(EDGE_BANDS_C3, 4.0, 60.0) == 0
    assert first_miss_edge_grace(EDGE_BANDS_C3, 184.0, 60.0) == 0


def verify_edge_prediction_hold():
    # EdgeHold/association tests isolate that mechanism; border-priority
    # interaction is covered by verify_border_hysteresis.
    c1_enter = (0, 0, 0, 0)
    c1_exit = (0, 0, 0, 0)

    def warm(hold_ms: int, band_px=(8, 8, 8, 0),
             x: float = 94.0, y: float = 4.0):
        tracker = SharedBeaconTracker(
            confirm_hits=1, border_enter_px=c1_enter, border_exit_px=c1_exit,
            edge_hold_ms=hold_ms, edge_band_px=band_px)
        det = SharedDetection(x, y, 40.0, "edge")
        tracker.update([det])
        out = tracker.update([det])
        assert len(out) == 1
        return tracker, out[0].track_id

    for hold_ms, expected_frames in ((0, 2), (20, 1), (200, 10),
                                     (1000, 50), (10000, 500)):
        tracker, track_id = warm(hold_ms)
        seen = 0
        for _ in range(expected_frames):
            out = tracker.update([])
            if out:
                seen += 1
                assert out[0].track_id == track_id
                if hold_ms:
                    assert out[0].edge_grace == 1
        assert seen == expected_frames, (hold_ms, seen, expected_frames)
        assert not tracker.update([]), f"hold {hold_ms}ms exceeded its frame window"

    tracker, _ = warm(200)
    for _ in range(3):
        assert tracker.update([])
    tracker.set_edge_prediction(20, (8, 8, 8, 0))
    assert not tracker.update([]), "hot-lowered hold must close on the next image frame"
    tracker.set_edge_prediction(1000, (8, 8, 8, 0))
    assert not tracker.update([]), "raising hold must not resurrect an expired track"

    tracker, _ = warm(200, band_px=(8, 8, 8, 0), y=4.0)
    assert tracker.update([])
    assert tracker.update([])
    tracker.set_edge_prediction(200, (2, 2, 2, 0))
    assert not tracker.update([]), "hot-shrunk edge band must close on the next image frame"

    tracker, track_id = warm(200, band_px=(8, 8, 8, 0), y=4.0)
    assert tracker.update([])
    tracker.set_edge_prediction(200, (2, 2, 2, 0))
    tracker.update([SharedDetection(94.0, 30.0, 40.0, "old-ellipse-only")])
    old_track = next(track for track in tracker.tracks if track.track_id == track_id)
    assert not old_track.fresh, (
        "hot-shrunk band must reject same-frame detections accepted only by the old ellipse")

    tracker, _ = warm(200, band_px=(4, 4, 4, 0), y=7.0)
    assert tracker.update([])
    tracker.set_edge_prediction(200, (8, 8, 8, 0))
    assert tracker.update([]), "expanded band may extend only a still-active coast track"

    tracker, track_id = warm(200)
    for _ in range(4):
        assert tracker.update([])
    out = tracker.update([SharedDetection(94.0, 14.0, 40.0, "gap5")])
    assert len(out) == 1 and out[0].track_id == track_id
    track = next(track for track in tracker.tracks if track.track_id == track_id)
    assert abs(track.vel_y - 0.7) < 1.0e-6, (
        "measurement velocity must be expressed per image frame after a long gap")

    tracker, track_id = warm(200)
    tracker.tracks[0].vel_y = 3.0
    tracker.tracks[0].velocity_primed = True
    tracker.update([])
    tracker.update([])
    tracker.set_edge_prediction(0, (8, 8, 8, 0))
    tracker.update([SharedDetection(94.0, 13.0, 40.0, "normal-predict")])
    old = next(track for track in tracker.tracks if track.track_id == track_id)
    assert old.fresh and old.last_raw_y == 13.0, (
        "disabling edge hold must restore the ordinary uncapped association prediction")

    tracker, track_id = warm(200)
    out = tracker.update([SharedDetection(94.0, 28.0, 40.0, "dy24")])
    assert len(out) == 1 and out[0].track_id == track_id, (
        "top-edge Y 24px displacement must remain associated")
    tracker, track_id = warm(200)
    tracker.update([SharedDetection(117.0, 4.0, 40.0, "dx23")])
    old = next(track for track in tracker.tracks if track.track_id == track_id)
    assert not old.fresh and old.last_raw_x == 94.0, (
        "top-edge X 23px displacement must not associate")

    tracker, track_id = warm(200, x=14.0, y=60.0)
    tracker.update([SharedDetection(4.0, 60.0, 40.0, "enter-left-band")])
    out = tracker.update([SharedDetection(28.0, 60.0, 40.0, "dx24")])
    assert len(out) == 1 and out[0].track_id == track_id, (
        "left-edge X 24px displacement must remain associated")
    tracker, track_id = warm(200, x=14.0, y=60.0)
    tracker.update([SharedDetection(4.0, 60.0, 40.0, "enter-left-band")])
    tracker.update([SharedDetection(4.0, 83.0, 40.0, "dy23")])
    old = next(track for track in tracker.tracks if track.track_id == track_id)
    assert not old.fresh and old.last_raw_y == 60.0, (
        "left-edge Y 23px displacement must not associate")

    tracker, track_id = warm(200, x=14.0, y=8.0)
    tracker.update([SharedDetection(4.0, 4.0, 40.0, "enter-corner-band")])
    out = tracker.update([SharedDetection(24.0, 24.0, 40.0, "corner20")])
    assert len(out) == 1 and out[0].track_id == track_id, (
        "corner must expand both X and Y association axes")
    tracker = SharedBeaconTracker(confirm_hits=1, edge_hold_ms=200)
    det = SharedDetection(94.0, 60.0, 40.0, "interior")
    tracker.update([det]); out = tracker.update([det]); track_id = out[0].track_id
    tracker.update([SharedDetection(94.0, 83.0, 40.0, "dy23")])
    old = next(track for track in tracker.tracks if track.track_id == track_id)
    assert not old.fresh and old.last_raw_y == 60.0, (
        "interior vertical 23px displacement must keep the normal gate")

    tracker, _ = warm(200, band_px=(4, 4, 4, 0), y=7.0)
    for _ in range(tracker.coast_misses):
        assert tracker.update([]), "outside configured edge band must keep ordinary coast"
    assert not tracker.update([])


def main():
    print("=" * 64)
    print("  Beacon Temporal-Consistency Tracking Prototype")
    print("=" * 64)
    (sf_tp, sf_fp, sf_fn), (tk_tp, tk_fp, tk_fn) = run_tracking_sequence()
    verify_core1_photo_defaults()
    verify_assoc_distance_14_behavior()
    verify_border_hysteresis()
    verify_photo_edge_band_directions()
    verify_edge_prediction_hold()

    def pr(tp, fp, fn):
        p = tp / max(tp + fp, 1) * 100
        r = tp / max(tp + fn, 1) * 100
        return p, r

    sp, sr = pr(sf_tp, sf_fp, sf_fn)
    tp_, tr_ = pr(tk_tp, tk_fp, tk_fn)
    print("\n  Single-frame (om_beacon only):")
    print("    TP={} FP={} FN={}  Precision={:.1f}%  Recall={:.1f}%".format(
        sf_tp, sf_fp, sf_fn, sp, sr))
    print("\n  With temporal-consistency tracker:")
    print("    TP={} FP={} FN={}  Precision={:.1f}%  Recall={:.1f}%".format(
        tk_tp, tk_fp, tk_fn, tp_, tr_))
    print("\n  Delta:  FP {:+d}   FN {:+d}   Precision {:+.1f}pp   Recall {:+.1f}pp".format(
        tk_fp - sf_fp, tk_fn - sf_fn, tp_ - sp, tr_ - sr))
    # 188x120 后 single-frame FN 已很低；tracker 的 3 帧确认允许最多一轮
    # 启动确认延迟，但必须清掉 glint FP 并保持高召回。
    confirm_delay_budget = 3
    assert tk_fp == 0, f"tracked FP expected 0, got {tk_fp}"
    assert tk_fn <= sf_fn + confirm_delay_budget, (
        f"tracked FN exceeded confirm-delay budget: single={sf_fn} tracked={tk_fn}")
    assert tr_ >= 95.0, f"tracked recall too low: {tr_:.1f}%"
    assert tp_ >= sp, f"tracked precision regressed: single={sp:.1f}% tracked={tp_:.1f}%"
    print("=" * 64)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except AssertionError as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)
