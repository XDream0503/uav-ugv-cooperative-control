# -*- coding: utf-8 -*-
"""Shared Python mirror for the retained Core1 beacon tracker."""
from __future__ import annotations

import math
from dataclasses import dataclass


IMAGE_W = 188
IMAGE_H = 120
OM_BUFFER_SIZE = IMAGE_W * IMAGE_H
SIZE_OUTPUT_MAX = min(OM_BUFFER_SIZE, 0xFFFF)

MAX_ASSOC_DIST = 22.0
TRACK_AREA_RATIO_LIMIT = 5.0
CONFIRM_HITS = 3
DROP_MISSES = 4
COAST_MISSES = 2
BORDER_ENTER_PX = (14, 14, 0, 8)
BORDER_EXIT_PX = (5, 5, 0, 3)
BORDER_EXIT_HOLD_FRAMES = 2
POSITION_ALPHA = 1.00
SIZE_ALPHA = 1.00
VELOCITY_ALPHA = 0.35
VELOCITY_MAX_FACTOR = 1.50
PREDICT_FRAMES = 1.0
EDGE_HOLD_MS = 500
FRAME_PERIOD_MS = 20
EDGE_BANDS_C1 = (0, 0, 0, 0)
EDGE_BANDS_C3 = (0, 0, 0, 14)
EDGE_ASSOC_SCALE = 2.0
EDGE_ASSOC_PREDICT_FRAMES_MAX = 3.0

AREA_VEL_ALPHA = 0.35
AREA_NORM_MIN = 16.0
ASSOC_SCORE_MAX = 1.75
ASSOC_AREA_WEIGHT = 0.45
ASSOC_AREA_VEL_WEIGHT = 0.35
ASSOC_AREA_ERR_CAP = 3.0
ASSOC_AREA_VEL_ERR_CAP = 3.0
ASSOC_AREA_VEL_NORM = 0.35
ASSOC_AREA_VEL_MIN_ABS = 8.0
AREA_VEL_MAX_RATE = 1.0

def clamp(v: float, lo: float, hi: float) -> float:
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def clamp_coord(v: float, max_exclusive: int) -> int:
    return int(clamp(v, 0.0, float(max_exclusive - 1)) + 0.5)


def clamp_size(v: float) -> int:
    return int(clamp(v, 0.0, float(SIZE_OUTPUT_MAX)) + 0.5)


@dataclass
class Detection:
    x: float
    y: float
    size: float
    label: str = ""


@dataclass
class Track:
    track_id: int
    cx: float
    cy: float
    size: float
    last_raw_x: float
    last_raw_y: float
    last_raw_size: float
    vel_x: float = 0.0
    vel_y: float = 0.0
    area_vel: float = 0.0
    hits: int = 1
    misses: int = 0
    confirmed: bool = False
    fresh: bool = True
    velocity_primed: bool = False
    area_velocity_primed: bool = False
    border_eligible: bool = False
    border_outside_frames: int = 0
    edge_prediction_side_mask: int = 0
    published: bool = False
    label: str = ""


@dataclass
class Confirmed:
    track_id: int
    center_x: int
    center_y: int
    size: int
    pred_x: int
    pred_y: int
    pred_size: int
    misses: int
    fresh: int
    vel_x: float
    vel_y: float
    area_vel: float
    edge_grace: int = 0
    border_rejected: int = 0
    label: str = ""


class BeaconTracker:
    def __init__(
        self,
        *,
        max_assoc_dist: float = MAX_ASSOC_DIST,
        size_ratio_max: float = TRACK_AREA_RATIO_LIMIT,
        confirm_hits: int = CONFIRM_HITS,
        drop_misses: int = DROP_MISSES,
        coast_misses: int = COAST_MISSES,
        area_weight: float = ASSOC_AREA_WEIGHT,
        area_vel_weight: float = ASSOC_AREA_VEL_WEIGHT,
        use_predicted_size_ratio: bool = True,
        border_enter_px: int | tuple[int, int, int, int] = BORDER_ENTER_PX,
        border_exit_px: int | tuple[int, int, int, int] = BORDER_EXIT_PX,
        edge_hold_ms: int = EDGE_HOLD_MS,
        edge_band_px: int | tuple[int, int, int, int] = EDGE_BANDS_C1,
    ) -> None:
        self.max_assoc_dist = max_assoc_dist
        self.size_ratio_max = size_ratio_max
        self.confirm_hits = confirm_hits
        self.drop_misses = drop_misses
        self.coast_misses = coast_misses
        self.area_weight = area_weight
        self.area_vel_weight = area_vel_weight
        self.use_predicted_size_ratio = use_predicted_size_ratio
        self.set_border_margins(border_enter_px, border_exit_px)
        self.set_edge_prediction(edge_hold_ms, edge_band_px)
        self.tracks: list[Track] = []
        self.next_track_id = 1

    @staticmethod
    def _normalise_border(value: int | tuple[int, int, int, int]) -> tuple[int, int, int, int]:
        if isinstance(value, int):
            return value, value, value, value
        if len(value) != 4:
            raise ValueError("border margins must be left/right/top/bottom")
        return tuple(int(side) for side in value)

    def set_border_margins(
        self,
        enter_px: int | tuple[int, int, int, int],
        exit_px: int | tuple[int, int, int, int],
    ) -> None:
        enter = self._normalise_border(enter_px)
        exit_ = self._normalise_border(exit_px)
        for side, maximum in enumerate((93, 93, 59, 59)):
            enter_side = enter[side]
            exit_side = exit_[side]
            disabled = enter_side == 0 and exit_side == 0
            if not disabled and not (1 <= enter_side <= maximum and
                                     0 <= exit_side < enter_side):
                raise ValueError("invalid tracker border margins")
        self.border_enter_px = enter
        self.border_exit_px = exit_

    def set_edge_prediction(
        self,
        hold_ms: int,
        band_px: int | tuple[int, int, int, int],
    ) -> None:
        self.edge_hold_frames = max(0, min(10000, int(hold_ms)) +
                                    FRAME_PERIOD_MS - 1) // FRAME_PERIOD_MS
        bands = self._normalise_border(band_px)
        self.edge_bands = tuple(
            max(0, min(maximum, side))
            for side, maximum in zip(bands, (93, 93, 59, 59))
        )

    def _edge_side_mask(self, x: float, y: float) -> int:
        if self.edge_hold_frames == 0:
            return 0
        left, right, top, bottom = self.edge_bands
        mask = 0
        if left and x < left:
            mask |= 0x01
        if right and x >= IMAGE_W - right:
            mask |= 0x02
        if top and y < top:
            mask |= 0x04
        if bottom and y >= IMAGE_H - bottom:
            mask |= 0x08
        return mask

    @staticmethod
    def _inside_border(
        x: float,
        y: float,
        margin: tuple[int, int, int, int],
    ) -> bool:
        left, right, top, bottom = margin
        return ((left == 0 or x >= left) and
                (right == 0 or x <= IMAGE_W - 1 - right) and
                (top == 0 or y >= top) and
                (bottom == 0 or y <= IMAGE_H - 1 - bottom))

    def _alloc_id(self) -> int:
        active = {tr.track_id for tr in self.tracks}
        for _ in range(0xFFFF):
            tid = self.next_track_id
            self.next_track_id += 1
            if self.next_track_id == 0x10000:
                self.next_track_id = 1
            if tid not in active:
                return tid
        raise RuntimeError("track id space exhausted")

    @staticmethod
    def _pred_xy(tr: Track, frames: float) -> tuple[float, float]:
        return tr.last_raw_x + tr.vel_x * frames, tr.last_raw_y + tr.vel_y * frames

    @staticmethod
    def _pred_size(tr: Track, frames: float) -> float:
        return clamp(tr.last_raw_size + tr.area_vel * frames, 0.0, float(OM_BUFFER_SIZE))

    @staticmethod
    def _area_vel_denom(size: float) -> float:
        return max(max(size, AREA_NORM_MIN) * ASSOC_AREA_VEL_NORM, ASSOC_AREA_VEL_MIN_ABS)

    def candidate_metrics(self, tr: Track, det: Detection) -> dict[str, float]:
        frames = tr.misses + PREDICT_FRAMES
        if tr.edge_prediction_side_mask and self.edge_hold_frames:
            frames = min(frames, EDGE_ASSOC_PREDICT_FRAMES_MAX)
        pred_x, pred_y = self._pred_xy(tr, frames)
        pred_size = self._pred_size(tr, frames)
        pred_denom = max(pred_size, AREA_NORM_MIN)
        measurement_frames = tr.misses + 1.0
        raw_area_vel = (det.size - tr.last_raw_size) / measurement_frames
        dx = det.x - pred_x
        dy = det.y - pred_y
        d2 = dx * dx + dy * dy
        ratio_base = pred_denom if self.use_predicted_size_ratio else max(tr.size, AREA_NORM_MIN)
        ratio = det.size / ratio_base
        area_err = clamp(abs(det.size - pred_size) / pred_denom, 0.0, ASSOC_AREA_ERR_CAP)
        if tr.area_velocity_primed:
            area_vel_err = clamp(
                abs(raw_area_vel - tr.area_vel) / self._area_vel_denom(tr.last_raw_size),
                0.0,
                ASSOC_AREA_VEL_ERR_CAP,
            )
        else:
            area_vel_err = 0.0
        max_d2 = self.max_assoc_dist * self.max_assoc_dist
        if tr.edge_prediction_side_mask and self.edge_hold_frames:
            rx = self.max_assoc_dist
            ry = self.max_assoc_dist
            if tr.edge_prediction_side_mask & 0x03:
                rx *= EDGE_ASSOC_SCALE
            if tr.edge_prediction_side_mask & 0x0C:
                ry *= EDGE_ASSOC_SCALE
            position_score = dx * dx / (rx * rx) + dy * dy / (ry * ry)
        else:
            position_score = d2 / max_d2
        score = (
            position_score
            + self.area_weight * area_err * area_err
            + self.area_vel_weight * area_vel_err * area_vel_err
        )
        return {
            "pred_size": pred_size,
            "pred_denom": pred_denom,
            "ratio": ratio,
            "area_err": area_err,
            "area_vel_err": area_vel_err,
            "raw_area_vel": raw_area_vel,
            "d2": d2,
            "position_score": position_score,
            "score": score,
        }

    @staticmethod
    def _pair_better(candidate: tuple[float, float, int, int], best: tuple[float, float, int, int]) -> bool:
        score, d2, tid, det_idx = candidate
        best_score, best_d2, best_tid, best_det_idx = best
        eps = 0.0001
        if score < best_score - eps:
            return True
        if score > best_score + eps:
            return False
        if d2 < best_d2 - eps:
            return True
        if d2 > best_d2 + eps:
            return False
        if tid != best_tid:
            return tid < best_tid
        return det_idx < best_det_idx

    def update(self, detections: list[Detection]) -> list[Confirmed]:
        det_used = [False] * len(detections)
        track_used = [False] * len(self.tracks)
        max_d2 = self.max_assoc_dist * self.max_assoc_dist
        ratio_min = 1.0 / self.size_ratio_max
        vel_max = self.max_assoc_dist * VELOCITY_MAX_FACTOR

        # Hot EdgeBand changes apply before this frame's association. Otherwise
        # a shrunk/disabled band can borrow the old vertical ellipse once.
        for tr in self.tracks:
            tr.edge_prediction_side_mask = self._edge_side_mask(
                tr.last_raw_x, tr.last_raw_y)

        while True:
            best_track = -1
            best_det = -1
            best_key = (ASSOC_SCORE_MAX, max_d2, 0xFFFF, 0xFFFF)
            for ti, tr in enumerate(self.tracks):
                if track_used[ti]:
                    continue
                for di, det in enumerate(detections):
                    if det_used[di]:
                        continue
                    m = self.candidate_metrics(tr, det)
                    if m["position_score"] > 1.0:
                        continue
                    if m["ratio"] > self.size_ratio_max or m["ratio"] < ratio_min:
                        continue
                    if m["score"] > ASSOC_SCORE_MAX:
                        continue
                    key = (m["score"], m["position_score"], tr.track_id, di)
                    if best_track < 0 or self._pair_better(key, best_key):
                        best_track = ti
                        best_det = di
                        best_key = key
            if best_track < 0:
                break

            tr = self.tracks[best_track]
            det = detections[best_det]
            measurement_frames = tr.misses + 1.0
            raw_vx = clamp((det.x - tr.last_raw_x) / measurement_frames, -vel_max, vel_max)
            raw_vy = clamp((det.y - tr.last_raw_y) / measurement_frames, -vel_max, vel_max)
            area_vel_max = max(tr.last_raw_size * AREA_VEL_MAX_RATE, ASSOC_AREA_VEL_MIN_ABS)
            raw_area_vel = clamp((det.size - tr.last_raw_size) / measurement_frames,
                                 -area_vel_max, area_vel_max)
            if tr.velocity_primed:
                tr.vel_x = VELOCITY_ALPHA * raw_vx + (1.0 - VELOCITY_ALPHA) * tr.vel_x
                tr.vel_y = VELOCITY_ALPHA * raw_vy + (1.0 - VELOCITY_ALPHA) * tr.vel_y
            else:
                tr.vel_x = raw_vx
                tr.vel_y = raw_vy
                tr.velocity_primed = True
            if tr.area_velocity_primed:
                tr.area_vel = AREA_VEL_ALPHA * raw_area_vel + (1.0 - AREA_VEL_ALPHA) * tr.area_vel
            else:
                tr.area_vel = raw_area_vel
                tr.area_velocity_primed = True
            tr.vel_x = clamp(tr.vel_x, -vel_max, vel_max)
            tr.vel_y = clamp(tr.vel_y, -vel_max, vel_max)
            tr.area_vel = clamp(tr.area_vel, -area_vel_max, area_vel_max)
            tr.last_raw_x = det.x
            tr.last_raw_y = det.y
            tr.last_raw_size = det.size
            tr.cx = POSITION_ALPHA * det.x + (1.0 - POSITION_ALPHA) * tr.cx
            tr.cy = POSITION_ALPHA * det.y + (1.0 - POSITION_ALPHA) * tr.cy
            tr.size = SIZE_ALPHA * det.size + (1.0 - SIZE_ALPHA) * tr.size
            tr.hits += 1
            tr.misses = 0
            tr.fresh = True
            tr.edge_prediction_side_mask = self._edge_side_mask(det.x, det.y)
            if not tr.border_eligible:
                tr.border_eligible = self._inside_border(
                    det.x, det.y, self.border_enter_px)
                if tr.border_eligible:
                    tr.border_outside_frames = 0
            tr.label = det.label
            if tr.hits >= self.confirm_hits:
                tr.confirmed = True
            track_used[best_track] = True
            det_used[best_det] = True

        for ti, tr in enumerate(self.tracks):
            if track_used[ti]:
                continue
            tr.misses += 1
            tr.hits = 0
            tr.fresh = False

        out: list[Confirmed] = []
        surviving: list[Track] = []
        for tr in self.tracks:
            frames = tr.misses if tr.misses > 0 else PREDICT_FRAMES
            pred_x, pred_y = self._pred_xy(tr, frames)
            qualification_x = tr.last_raw_x if tr.fresh else pred_x
            qualification_y = tr.last_raw_y if tr.fresh else pred_y
            if self._inside_border(qualification_x, qualification_y,
                                   self.border_exit_px):
                tr.border_outside_frames = 0
            else:
                tr.border_outside_frames += 1
            if tr.border_outside_frames >= BORDER_EXIT_HOLD_FRAMES:
                if tr.published:
                    out.append(Confirmed(
                        track_id=tr.track_id, center_x=0, center_y=0, size=0,
                        pred_x=0, pred_y=0, pred_size=0, misses=0, fresh=0,
                        vel_x=0.0, vel_y=0.0, area_vel=0.0,
                        border_rejected=1))
                continue
            surviving.append(tr)
        self.tracks = surviving

        self.tracks = [tr for tr in self.tracks if tr.misses <= (
            self.edge_hold_frames if (tr.confirmed and tr.edge_prediction_side_mask and
                                      self.edge_hold_frames) else
            (self.drop_misses if tr.confirmed else 1))]

        for di, det in enumerate(detections):
            if det_used[di]:
                continue
            if not self._inside_border(det.x, det.y, self.border_enter_px):
                continue
            self.tracks.append(Track(
                track_id=self._alloc_id(),
                cx=det.x,
                cy=det.y,
                size=det.size,
                last_raw_x=det.x,
                last_raw_y=det.y,
                last_raw_size=det.size,
                fresh=True,
                border_eligible=self._inside_border(
                    det.x, det.y, self.border_enter_px),
                border_outside_frames=0,
                edge_prediction_side_mask=self._edge_side_mask(det.x, det.y),
                label=det.label,
            ))

        for tr in self.tracks:
            output_limit = (self.edge_hold_frames if
                            tr.edge_prediction_side_mask and self.edge_hold_frames
                            else self.coast_misses)
            if not tr.confirmed or tr.misses > output_limit:
                continue
            frames = tr.misses if tr.misses > 0 else PREDICT_FRAMES
            pred_x, pred_y = self._pred_xy(tr, frames)
            pred_size = self._pred_size(tr, frames)
            if not tr.border_eligible:
                continue
            out.append(Confirmed(
                track_id=tr.track_id,
                center_x=clamp_coord(tr.cx, IMAGE_W),
                center_y=clamp_coord(tr.cy, IMAGE_H),
                size=clamp_size(tr.size),
                pred_x=clamp_coord(pred_x, IMAGE_W),
                pred_y=clamp_coord(pred_y, IMAGE_H),
                pred_size=clamp_size(pred_size),
                misses=tr.misses,
                fresh=1 if tr.fresh else 0,
                vel_x=tr.vel_x,
                vel_y=tr.vel_y,
                area_vel=tr.area_vel,
                edge_grace=1 if (not tr.fresh and tr.edge_prediction_side_mask and
                                 self.edge_hold_frames) else 0,
                label=tr.label,
            ))
            tr.published = True
        return out
