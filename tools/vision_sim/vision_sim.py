# -*- coding: utf-8 -*-
"""
vision_sim.py  --  Python simulation of openMorph Canny + contour pipeline.

Mirrors the embedded C implementation for PC-side algorithm validation.
"""
from __future__ import annotations

from dataclasses import dataclass, asdict
from pathlib import Path
from collections import deque
import json
import math
import struct

import cv2
import numpy as np


# ---------------------------------------------------------------------------
#  Data structures (aligned with openMorph.h)
# ---------------------------------------------------------------------------

@dataclass
class VisionSimConfig:
    sigma: float = 0.75
    canny_low: int = 100
    canny_high: int = 140
    size_min: int = 30
    size_max: int = 10_000
    centroid_feature: int = -1      # -1: disable, 0: inside, 1: outside
    eccentricity_min: float = 1.5   # min eigMax/eigMin for chevron pre-filter
    vision_center_x: int = 94
    vision_center_y: int = 60
    roi_radius: int = 0             # 0 = full image
    early_stop_radius: int = 0
    max_contours: int = 100
    hu_template: list = None        # 7 Hu moments of target shape (None = disabled)
    shape_weight: float = 0.0       # 0 = pure distance; >0 = enable Hu (kept for backward compat)
    hu_lost_threshold: float = 8.0  # >0: mark targetLost when best Hu dist exceeds this
    brightness_max: int = 100       # 255=disabled; centroid pixel > this ～ reject (^ centroid is on dark bg)
    hu_tie_threshold: float = 1.0   # selection tiebreak: candidates within this Hu band fall back to distance
    orientation_method: str = "m3"  # m3 | dual_density | ray_balance
    orientation_confidence_min: float = 0.0


@dataclass
class ContourInfo:
    centerX: int
    centerY: int
    contourSize: int
    orientation: float    # tip direction (rad, -PI ~ PI)
    orientationConfidence: float = 1.0
    orientationScorePos: float = 0.0
    orientationScoreNeg: float = 0.0
    orientationNearPos: float = 0.0
    orientationNearNeg: float = 0.0
    orientationOffPos: float = 0.0
    orientationOffNeg: float = 0.0


@dataclass
class DetectionResult:
    contourCount: int
    selectedIndex: int
    orientation: float
    targetLost: bool
    contours: list[ContourInfo]


# ---------------------------------------------------------------------------
#  Image generation / loading
# ---------------------------------------------------------------------------

def load_gray(path, width=None, height=None):
    img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError("Cannot read image: {}".format(path))
    if width is not None and height is not None:
        img = cv2.resize(img, (width, height), interpolation=cv2.INTER_AREA)
    return img


def generate_chevron_image(
    width=188, height=120,
    noise_sigma=15.0,
    arm_length=25, thickness=2,
    angle_deg=None, center=None, seed=None,
):
    """Generate a black + Gaussian-noise image with a white ^ mark at a given angle.

    Returns (gray_image, tip_direction_rad).
    """
    rng = np.random.default_rng(seed)

    # black background + noise
    img = rng.normal(0, noise_sigma, (height, width)).clip(0, 255).astype(np.uint8)

    if center is None:
        cx, cy = width // 2, height // 2
    else:
        cx, cy = center

    if angle_deg is None:
        angle_deg = float(rng.uniform(0, 360))
    angle_rad = math.radians(angle_deg)

    # ^ shape: tip at (0, -arm_length), two arm ends spread at +/-half_open
    half_open = math.radians(35)
    tip = np.array([0.0, -arm_length], dtype=np.float64)
    left = np.array([-arm_length * math.sin(half_open),
                      arm_length * math.cos(half_open) - arm_length], dtype=np.float64)
    right = np.array([arm_length * math.sin(half_open),
                       arm_length * math.cos(half_open) - arm_length], dtype=np.float64)

    cos_a, sin_a = math.cos(angle_rad), math.sin(angle_rad)
    rot = np.array([[cos_a, -sin_a], [sin_a, cos_a]])

    pts = np.array([left, tip, right], dtype=np.float64)
    pts = (rot @ pts.T).T + np.array([cx, cy])
    pts_int = np.round(pts).astype(np.int32)

    cv2.polylines(img, [pts_int], isClosed=False, color=255,
                  thickness=thickness, lineType=cv2.LINE_AA)

    # ground-truth tip direction: from centroid toward tip
    tip_world = rot @ tip + np.array([cx, cy])
    centroid = pts.mean(axis=0)
    tip_dir = math.atan2(tip_world[1] - centroid[1], tip_world[0] - centroid[0])

    return img, tip_dir


# ---------------------------------------------------------------------------
#  Canny edge detection (cv2.Canny approximates the C 4-stage pipeline)
# ---------------------------------------------------------------------------

def run_canny(gray, cfg):
    blur = cv2.GaussianBlur(gray, (3, 3), cfg.sigma)
    edges = cv2.Canny(blur, cfg.canny_low, cfg.canny_high, apertureSize=3, L2gradient=False)
    edges = np.where(edges > 0, 255, 0).astype(np.uint8)
    return blur, edges


# ---------------------------------------------------------------------------
#  Contour detection (aligned with openMorph.c contourDetect)
# ---------------------------------------------------------------------------

_NEIGHBORS = [(0, -1), (1, -1), (1, 0), (1, 1),
              (0, 1), (-1, 1), (-1, 0), (-1, -1)]


def _bfs_contour(edges, visited, start_x, start_y, tag, size_max):
    """8-neighbor BFS. Returns (pixel_list, endpoint_count, sumXX, sumYY, sumXY, sumXXX, sumYYY, sumXXY, sumXYY, abandon)."""
    h, w = edges.shape
    q = deque()
    q.append((start_x, start_y))
    visited[start_y, start_x] = tag

    pixels = []
    endpoint_count = 0
    abandon = False
    sum_xx = sum_yy = sum_xy = 0
    sum_xxx = sum_yyy = sum_xxy = sum_xyy = 0

    while q:
        x, y = q.popleft()
        pixels.append((x, y))

        if not abandon:
            xx = x * x
            yy = y * y
            sum_xx += xx
            sum_yy += yy
            sum_xy += x * y
            sum_xxx += xx * x
            sum_yyy += yy * y
            sum_xxy += xx * y
            sum_xyy += x * yy

        white_n = 0
        for dx, dy in _NEIGHBORS:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h:
                if edges[ny, nx] == 255:
                    white_n += 1
                    if visited[ny, nx] == 0:
                        visited[ny, nx] = tag
                        q.append((nx, ny))

        if not abandon and white_n < 2:
            endpoint_count += 1

        if not abandon and (len(pixels) > size_max or endpoint_count > 2):
            abandon = True

    return pixels, endpoint_count, sum_xx, sum_yy, sum_xy, sum_xxx, sum_yyy, sum_xxy, sum_xyy, abandon


def _orientation_from_pixels_dual_density(pixels, mean_x, mean_y, mxx, myy, mxy):
    """Compute ^ tip direction using ray-cone method.

    NOTE(P3): legacy 合成仿真启发式, 非固件保真路径(固件用 bright-core side-spread)。

    The ^ shape has a key geometric property:
    - Tip end: two arms converge to a single point ON the principal axis
    - Base end: two arms diverge AWAY from the principal axis

    So in the far region of each half-axis:
    - Tip side has pixels concentrated near the axis (small perpendicular distance)
    - Base side has pixels spread away from the axis (large perpendicular distance)

    We count pixels that are both far from centroid AND close to the axis.
    The side with MORE such pixels is the tip direction.
    """
    theta = 0.5 * math.atan2(2.0 * mxy, mxx - myy)
    n = len(pixels)
    if n == 0:
        return theta

    axis = theta + math.pi / 2
    cos_t = math.cos(axis)
    sin_t = math.sin(axis)

    t_values = [(x - mean_x) * cos_t + (y - mean_y) * sin_t for x, y in pixels]
    t_max = max(t_values)
    t_min = min(t_values)

    if t_max <= 0.0 or t_min >= 0.0:
        return axis

    half_extent = max(abs(t_max), abs(t_min))

    # Use outer 40% as "far region" (more pixels -> better statistics)
    far_thresh = 0.6 * half_extent

    # Perpendicular distance from axis
    perp_values = [-(x - mean_x) * sin_t + (y - mean_y) * cos_t for x, y in pixels]

    # Cone width: 30% of half_extent (wider cone -> more robust)
    cone_width = 0.30 * half_extent
    if cone_width < 2.0:
        cone_width = 2.0

    n_pos_ray = 0
    n_neg_ray = 0
    for i in range(n):
        t = t_values[i]
        perp = abs(perp_values[i])
        if perp <= cone_width:
            if t >= far_thresh:
                n_pos_ray += 1
            elif t <= -far_thresh:
                n_neg_ray += 1

    # Tip direction has MORE on-axis pixels (convergence point)
    if n_pos_ray >= n_neg_ray:
        result = axis
    else:
        result = axis + math.pi

    while result > math.pi:
        result -= 2.0 * math.pi
    while result < -math.pi:
        result += 2.0 * math.pi
    return result

    # Normalize to [-PI, PI]
    while result > math.pi:
        result -= 2.0 * math.pi
    while result < -math.pi:
        result += 2.0 * math.pi
    return result


def _wrap_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _principal_axis(mxx, myy, mxy):
    theta = 0.5 * math.atan2(2.0 * mxy, mxx - myy)
    return _wrap_pi(theta + math.pi / 2.0)


def _orientation_from_pixels_ray_balance_detail(pixels, mean_x, mean_y, mxx, myy, mxy):
    """Compute ^ tip direction from centroid-axis ray occupancy and near-axis density.

    NOTE(P3): legacy 合成仿真启发式, 非固件保真路径(固件用 bright-core side-spread)。

    This targets the real chevron geometry:
    - Tip side: the centroid-to-tip ray intersects the converging apex region.
    - Base side: the opposite ray runs between the two open arms and is mostly empty.

    The score intentionally uses only the PCA axis and pixel distribution. Third moments
    are not used here, so a skewness sign flip cannot directly create a 180-degree flip.
    """
    n = len(pixels)
    axis = _principal_axis(mxx, myy, mxy)
    if n == 0:
        return axis, 0.0, {}

    cos_t = math.cos(axis)
    sin_t = math.sin(axis)
    t_values = []
    p_values = []
    pixel_set = set()
    for x, y in pixels:
        dx = x - mean_x
        dy = y - mean_y
        t_values.append(dx * cos_t + dy * sin_t)
        p_values.append(-dx * sin_t + dy * cos_t)
        pixel_set.add((int(x), int(y)))

    pos_extent = max([t for t in t_values if t > 0.0], default=0.0)
    neg_extent = max([-t for t in t_values if t < 0.0], default=0.0)
    if pos_extent <= 1.0 or neg_extent <= 1.0:
        return axis, 0.0, {}

    half_extent = max(pos_extent, neg_extent)
    cone_width = max(1.5, 0.24 * min(pos_extent, neg_extent))
    ray_radius = 1 if half_extent < 24.0 else 2

    def side_score(sign, extent):
        far_start = 0.28 * extent
        far_end = 0.96 * extent
        cone_score = 0.0
        near_count = 0
        far_total = 0
        off_axis_penalty = 0.0

        for t, p in zip(t_values, p_values):
            signed_t = sign * t
            if signed_t < far_start:
                continue
            far_total += 1
            abs_p = abs(p)
            far_weight = min(1.0, signed_t / max(extent, 1e-6))
            if abs_p <= cone_width:
                near_count += 1
                cone_score += (1.0 - abs_p / cone_width) * (0.5 + 0.5 * far_weight)
            else:
                off_axis_penalty += min(abs_p / max(cone_width, 1e-6), 3.0) * 0.05

        ray_hits = 0.0
        steps = max(1, int(far_end - far_start) + 1)
        for i in range(steps):
            d = far_start + (far_end - far_start) * (i / max(steps - 1, 1))
            rx = int(round(mean_x + sign * cos_t * d))
            ry = int(round(mean_y + sign * sin_t * d))
            hit = False
            for yy in range(ry - ray_radius, ry + ray_radius + 1):
                for xx in range(rx - ray_radius, rx + ray_radius + 1):
                    if (xx, yy) in pixel_set:
                        hit = True
                        break
                if hit:
                    break
            if hit:
                ray_hits += 0.5 + 0.5 * (d / max(extent, 1e-6))

        density_norm = math.sqrt(max(far_total, 1))
        score = (2.0 * ray_hits) + (cone_score / density_norm) + (0.08 * near_count) - off_axis_penalty
        return score, float(near_count), float(off_axis_penalty)

    pos_score, pos_near, pos_off = side_score(1.0, pos_extent)
    neg_score, neg_near, neg_off = side_score(-1.0, neg_extent)
    result = axis if pos_score >= neg_score else axis + math.pi
    confidence = abs(pos_score - neg_score) / (abs(pos_score) + abs(neg_score) + 1e-6)
    confidence = max(0.0, min(1.0, confidence))
    metrics = {
        "score_pos": pos_score,
        "score_neg": neg_score,
        "near_pos": pos_near,
        "near_neg": neg_near,
        "off_pos": pos_off,
        "off_neg": neg_off,
    }
    return _wrap_pi(result), confidence, metrics


def _orientation_from_pixels_ray_balance(pixels, mean_x, mean_y, mxx, myy, mxy):
    return _orientation_from_pixels_ray_balance_detail(pixels, mean_x, mean_y, mxx, myy, mxy)[0]


def _compute_orientation(pixels, mean_x, mean_y, mxx, myy, mxy):
    """Compute tip direction using 2nd-order PCA + 3rd-order skewness (mirrors old C)."""
    theta = 0.5 * math.atan2(2.0 * mxy, mxx - myy)
    n = len(pixels)
    if n == 0:
        return theta + math.pi / 2

    sx = sy = sxx = syy = sxy = 0
    sxxx = syyy = sxxy = sxyy = 0
    for x, y in pixels:
        sx += x; sy += y
        xx = x * x; yy = y * y
        sxx += xx; syy += yy; sxy += x * y
        sxxx += xx * x; syyy += yy * y
        sxxy += xx * y; sxyy += x * yy

    fn = float(n)
    mx = sx / fn
    my = sy / fn

    m30 = sxxx / fn - 3.0 * mx * sxx / fn + 2.0 * mx ** 3
    m03 = syyy / fn - 3.0 * my * syy / fn + 2.0 * my ** 3
    m21 = sxxy / fn - 2.0 * mx * sxy / fn - my * sxx / fn + 2.0 * mx * mx * my
    m12 = sxyy / fn - 2.0 * my * sxy / fn - mx * syy / fn + 2.0 * mx * my * my

    sin_t = math.sin(theta)
    cos_t = math.cos(theta)
    a, b = -sin_t, cos_t
    skew = a**3 * m30 + 3.0 * a**2 * b * m21 + 3.0 * a * b**2 * m12 + b**3 * m03

    return (theta + math.pi / 2) if skew >= 0 else (theta - math.pi / 2)


def _orientation_from_moments(mxx, myy, mxy, m30, m03, m21, m12):
    """Compute orientation from pre-computed 2nd+3rd order central moments (no re-scan)."""
    theta = 0.5 * math.atan2(2.0 * mxy, mxx - myy)
    sin_t = math.sin(theta)
    cos_t = math.cos(theta)
    a, b = -sin_t, cos_t
    skew = a**3 * m30 + 3.0 * a**2 * b * m21 + 3.0 * a * b**2 * m12 + b**3 * m03
    return (theta + math.pi / 2) if skew >= 0 else (theta - math.pi / 2)


def _orientation_from_pixels(pixels, mean_x, mean_y, mxx, myy, mxy, m30, m03, m21, m12, method):
    # NOTE(P3): m3 / dual_density / ray_balance 均为本合成仿真器的 legacy 启发式朝向法,
    # 与固件实际采用的 bright-core side-spread 路径(om_binarycc.c binaryCcComputeBrightCoreOrientation
    # / native_binarycc computeBrightCoreOrientation)均不一致。不得用作 sim↔firmware 朝向保真依据。
    if method == "ray_balance":
        return _orientation_from_pixels_ray_balance_detail(pixels, mean_x, mean_y, mxx, myy, mxy)
    if method == "dual_density":
        return _orientation_from_pixels_dual_density(pixels, mean_x, mean_y, mxx, myy, mxy), 1.0, {}
    if method == "m3":
        return _wrap_pi(_orientation_from_moments(mxx, myy, mxy, m30, m03, m21, m12)), 1.0, {}
    raise ValueError("Unknown orientation_method: {}".format(method))


def compute_hu_moments(mxx, myy, mxy, m30, m03, m21, m12, n):
    """Compute 7 Hu invariant moments (mirrors C computeHuMoments)."""
    fn = float(n)
    sqrt_n = math.sqrt(fn)
    inv_n = 1.0 / fn
    inv_n15 = inv_n / sqrt_n

    eta20 = mxx * inv_n
    eta02 = myy * inv_n
    eta11 = mxy * inv_n
    eta30 = m30 * inv_n15
    eta03 = m03 * inv_n15
    eta21 = m21 * inv_n15
    eta12 = m12 * inv_n15

    h = [0.0] * 7
    h[0] = eta20 + eta02
    h[1] = (eta20 - eta02) ** 2 + 4.0 * eta11 ** 2

    t1 = eta30 - 3.0 * eta12
    t2 = 3.0 * eta21 - eta03
    h[2] = t1 ** 2 + t2 ** 2

    t3 = eta30 + eta12
    t4 = eta21 + eta03
    h[3] = t3 ** 2 + t4 ** 2

    t3sq = t3 ** 2
    t4sq = t4 ** 2
    h[4] = t1 * t3 * (t3sq - 3.0 * t4sq) + t2 * t4 * (3.0 * t3sq - t4sq)
    h[5] = (eta20 - eta02) * (t3sq - t4sq) + 4.0 * eta11 * t3 * t4
    h[6] = t2 * t3 * (t3sq - 3.0 * t4sq) - t1 * t4 * (3.0 * t3sq - t4sq)

    return h


# Hu moment weights (mirrors C huMomentWeights: low-order reliable, h6 = noise �� skip)
HU_MOMENT_WEIGHTS = [2.0, 2.0, 1.5, 1.5, 0.5, 0.5, 0.0]
HU_TOPK = 12
USE_FAST_LOG = True


def _fast_log_positive(x: float) -> float:
    if not USE_FAST_LOG:
        return math.log(x)
    # �� C ��һ��: IEEE754 �ֽ� + ln(1+y) ���׽���
    b = struct.unpack('<I', struct.pack('<f', float(x)))[0]
    exp2 = ((b >> 23) & 0xFF) - 127
    mant_bits = (b & 0x7FFFFF) | 0x3F800000
    m = struct.unpack('<f', struct.pack('<I', mant_bits))[0]
    y = m - 1.0
    ln_m = y - 0.5 * y * y + (1.0 / 3.0) * y * y * y
    return ln_m + exp2 * 0.69314718056


def hu_match_distance(hu_a, hu_b):
    """Weighted log-space L1 distance (aligned with C-side unrolled implementation)."""
    a0 = max(abs(hu_a[0]), 1e-12); b0 = max(abs(hu_b[0]), 1e-12)
    a1 = max(abs(hu_a[1]), 1e-12); b1 = max(abs(hu_b[1]), 1e-12)
    a2 = max(abs(hu_a[2]), 1e-12); b2 = max(abs(hu_b[2]), 1e-12)
    a3 = max(abs(hu_a[3]), 1e-12); b3 = max(abs(hu_b[3]), 1e-12)
    a4 = max(abs(hu_a[4]), 1e-12); b4 = max(abs(hu_b[4]), 1e-12)
    a5 = max(abs(hu_a[5]), 1e-12); b5 = max(abs(hu_b[5]), 1e-12)

    d0 = _fast_log_positive(a0) - _fast_log_positive(b0)
    d1 = _fast_log_positive(a1) - _fast_log_positive(b1)
    d2 = _fast_log_positive(a2) - _fast_log_positive(b2)
    d3 = _fast_log_positive(a3) - _fast_log_positive(b3)
    d4 = _fast_log_positive(a4) - _fast_log_positive(b4)
    d5 = _fast_log_positive(a5) - _fast_log_positive(b5)

    return (2.0 * abs(d0) + 2.0 * abs(d1) +
            1.5 * abs(d2) + 1.5 * abs(d3) +
            0.5 * abs(d4) + 0.5 * abs(d5))


def generate_chevron_template(arm_length=25, thickness=4, image_size=128):
    """Generate Hu moments for a canonical ^ shape (for use as template)."""
    img = np.zeros((image_size, image_size), dtype=np.uint8)
    cx, cy = image_size // 2, image_size // 2
    half_open = math.radians(35)
    tip = (0.0, -arm_length)
    left = (-arm_length * math.sin(half_open), arm_length * math.cos(half_open) - arm_length)
    right = (arm_length * math.sin(half_open), arm_length * math.cos(half_open) - arm_length)
    pts = np.array([[int(round(left[0]+cx)), int(round(left[1]+cy))],
                    [int(round(tip[0]+cx)), int(round(tip[1]+cy))],
                    [int(round(right[0]+cx)), int(round(right[1]+cy))]], dtype=np.int32)
    cv2.polylines(img, [pts], isClosed=False, color=255, thickness=thickness, lineType=cv2.LINE_AA)
    # Run Canny to get edge contour
    blur = cv2.GaussianBlur(img, (3, 3), 0.75)
    edges = cv2.Canny(blur, 100, 140, apertureSize=3, L2gradient=False)
    edges = np.where(edges > 0, 255, 0).astype(np.uint8)
    # BFS the largest contour
    visited = np.zeros_like(edges, dtype=np.uint32)
    best_pixels = []
    tag = 0
    for y in range(edges.shape[0]):
        for x in range(edges.shape[1]):
            if edges[y, x] == 255 and visited[y, x] == 0:
                tag += 1
                pix, _, sxx, syy, sxy, sxxx, syyy, sxxy, sxyy, abn = _bfs_contour(
                    edges, visited, x, y, tag, 50000)
                if not abn and len(pix) > len(best_pixels):
                    best_pixels = pix
                    best_sums = (sxx, syy, sxy, sxxx, syyy, sxxy, sxyy)
    if not best_pixels:
        return [0.0] * 7
    n = len(best_pixels)
    fn = float(n)
    sum_x = sum(p[0] for p in best_pixels)
    sum_y = sum(p[1] for p in best_pixels)
    mean_x = sum_x / fn
    mean_y = sum_y / fn
    sxx, syy, sxy, sxxx, syyy, sxxy, sxyy = best_sums
    mxx = sxx / fn - mean_x * mean_x
    myy = syy / fn - mean_y * mean_y
    mxy = sxy / fn - mean_x * mean_y
    m30 = sxxx / fn - 3.0 * mean_x * sxx / fn + 2.0 * mean_x ** 3
    m03 = syyy / fn - 3.0 * mean_y * syy / fn + 2.0 * mean_y ** 3
    m21 = sxxy / fn - 2.0 * mean_x * sxy / fn - mean_y * sxx / fn + 2.0 * mean_x * mean_x * mean_y
    m12 = sxyy / fn - 2.0 * mean_y * sxy / fn - mean_x * syy / fn + 2.0 * mean_x * mean_y * mean_y
    return compute_hu_moments(mxx, myy, mxy, m30, m03, m21, m12, n)


def contour_detect(edges, cfg, gray=None):
    h, w = edges.shape
    visited = np.zeros((h, w), dtype=np.uint32)

    contours = []
    selected_index = 0
    tag_counter = 0

    hu_enabled = cfg.shape_weight > 0.0 and cfg.hu_template is not None

    # ROI
    if cfg.roi_radius > 0:
        roi_x0 = max(0, cfg.vision_center_x - cfg.roi_radius)
        roi_y0 = max(0, cfg.vision_center_y - cfg.roi_radius)
        roi_x1 = min(w - 1, cfg.vision_center_x + cfg.roi_radius)
        roi_y1 = min(h - 1, cfg.vision_center_y + cfg.roi_radius)
    else:
        roi_x0, roi_y0, roi_x1, roi_y1 = 0, 0, w - 1, h - 1

    early_stop_sq = cfg.early_stop_radius ** 2 if cfg.early_stop_radius > 0 else 0
    scan_done = False

    # Per-contour buffers (mirrors C static arrays)
    hu_buf = [0.0] * cfg.max_contours  # index-aligned cache; only Top-K filled in phase2
    dist_sq_buf = []  # distance-to-center squared
    mom_buf = []      # (mxx, myy, mxy, m30, m03, m21, m12)

    # ========== Phase 1: scan all contours and collect data ==========
    for y0 in range(roi_y0, roi_y1 + 1):
        if scan_done:
            break
        for x0 in range(roi_x0, roi_x1 + 1):
            if scan_done or len(contours) >= cfg.max_contours:
                break
            if edges[y0, x0] != 255 or visited[y0, x0] != 0:
                continue

            tag_counter += 1
            pixels, ep_count, sxx, syy, sxy, sxxx, syyy, sxxy, sxyy, abandon = _bfs_contour(
                edges, visited, x0, y0, tag_counter, cfg.size_max)

            total = len(pixels)
            if total == 0 or abandon:
                continue

            if ep_count > 2:
                continue

            if total < cfg.size_min or total > cfg.size_max:
                continue

            # centroid & 2nd-order moments
            sum_x = sum(p[0] for p in pixels)
            sum_y = sum(p[1] for p in pixels)
            fn = float(total)
            mean_x = sum_x / fn
            mean_y = sum_y / fn
            center_x = int(sum_x // total)
            center_y = int(sum_y // total)
            mxx = sxx / fn - mean_x * mean_x
            myy = syy / fn - mean_y * mean_y
            mxy = sxy / fn - mean_x * mean_y

            # 3rd-order central moments
            m30 = sxxx / fn - 3.0 * mean_x * sxx / fn + 2.0 * mean_x ** 3
            m03 = syyy / fn - 3.0 * mean_y * syy / fn + 2.0 * mean_y ** 3
            m21 = sxxy / fn - 2.0 * mean_x * sxy / fn - mean_y * sxx / fn + 2.0 * mean_x * mean_x * mean_y
            m12 = sxyy / fn - 2.0 * mean_y * sxy / fn - mean_x * syy / fn + 2.0 * mean_x * mean_y * mean_y

            # eccentricity pre-filter
            eig_sum = mxx + myy
            eig_diff2 = (mxx - myy) ** 2 + 4.0 * mxy * mxy
            if eig_sum > 0 and eig_diff2 > 0:
                ratio_k = (cfg.eccentricity_min - 1.0) / (cfg.eccentricity_min + 1.0)
                bound = eig_sum * ratio_k
                if eig_diff2 < bound * bound:
                    continue

            # centroid brightness upper-bound filter: ^ centroid on dark bg, too-white is not ^
            if cfg.brightness_max < 255 and gray is not None:
                if int(gray[center_y, center_x]) > cfg.brightness_max:
                    continue

            # centroid inside/outside filter (ray casting)
            if cfg.centroid_feature in (0, 1):
                crossings = 0
                prev_edge = 0
                for cx in range(center_x + 1, w):
                    is_edge = 1 if visited[center_y, cx] == tag_counter else 0
                    if is_edge and not prev_edge:
                        crossings += 1
                    prev_edge = is_edge
                centroid_inside = crossings & 1
                if cfg.centroid_feature == 0 and not centroid_inside:
                    continue
                if cfg.centroid_feature == 1 and centroid_inside:
                    continue

            # Orientation method is configurable so stress tests can compare the
            # C-side ray_balance implementation against historical m3 controls.
            orientation, orientation_confidence, orientation_metrics = _orientation_from_pixels(
                pixels, mean_x, mean_y, mxx, myy, mxy, m30, m03, m21, m12,
                cfg.orientation_method)

            contours.append(ContourInfo(
                centerX=center_x, centerY=center_y,
                contourSize=total, orientation=orientation,
                orientationConfidence=orientation_confidence,
                orientationScorePos=orientation_metrics.get("score_pos", 0.0),
                orientationScoreNeg=orientation_metrics.get("score_neg", 0.0),
                orientationNearPos=orientation_metrics.get("near_pos", 0.0),
                orientationNearNeg=orientation_metrics.get("near_neg", 0.0),
                orientationOffPos=orientation_metrics.get("off_pos", 0.0),
                orientationOffNeg=orientation_metrics.get("off_neg", 0.0)))

            # Store per-contour data for phase 2
            ddx = center_x - cfg.vision_center_x
            ddy = center_y - cfg.vision_center_y
            dist_sq = ddx * ddx + ddy * ddy
            dist_sq_buf.append(dist_sq)
            mom_buf.append((mxx, myy, mxy, m30, m03, m21, m12))

            # Hu�����ڵڶ��׶ν���Top-K��ѡ���㣬��һ�׶ν��ռ�������

            # early stop only when Hu disabled (Hu mode needs all contours)
            if not hu_enabled and early_stop_sq > 0 and dist_sq <= early_stop_sq:
                scan_done = True
                break

    # ========== Phase 2: select best contour from collected data ==========
    n_contours = len(contours)
    if n_contours > 0:
        if hu_enabled and n_contours > 1:
            # Hu-first strategy: compute Hu for ALL candidates, filter by threshold,
            # then pick closest to vision center among shape-qualified ones.
            qualified = []
            for k in range(n_contours):
                mxx, myy, mxy, m30, m03, m21, m12 = mom_buf[k]
                hu = compute_hu_moments(mxx, myy, mxy, m30, m03, m21, m12, contours[k].contourSize)
                d_hu = hu_match_distance(hu, cfg.hu_template)
                hu_buf[k] = d_hu
                if d_hu <= cfg.hu_lost_threshold:
                    qualified.append(k)

            if qualified:
                # Among shape-qualified candidates, pick by combined score:
                # lower Hu distance + closer to vision center
                # Normalize both to [0,1] range, weight Hu more heavily
                max_dist_sq = max(dist_sq_buf[k] for k in qualified) or 1
                min_hu = min(hu_buf[k] for k in qualified)
                max_hu = max(hu_buf[k] for k in qualified)
                hu_range = max_hu - min_hu if max_hu > min_hu else 1.0

                best_score = float('inf')
                for k in qualified:
                    hu_norm = (hu_buf[k] - min_hu) / hu_range if hu_range > 0 else 0.0
                    dist_norm = dist_sq_buf[k] / max_dist_sq
                    score = cfg.shape_weight * hu_norm + (1.0 - cfg.shape_weight) * dist_norm
                    if score < best_score:
                        best_score = score
                        selected_index = k
            else:
                # No shape-qualified candidate: pick closest (will be marked lost)
                selected_index = min(range(n_contours), key=lambda k: dist_sq_buf[k])
        elif not hu_enabled:
            # Pure distance selection
            best_dist = dist_sq_buf[0]
            selected_index = 0
            for k in range(1, n_contours):
                if dist_sq_buf[k] < best_dist:
                    best_dist = dist_sq_buf[k]
                    selected_index = k
        # n_contours == 1: selected_index stays 0

    sel_orientation = 0.0
    target_lost = True   # default: lost (no contours)
    if contours:
        sel_orientation = contours[selected_index].orientation
        # Target lost check: Hu distance of selected contour exceeds threshold
        if hu_enabled and cfg.hu_lost_threshold > 0.0:
            target_lost = hu_buf[selected_index] > cfg.hu_lost_threshold
        else:
            target_lost = False

    return DetectionResult(
        contourCount=len(contours),
        selectedIndex=selected_index if contours else 0,
        orientation=sel_orientation,
        targetLost=target_lost,
        contours=contours,
    )


# ---------------------------------------------------------------------------
#  Visualization / export
# ---------------------------------------------------------------------------

def render_overlay(gray, edges, result, cfg):
    canvas = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    # edge pixels in green
    ys, xs = np.where(edges == 255)
    canvas[ys, xs] = (0, 220, 0)

    for i, c in enumerate(result.contours):
        is_sel = (i == result.selectedIndex)
        color = (0, 0, 255) if is_sel else (255, 128, 0)
        cv2.circle(canvas, (c.centerX, c.centerY), 3, color, -1)
        label = "#{} sz={}".format(i, c.contourSize)
        cv2.putText(canvas, label, (c.centerX + 5, c.centerY - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, color, 1, cv2.LINE_AA)

        # orientation arrow
        arrow_len = 18 if is_sel else 12
        ex = int(c.centerX + arrow_len * math.cos(c.orientation))
        ey = int(c.centerY + arrow_len * math.sin(c.orientation))
        cv2.arrowedLine(canvas, (c.centerX, c.centerY), (ex, ey), color, 1, tipLength=0.3)

    # vision center marker
    cv2.drawMarker(canvas, (cfg.vision_center_x, cfg.vision_center_y),
                   (0, 255, 255), cv2.MARKER_CROSS, 8, 1)

    return canvas


def save_result_json(path, result, cfg):
    payload = {
        "config": asdict(cfg),
        "result": {
            "contourCount": result.contourCount,
            "selectedIndex": result.selectedIndex,
            "orientation": result.orientation,
            "targetLost": result.targetLost,
            "contours": [asdict(c) for c in result.contours],
        },
    }
    Path(path).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


# ---------------------------------------------------------------------------
#  Beacon detection (aligned with openMorph.c [6] beaconDetect)
# ---------------------------------------------------------------------------

@dataclass
class BeaconSimConfig:
    sigma: float = 0.75
    canny_low: int = 100
    canny_high: int = 140
    size_min: int = 10
    size_max: int = 10_000
    ecc_max: float = 3.0            # max eigMax/eigMin (1.0 = circle only)
    brightness_min: int = 120       # interior average brightness threshold
    max_endpoints: int = 6          # beacon edges often fragment
    max_beacons: int = 100


@dataclass
class BeaconInfo:
    centerX: int
    centerY: int
    contourSize: int
    brightness: int


@dataclass
class BeaconDetectionResult:
    beaconCount: int
    beacons: list[BeaconInfo]


def _bfs_beacon(edges, visited, start_x, start_y, tag, size_max, max_endpoints):
    """Simplified 8-neighbor BFS: only 2nd-order moments (no 3rd order).
    Returns (pixel_list, endpoint_count, sumXX, sumYY, sumXY, abandon)."""
    h, w = edges.shape
    q = deque()
    q.append((start_x, start_y))
    visited[start_y, start_x] = tag

    pixels = []
    endpoint_count = 0
    abandon = False
    sum_xx = sum_yy = sum_xy = 0

    while q:
        x, y = q.popleft()
        pixels.append((x, y))

        if not abandon:
            sum_xx += x * x
            sum_yy += y * y
            sum_xy += x * y

        white_n = 0
        for dx, dy in _NEIGHBORS:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h:
                if edges[ny, nx] == 255:
                    white_n += 1
                    if visited[ny, nx] == 0:
                        visited[ny, nx] = tag
                        q.append((nx, ny))

        if not abandon and white_n < 2:
            endpoint_count += 1

        if not abandon and (len(pixels) > size_max or endpoint_count > max_endpoints):
            abandon = True

    return pixels, endpoint_count, sum_xx, sum_yy, sum_xy, abandon


def beacon_detect(edges, gray, cfg):
    """Detect multiple IR beacons (mirrors C beaconDetect).

    Parameters
    ----------
    edges : np.ndarray  - Canny edge image (uint8, 255=edge)
    gray  : np.ndarray  - original grayscale image (for brightness check)
    cfg   : BeaconSimConfig
    """
    h, w = edges.shape
    visited = np.zeros((h, w), dtype=np.uint32)

    beacons = []
    tag_counter = 0

    # pre-compute eccentricity threshold (mirrors C eccMaxRatioK)
    k = (cfg.ecc_max - 1.0) / (cfg.ecc_max + 1.0)
    ecc_max_ratio_k = k * k

    for y0 in range(h):
        if len(beacons) >= cfg.max_beacons:
            break
        for x0 in range(w):
            if len(beacons) >= cfg.max_beacons:
                break
            if edges[y0, x0] != 255 or visited[y0, x0] != 0:
                continue

            tag_counter += 1
            pixels, ep_count, sxx, syy, sxy, abandon = _bfs_beacon(
                edges, visited, x0, y0, tag_counter, cfg.size_max, cfg.max_endpoints)

            total = len(pixels)
            if total == 0 or abandon:
                continue

            # closed contour filter
            if ep_count > cfg.max_endpoints:
                continue

            # size filter
            if total < cfg.size_min or total > cfg.size_max:
                continue

            # centroid & 2nd-order moments
            sum_x = sum(p[0] for p in pixels)
            sum_y = sum(p[1] for p in pixels)
            fn = float(total)
            mean_x = sum_x / fn
            mean_y = sum_y / fn
            center_x = int(sum_x // total)
            center_y = int(sum_y // total)
            mxx = sxx / fn - mean_x * mean_x
            myy = syy / fn - mean_y * mean_y
            mxy = sxy / fn - mean_x * mean_y

            # eccentricity upper-bound filter (no-sqrt, mirrors C)
            eig_sum = mxx + myy
            eig_diff2 = (mxx - myy) ** 2 + 4.0 * mxy * mxy
            if eig_sum > 0.0:
                bound = eig_sum * eig_sum * ecc_max_ratio_k
                if eig_diff2 > bound:
                    continue

            # �������ȼ��: �����Բ�����ı������������, �����ؼ����ж�
            centroid_brightness = int(gray[center_y, center_x])
            if centroid_brightness < cfg.brightness_min:
                continue

            beacons.append(BeaconInfo(
                centerX=center_x, centerY=center_y,
                contourSize=total, brightness=centroid_brightness))

    return BeaconDetectionResult(
        beaconCount=len(beacons),
        beacons=beacons,
    )
