"""Synthetic beacon scene helpers shared by the retained tracking replay."""

from __future__ import annotations

import math

import cv2

W, H = 188, 120
NOISE_SIGMA = 8.0
SIGMA, LOW, HIGH = 0.75, 60, 100
SIZE_MIN, SIZE_MAX = 8, 5000
ECC_MAX = 5.0
BRIGHTNESS_MIN = 40
MAX_ENDPOINTS = 20


def draw_filled_ellipse(image, center_x, center_y, axis_a, axis_b,
                        rotation_deg, brightness):
    """Draw a filled IR-like beacon."""
    cv2.ellipse(
        image,
        (center_x, center_y),
        (axis_a, axis_b),
        rotation_deg,
        0,
        360,
        int(brightness),
        -1,
        cv2.LINE_AA,
    )


def draw_streak(image, center_x, center_y, length, angle_deg,
                brightness, thickness=1):
    """Draw a non-closed IR artifact."""
    radians = math.radians(angle_deg)
    delta_x = length * math.cos(radians) / 2
    delta_y = length * math.sin(radians) / 2
    start = (int(center_x - delta_x), int(center_y - delta_y))
    end = (int(center_x + delta_x), int(center_y + delta_y))
    cv2.line(image, start, end, int(brightness), thickness, cv2.LINE_8)


def bounce_clamp(value, lower, upper, velocity):
    """Clamp a moving coordinate and reverse its velocity at a boundary."""
    if value < lower:
        return lower, abs(velocity)
    if value > upper:
        return upper, -abs(velocity)
    return value, velocity
