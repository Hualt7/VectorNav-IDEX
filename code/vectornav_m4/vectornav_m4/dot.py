"""The red dot (v3.1): find it in the colour image, check its shape, size and height with the depth image,
count the frames in a row. The M3 disc finder with the Phase 2 settings. OpenCV is imported when called,
so this file loads without it.
"""
import math

import numpy as np


def red_contours(bgr, p):
    """Red blobs (two hue bands, red wraps round 0), biggest first."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lo1 = np.array([0, p.red_s_min, p.red_v_min], dtype=np.uint8)
    hi1 = np.array([p.red_h_low_max, 255, 255], dtype=np.uint8)
    lo2 = np.array([p.red_h_high_min, p.red_s_min, p.red_v_min], dtype=np.uint8)
    hi2 = np.array([180, 255, 255], dtype=np.uint8)
    mask = cv2.inRange(hsv, lo1, hi1) | cv2.inRange(hsv, lo2, hi2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    res = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = res[0] if len(res) == 2 else res[1]
    return sorted(cnts, key=cv2.contourArea, reverse=True)


def shrink(bgr, width):
    """The colour image no wider than width (the search needs no more)."""
    import cv2
    h, w = bgr.shape[:2]
    if w <= width:
        return bgr
    return cv2.resize(bgr, (width, max(1, int(round(h * width / w)))), interpolation=cv2.INTER_AREA)


def depth_at(depth_m, cx, cy, half_px):
    """Median depth (m) of the valid pixels round (cx, cy), given as 0..1 of the image."""
    h, w = depth_m.shape[:2]
    u, v = int(cx * (w - 1)), int(cy * (h - 1))
    win = depth_m[max(0, v - half_px):v + half_px + 1, max(0, u - half_px):u + half_px + 1]
    win = win[np.isfinite(win) & (win > 0.05) & (win < 6.0)]
    if win.size == 0:
        return None
    return float(np.median(win))


def reject(b, p):
    """Why a red blob is not the dot ('' = it is)."""
    if p.dot_round_min > 0 and b['circ'] < p.dot_round_min:
        return 'not round'
    if b['depth'] is None:
        return 'no depth'
    if p.dot_size_tol > 0 and b['size'] > p.dot_size_tol:
        return 'too big'
    if p.dot_size_tol > 0 and b['size'] < 1.0 / p.dot_size_tol:
        return 'too small'
    if p.dot_height_tol_m > 0 and abs(b['height'] - p.dot_height_m) > p.dot_height_tol_m:
        return 'too high' if b['height'] > p.dot_height_m else 'too low'
    return ''


NONE = {'cx': 0.5, 'cy': 0.5, 'area': 0.0, 'circ': None, 'depth': None, 'size': None, 'height': None, 'why': 'no red'}


def find_dot(bgr, depth_m, p, half_px=3, max_blobs=5):
    """The red dot: round, the right size for its depth, the right height off the floor.

    Returns (found, blob): blob has cx, cy (0..1 of the image), area (share of the image), circ (roundness),
    depth (lens to dot, m), size (seen size over the size expected at that depth), height (above the floor, m)
    and why ('ok', or the reason the biggest red blob failed). cam_pitch_deg tilts the height sum.
    """
    import cv2
    bgr = shrink(bgr, p.dot_image_width)
    h, w = bgr.shape[:2]
    fx = 0.5 / math.tan(math.radians(p.dot_hfov_deg) / 2.0)     # focal length over the image width
    ph = math.radians(p.cam_pitch_deg)
    first = None
    for c in red_contours(bgr, p)[:max_blobs]:
        a = cv2.contourArea(c)
        if a / float(w * h) < p.dot_min_area_frac:
            break
        m = cv2.moments(c)
        per = cv2.arcLength(c, True)
        if m['m00'] <= 0 or per <= 0:
            continue
        b = {'cx': m['m10'] / m['m00'] / w, 'cy': m['m01'] / m['m00'] / h, 'area': a / float(w * h),
             'circ': 4.0 * math.pi * a / per ** 2, 'depth': None, 'size': None, 'height': None}
        src = ''
        if depth_m is not None:
            b['depth'] = depth_at(depth_m, b['cx'], b['cy'], half_px)
            if b['depth'] is None:
                # no depth on the dot itself (glossy): the wall round it is the same plane, then straight ahead
                r_px = int(1.6 * math.sqrt(a / math.pi) / w * depth_m.shape[1])
                b['depth'], src = depth_at(depth_m, b['cx'], b['cy'], r_px), ' (wall depth)'
                if b['depth'] is None:
                    b['depth'], src = depth_at(depth_m, 0.5, 0.5, 4 * half_px), ' (depth ahead)'
        if b['depth'] is not None:
            z = b['depth']
            b['size'] = (2.0 * math.sqrt(a / math.pi) / w) / (fx * p.dot_diameter_m / z)
            y_down = (b['cy'] - 0.5) * h / (fx * w) * z          # camera frame, below the optical axis
            b['height'] = p.cam_height_m - (y_down * math.cos(ph) + z * math.sin(ph))
        b['why'] = reject(b, p)
        if not b['why']:
            b['why'] = 'ok' + src
            return True, b
        first = first or b
    return False, (first or dict(NONE))


class Counter:
    """Frames in a row with the dot. seen = at least dot_frames of them."""

    def __init__(self, p):
        self.p = p
        self.in_row = 0

    def update(self, found):
        self.in_row = self.in_row + 1 if found else 0
        return self.seen

    @property
    def seen(self):
        return self.in_row >= self.p.dot_frames

    def reset(self):
        self.in_row = 0
