"""Depth camera guard: stop when something is too close in front, including objects under the LiDAR beam."""
import math

import numpy as np

# an image gap hold needs at least this share of valid pixels to end: an open stretch gives about 0.35 / (metres to
# the wall ahead), 0.05 at 7 m (16 Nov audit), while a frame with no depth at all (driver hiccup, covered lens) is blind
BLIND_FRAC = 0.02


def analyse(depth_m, fx, fy, cx, cy, p, half=None):
    """depth_m: (H, W) metres, 0 = no reading. Returns counts in full-resolution pixels and close points.

    Camera frame: X right, Y down, Z forward. Height above the floor h = cam_height - (drop of the point).
    half: the strip's half width, cam_half_m when not given (the passage node's narrower pass_cam_half_m in Phase 2).
    """
    if half is None:
        half = p.cam_half_m
    s = max(1, int(p.cam_stride))
    z = depth_m[::s, ::s].astype(np.float64)
    hh, ww = z.shape
    u = np.arange(ww) * s
    v = np.arange(hh) * s
    xr = (u[None, :] - cx) / fx                    # X / Z
    yd = (v[:, None] - cy) / fy                    # Y / Z
    valid = np.isfinite(z) & (z > 0.05)
    X = xr * z
    Y = yd * z
    ph = math.radians(p.cam_pitch_deg)
    fwd = z * math.cos(ph) - Y * math.sin(ph)      # ahead of the lens, level
    h = p.cam_height_m - (Y * math.cos(ph) + z * math.sin(ph))
    roi = valid & (np.abs(X) <= half) & (h >= p.cam_h_min_m) & (h <= p.cam_h_max_m)
    scale = s * s
    close = roi & (fwd < p.cam_stop_m)
    near = roi & (fwd < p.cam_release_m)
    # how much of the middle of the image has a real reading (black or glossy things give 0)
    mid = valid[:, ww // 3: 2 * ww // 3]
    mark = roi & (fwd < p.cam_mark_max_m)
    pts = np.column_stack((fwd[mark], -X[mark])) if mark.any() else np.zeros((0, 2))
    return {
        'n_close': int(close.sum()) * scale,
        'n_near': int(near.sum()) * scale,
        'valid_frac': float(mid.mean()) if mid.size else 0.0,
        'nearest_m': float(fwd[roi].min()) if roi.any() else float('inf'),
        'points': pts[::max(1, len(pts) // 50)],   # (ahead of lens, left), at most about 50
    }


class Guard:
    """Stop at once; move again only after a clear view for cam_release_s."""

    def __init__(self, p):
        self.p = p
        self.stop = False
        self.reason = None       # 'close' or 'no_image' while stopped
        self.clear_since = None

    def update(self, a, now):
        p = self.p
        if a['n_close'] >= p.cam_min_pixels:
            self.stop = True
            self.reason = 'close'
            self.clear_since = None
            return self.stop
        if self.stop:
            # after an image gap the view only has to be free: an open stretch gives few valid pixels (16 Nov audit a).
            # A frame with almost no depth is still blind, not free
            if self.reason == 'no_image':
                seen = a['valid_frac'] >= BLIND_FRAC
            else:
                seen = a['valid_frac'] >= p.cam_min_valid_frac
            clear = a['n_near'] < p.cam_min_pixels and seen
            if not clear:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = now
            elif now - self.clear_since >= p.cam_release_s:
                self.stop = False
                self.reason = None
                self.clear_since = None
        return self.stop

    def near(self, a):
        """/vn/camera_near: something in the strip closer than cam_slow_m, or no clear view (never false then)."""
        p = self.p
        return bool(self.stop or a['valid_frac'] < p.cam_min_valid_frac or a['nearest_m'] < p.cam_slow_m)

    def no_image(self, now, last_image_t, timeout_s=None):
        """Camera stopped sending: treat as blocked rather than clear."""
        if timeout_s is None:
            timeout_s = getattr(self.p, 'cam_image_timeout_s', 1.0)
        if last_image_t is None or now - last_image_t > timeout_s:
            self.stop = True
            if self.reason != 'close':
                self.reason = 'no_image'
            self.clear_since = None
        return self.stop
