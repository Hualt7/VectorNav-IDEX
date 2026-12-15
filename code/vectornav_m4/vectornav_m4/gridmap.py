"""The saved map, turned into what the planner needs: distance to the nearest obstacle.

The saved map is never changed. Obstacles the robot finds on the way (marks) live in
this copy only and fade out mark_keep_s after they were last seen.
v3.2: marks from the low sensors are kept. They never fade, because the LiDAR cannot see a low box again.
"""
import math

import numpy as np

INF = 1e18


def _edt_1d(f):
    """Squared distance transform of one line (Felzenszwalb and Huttenlocher)."""
    n = len(f)
    d = [0.0] * n
    v = [0] * n
    z = [0.0] * (n + 1)
    k = 0
    z[0], z[1] = -INF, INF
    for q in range(1, n):
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * (q - v[k]))
        while s <= z[k]:
            k -= 1
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * (q - v[k]))
        k += 1
        v[k] = q
        z[k] = s
        z[k + 1] = INF
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d[q] = (q - v[k]) * (q - v[k]) + f[v[k]]
    return d


def distance_transform(occ):
    """Bool grid (True = obstacle) -> distance in cells to the nearest obstacle."""
    h, w = occ.shape
    if not occ.any():
        return np.full((h, w), float(h + w), dtype=np.float32)
    big = float(h * h + w * w)
    cols = np.where(occ, 0.0, big)
    tmp = np.empty((h, w), dtype=np.float64)
    for x in range(w):
        tmp[:, x] = _edt_1d(cols[:, x].tolist())
    out = np.empty((h, w), dtype=np.float64)
    for y in range(h):
        out[y, :] = _edt_1d(tmp[y, :].tolist())
    return np.sqrt(out).astype(np.float32)


class GridMap:
    def __init__(self, width, height, res, origin_x, origin_y, data, p):
        """data: OccupancyGrid values row by row (-1 unknown, 0 free, 100 occupied)."""
        self.w, self.h, self.res = int(width), int(height), float(res)
        self.ox, self.oy = float(origin_x), float(origin_y)
        self.p = p
        raw = np.asarray(data, dtype=np.int16).reshape(self.h, self.w)
        occ = raw >= p.occupied_thresh
        self.wall_occ = occ.copy()      # saved walls only, no unknown cells: for the start check
        if p.unknown_is_obstacle:
            occ |= raw < 0
        self.static_occ = occ
        # centre-to-centre distance minus half a cell = distance to the obstacle's edge
        self.static_dist = np.maximum(distance_transform(occ) * self.res - 0.5 * self.res, 0.0)
        self.marks = {}          # (ix, iy) -> time last seen
        self.kept = set()        # cells of low sensor marks (v3.2): they never fade
        self.dist = self.static_dist.copy()
        self._flat = self.dist.ravel().tolist()

    # cells <-> metres
    def cell(self, x, y):
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def centre(self, ix, iy):
        return self.ox + (ix + 0.5) * self.res, self.oy + (iy + 0.5) * self.res

    def inside(self, ix, iy):
        return 0 <= ix < self.w and 0 <= iy < self.h

    def dist_at(self, x, y):
        """Metres to the nearest obstacle (saved walls + marks). 0 outside the map."""
        ix = int((x - self.ox) / self.res) if x >= self.ox else -1
        iy = int((y - self.oy) / self.res) if y >= self.oy else -1
        if 0 <= ix < self.w and 0 <= iy < self.h:
            return self._flat[iy * self.w + ix]
        return 0.0

    def static_dist_at(self, x, y):
        ix, iy = self.cell(x, y)
        if self.inside(ix, iy):
            return float(self.static_dist[iy, ix])
        return 0.0

    # marks
    def add_marks(self, points, now, keep=False):
        """points: [(x, y), ...] in the map frame. Returns True if a new cell was marked.
        keep: marks of the low sensors, they stay until forget_kept() or clear_marks()."""
        new = False
        for x, y in points:
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            c = self.cell(x, y)
            if not self.inside(*c):
                continue
            if c not in self.marks:
                new = True
            self.marks[c] = now
            if keep:
                self.kept.add(c)
        if new:
            self._rebuild()
        return new

    def expire_marks(self, now, keep_s):
        old = [c for c, t in self.marks.items() if now - t > keep_s and c not in self.kept]
        for c in old:
            del self.marks[c]
        if old:
            self._rebuild()
        return len(old)

    def forget_kept(self):
        """Drop every kept (low sensor) mark. Returns how many cells that were."""
        n = len(self.kept)
        for c in self.kept:
            del self.marks[c]
        self.kept = set()
        if n:
            self._rebuild()
        return n

    def clear_marks(self):
        if self.marks:
            self.marks.clear()
            self.kept = set()
            self._rebuild()

    def _rebuild(self):
        # marks only matter out to soft_clear_m, so update a small window around each one
        d = self.static_dist.copy()
        r = int(math.ceil(self.p.soft_clear_m / self.res)) + 1
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        disk = np.maximum(np.hypot(xx, yy) * self.res - 0.5 * self.res, 0.0).astype(np.float32)
        for ix, iy in self.marks:
            x0, x1 = max(0, ix - r), min(self.w, ix + r + 1)
            y0, y1 = max(0, iy - r), min(self.h, iy + r + 1)
            sub = disk[y0 - (iy - r):y1 - (iy - r), x0 - (ix - r):x1 - (ix - r)]
            np.minimum(d[y0:y1, x0:x1], sub, out=d[y0:y1, x0:x1])
        self.dist = d
        self._flat = d.ravel().tolist()

    def occupancy_for_display(self):
        """OccupancyGrid data showing the planner's view: 100 walls and marks, 50 inflation, 0 free."""
        out = np.zeros((self.h, self.w), dtype=np.int8)
        out[self.dist < self.p.inflate_m] = 50
        out[self.dist <= 0.0] = 100
        return out.ravel().tolist()
