"""LiDAR watch: finds obstacles that are not on the saved map and sit on the path ahead."""
import math

import numpy as np


def scan_to_map(ranges, angle_min, angle_inc, laser_pose, p):
    """LaserScan -> (N, 2) points in the map frame. laser_pose = (x, y, yaw) of the laser in the map."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= p.range_min_m) & (r <= p.range_max_m)
    r, a = r[ok], a[ok] + laser_pose[2]
    return np.column_stack((laser_pose[0] + r * np.cos(a), laser_pose[1] + r * np.sin(a)))


def path_ahead(path, idx, ahead_m):
    """The next ahead_m of path from index idx, as an (M, 2) array."""
    pts = [path[idx][:2]] if path else []
    s = 0.0
    for i in range(idx + 1, len(path)):
        s += math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        if s > ahead_m:
            break
        pts.append(path[i][:2])
    return np.asarray(pts, dtype=np.float64).reshape(-1, 2)


def blocking_points(points, gm, path, idx, p, ahead_m=None):
    """Points that are not on our map copy (saved walls + marks already sent) and are
    within watch_half_m of the path ahead (watch_path_half_m, or wider when the body needs it).
    ahead_m: how much path to check, watch_ahead_m when not given."""
    if len(points) == 0 or not path:
        return np.zeros((0, 2))
    sd = np.array([gm.dist_at(x, y) for x, y in points])
    off_map = points[sd > p.watch_map_tol_m]
    if len(off_map) == 0:
        return off_map
    ahead = path_ahead(path, idx, p.watch_ahead_m if ahead_m is None else ahead_m)
    d = np.min(np.hypot(off_map[:, None, 0] - ahead[None, :, 0], off_map[:, None, 1] - ahead[None, :, 1]), axis=1)
    return off_map[d <= p.watch_half_m]


def is_near(points, gm, path, idx, p):
    """The slow flag: as many points as the stop test needs (watch_min_points, one scan is enough here),
    picked the same way, on the first watch_slow_m of path ahead (measured along the path from the rear axle)."""
    return len(blocking_points(points, gm, path, idx, p, p.watch_slow_m)) >= p.watch_min_points


def nearby_off_map(points, gm, pose, radius, p):
    """While stopped or waiting for a path: every off-map point near the robot, so marks of a
    real obstacle stay fresh and only things that went away fade out."""
    if len(points) == 0:
        return np.zeros((0, 2))
    near = points[np.hypot(points[:, 0] - pose[0], points[:, 1] - pose[1]) <= radius]
    sd = np.array([gm.static_dist_at(x, y) for x, y in near])
    return near[sd > p.watch_map_tol_m] if len(near) else near


def wall_share(points, gm, tol_m):
    """Share of scan points (map frame) within tol_m of a wall of the saved map. Unknown cells and marks do not count.
    Near 1 when the robot stands where the map says it does; low when the pose (or the map) is wrong."""
    if len(points) == 0:
        return 0.0
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    ix = np.floor((pts[:, 0] - gm.ox) / gm.res).astype(int)
    iy = np.floor((pts[:, 1] - gm.oy) / gm.res).astype(int)
    r = int(math.ceil(tol_m / gm.res))
    on = np.zeros(len(pts), dtype=bool)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            jx, jy = ix + dx, iy + dy
            inside = (jx >= 0) & (jx < gm.w) & (jy >= 0) & (jy < gm.h)
            wall = np.zeros(len(pts), dtype=bool)
            wall[inside] = gm.wall_occ[jy[inside], jx[inside]]
            # distance from the point to the edge of that cell
            ex = np.maximum(np.abs(pts[:, 0] - (gm.ox + (jx + 0.5) * gm.res)) - 0.5 * gm.res, 0.0)
            ey = np.maximum(np.abs(pts[:, 1] - (gm.oy + (jy + 0.5) * gm.res)) - 0.5 * gm.res, 0.0)
            on |= wall & (np.hypot(ex, ey) <= tol_m)
    return float(on.mean())


def rear_clear(points, axle_pose, p):
    """True if nothing is within rear_clear_m behind the body (inside its width + 5 cm)."""
    if len(points) == 0:
        return True
    c, s = math.cos(axle_pose[2]), math.sin(axle_pose[2])
    dx, dy = points[:, 0] - axle_pose[0], points[:, 1] - axle_pose[1]
    xr, yr = c * dx + s * dy, -s * dx + c * dy
    behind = (xr < -p.body_rear_m) & (xr > -(p.body_rear_m + p.rear_clear_m))
    return not np.any(behind & (np.abs(yr) < p.body_half_width_m + 0.05))


class BlockDetector:
    """Blocked = at least watch_min_points blocking points in watch_scans scans in a row."""

    def __init__(self, p):
        self.p = p
        self.count = 0

    def update(self, n_points):
        self.count = self.count + 1 if n_points >= self.p.watch_min_points else 0
        return self.count >= self.p.watch_scans

    def reset(self):
        self.count = 0
