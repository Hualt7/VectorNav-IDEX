"""Phase 2 maths (v3.1): the passage walls from one LiDAR scan, the centre line, the PID and the distance to
the surface with the dot. No ROS in here, so all of it runs offline. The passage node calls it at 20 Hz.

Frame: the rear axle, x ahead, y left (as in the rest of the package). The scan comes in robot angles
(0 = straight ahead, counter clockwise positive, checked on the robot 14 Nov) from the LiDAR, which sits
lidar_x(p) ahead of the axle.
The map gives a first guess of the passage (map_prior: the centre line through the taught ENTRANCE pose). The
LiDAR fit starts from that guess and must agree with it; while no LiDAR fit exists the guess itself is used.
"""
import math

import numpy as np

from vectornav_m4.geometry import steer_to_wz

BIN_M = 0.02            # the offsets of the points are counted in bins this wide
SEARCH_DEG = 40.0       # first fit: the passage may lie this far left or right of straight ahead
TRACK_DEG = 12.0        # later fits stay this close to the last good one
TRACK_OFF_M = 0.10      # ... and the centre line this close to the last one
FIRST_OFF_M = 0.30      # first fit: the centre line of the passage within this of the robot's own centre line
PRIOR_OFF_M = 0.12      # a LiDAR fit must have its centre line this close to the map's guess ...
PRIOR_DEG = 15.0        # ... and its direction this close
LIDAR_X_BASE_M = -0.0096  # lidar_frame x in base_footprint (URDF, tf2_echo 14 Nov)


def lidar_x(p):
    """LiDAR ahead of the rear axle, m. lidar_x_from_axle_m below 0 = work it out from rear_axle_x_m
    (on the robot since 9 Nov: -0.0096 - (-0.020) = 0.010 m)."""
    v = float(p.lidar_x_from_axle_m)
    return v if v >= 0.0 else LIDAR_X_BASE_M - float(p.rear_axle_x_m)


def scan_to_axle(ranges, angle_min, angle_inc, p):
    """LaserScan -> (N, 2) points in the rear axle frame. Only pass_range_min_m .. range_max_m count."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= p.pass_range_min_m) & (r <= p.range_max_m)
    r, a = r[ok], a[ok]
    return np.column_stack((lidar_x(p) + r * np.cos(a), r * np.sin(a)))


def front_m(ranges, angle_min, angle_inc, p):
    """Bumper to the thing straight ahead, from the beams within pass_front_half_deg of straight ahead (median).
    inf when no beam there has a reading."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    a = (a + math.pi) % (2.0 * math.pi) - math.pi
    ok = np.isfinite(r) & (r >= p.pass_range_min_m) & (r <= p.range_max_m) & \
        (np.abs(a) <= math.radians(p.pass_front_half_deg))
    if not ok.any():
        return float('inf')
    return float(np.median(r[ok])) - (p.body_front_m - lidar_x(p))


class Walls:
    """The two wall lines of the passage, in the axle frame.

    theta: the direction of the passage (rad, 0 = straight ahead, + = it points left).
    off_left, off_right: where each wall line crosses the normal (-sin theta, cos theta); left > right.
    x_in, x_out: along the passage direction, measured from the axle, where the walls start (the entrance line)
    and end. n_left, n_right: LiDAR points on each line. single: one wall was seen, the other sits a passage
    width away from it. source: 'lidar' (fitted on the scan) or 'map' (the guess from the taught ENTRANCE).
    """

    def __init__(self, theta, off_left, off_right, x_in, x_out, n_left, n_right, single=False, source='lidar'):
        self.theta, self.off_left, self.off_right = theta, off_left, off_right
        self.x_in, self.x_out, self.n_left, self.n_right, self.single = x_in, x_out, n_left, n_right, single
        self.source = source

    @property
    def width(self):
        return self.off_left - self.off_right

    @property
    def centre(self):
        return 0.5 * (self.off_left + self.off_right)

    def side_error(self, x, y=0.0):
        """Signed distance of the axle frame point (x, y) from the centre line: + = the point is left of it."""
        return -math.sin(self.theta) * x + math.cos(self.theta) * y - self.centre


def map_prior(pose, entrance, p, width=None):
    """The passage as the map says, in the axle frame of pose. pose: the rear axle (x, y, yaw) on the map.
    entrance: the taught ENTRANCE goal (x, y, yaw[, tol]): the axle pose with the robot's front at mark E,
    facing into the passage. The centre line runs through that point along that heading; the walls start
    body_front_m ahead of it and run pass_length_m. Returns Walls with source 'map', or None."""
    if pose is None or entrance is None:
        return None
    w = float(width if width is not None else p.pass_width_nom_m)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = entrance[0] - pose[0], entrance[1] - pose[1]
    ex, ey = c * dx + s * dy, -s * dx + c * dy
    theta = (entrance[2] - pose[2] + math.pi) % (2.0 * math.pi) - math.pi
    centre = -math.sin(theta) * ex + math.cos(theta) * ey
    x_in = math.cos(theta) * ex + math.sin(theta) * ey + p.body_front_m
    return Walls(theta, centre + 0.5 * w, centre - 0.5 * w, x_in, x_in + p.pass_length_m, 0, 0, source='map')


def agrees(w, prior):
    """The LiDAR fit w and the map's guess describe the same passage."""
    if prior is None:
        return True
    dth = (w.theta - prior.theta + math.pi) % (2.0 * math.pi) - math.pi
    return abs(dth) <= math.radians(PRIOR_DEG) and abs(w.centre - prior.centre) <= PRIOR_OFF_M


def _hist(x, y, theta, edges):
    """Smoothed count of points per offset bin at direction theta (a pile split over two bins still counts)."""
    off = -math.sin(theta) * x + math.cos(theta) * y
    h, _ = np.histogram(off, edges)
    h = h.astype(np.float64)
    hs = h.copy()
    hs[1:] += 0.5 * h[:-1]
    hs[:-1] += 0.5 * h[1:]
    return hs


def _best_pair(x, y, angles, edges, k_min, k_max, prev):
    """Two piles a passage width apart with the most points: (theta, off_right, off_left) or None."""
    mids = edges[:-1] + 0.5 * BIN_M
    best = None
    for th in angles:
        hs = _hist(x, y, th, edges)
        for k in range(k_min, k_max + 1):
            a, b = hs[:-k], hs[k:]
            # both walls must be there: the smaller pile counts, the larger only a little (a long lab wall with a few
            # stray points beside it must not win over two short passage walls with 3 or 4 points each)
            s = np.minimum(a, b) + 0.1 * (a + b)
            s = np.where(np.minimum(a, b) >= PILE_MIN, s, -np.inf)
            c = 0.5 * (mids[:-k] + mids[k:])
            s = s - 0.5 * np.abs(c) / 0.10          # of two pairs alike, the one nearer the robot's centre line
            if prev is not None:
                s = np.where(np.abs(c - prev.centre) <= TRACK_OFF_M, s, -np.inf)
                s = s - 0.5 * np.abs((k * BIN_M) - prev.width) / 0.05
            else:
                s = np.where(np.abs(c) <= FIRST_OFF_M, s, -np.inf)    # the first fit: the passage is about ahead
            i = int(np.argmax(s))
            if np.isfinite(s[i]) and (best is None or s[i] > best[0]):
                best = (float(s[i]), th, float(mids[i]), float(mids[i + k]))
    return None if best is None else best[1:]


def _best_single(x, y, angles, edges, prev):
    """One pile with the most points: (theta, offset, side) or None. side: +1 = it is the left wall, -1 = the right,
    0 = not known (no prev)."""
    mids = edges[:-1] + 0.5 * BIN_M
    best = None
    for th in angles:
        hs = _hist(x, y, th, edges)
        s = np.where(hs >= PILE_MIN, hs, -np.inf)
        if prev is None:
            s = np.where(np.abs(mids) <= FIRST_OFF_M + 0.5 * p_width_max, s, -np.inf)
        else:
            dl, dr = np.abs(mids - prev.off_left), np.abs(mids - prev.off_right)
            s = np.where(np.minimum(dl, dr) <= TRACK_OFF_M, s, -np.inf)
        i = int(np.argmax(s))
        if np.isfinite(s[i]) and (best is None or s[i] > best[0]):
            side = 0 if prev is None else (1 if abs(mids[i] - prev.off_left) <= abs(mids[i] - prev.off_right) else -1)
            best = (float(s[i]), th, float(mids[i]), side)
    return None if best is None else best[1:]


p_width_max = 0.40      # set from the settings on each call (for _best_single's first fit window)
PILE_MIN = 2.5          # a pile counts from about 3 points (2 real points and a neighbour)
MIN_LEN_M = 0.15        # a wall run must be at least this long
MIN_OVERLAP_M = 0.15    # the runs of the two walls must share this much of the passage
GAP_M = 0.25            # far away the points along a wall are about 0.11 m apart (1 m, grazing view)


def _run(u):
    """(start, end) of the biggest run of sorted values with no gap over GAP_M."""
    best, i0 = (u[0], u[0], 1), 0
    for i in range(1, len(u) + 1):
        if i == len(u) or u[i] - u[i - 1] > GAP_M:
            if i - i0 > best[2]:
                best = (u[i0], u[i - 1], i - i0)
            i0 = i
    return best[0], best[1]


def _refine(x, y, theta, offs, p):
    """Least squares on the points of the wall(s) at the given offsets: one direction, the offsets again.
    Returns (theta, offsets, masks)."""
    offs = list(offs)
    masks = []
    for _ in range(2):
        n = (-math.sin(theta), math.cos(theta))
        off = n[0] * x + n[1] * y
        masks = [np.abs(off - o) <= p.pass_fit_tol_m for o in offs]
        parts = [np.column_stack((x[m] - x[m].mean(), y[m] - y[m].mean())) for m in masks if m.sum() >= 2]
        if not parts:
            return theta, offs, masks
        _, _, vt = np.linalg.svd(np.vstack(parts), full_matrices=False)
        dx, dy = vt[0]
        if dx < 0:
            dx, dy = -dx, -dy
        theta = math.atan2(dy, dx)
        n = (-math.sin(theta), math.cos(theta))
        off = n[0] * x + n[1] * y
        offs = [float(off[m].mean()) if m.sum() >= 2 else o for o, m in zip(offs, masks)]
    return theta, offs, masks


def find_walls(pts, p, prev=None):
    """The passage walls in one scan. pts: (N, 2) axle frame. prev: the last good Walls, or None.

    Search over the direction: the points are projected on the normal of each trial direction, a wall is a pile
    of points at one offset, the passage is the pair of piles a passage width apart (pass_width_min_m to
    pass_width_max_m) with the most points. Then one least squares fit on the points of both walls gives the
    direction and the two offsets. With prev the search stays near it.
    Far away one wall is often edge on (the robot nearly in line with it) and gives no points: then the other
    wall alone is fitted, and the missing one is put a passage width from it (the last width, or
    pass_width_nom_m) on the side towards the robot's own centre line, which is where an edge on wall is.
    The first fit must start ahead of the axle; later fits track the last one. Returns Walls or None.
    """
    global p_width_max
    if pts is None or len(pts) == 0:
        return None
    x, y = pts[:, 0], pts[:, 1]
    keep = (x > -0.10) & (x < p.pass_look_m) & (np.abs(y) < p.pass_side_m)
    x, y = x[keep], y[keep]
    if len(x) < p.pass_min_points:
        return None
    p_width_max = p.pass_width_max_m
    if prev is None:
        angles = np.radians(np.arange(-SEARCH_DEG, SEARCH_DEG + 0.5, 1.0))
    else:
        angles = prev.theta + np.radians(np.arange(-TRACK_DEG, TRACK_DEG + 0.5, 1.0))
    edges = np.arange(-p.pass_side_m, p.pass_side_m + BIN_M, BIN_M)
    k_min = max(1, int(round(p.pass_width_min_m / BIN_M)))
    k_max = max(k_min, int(round(p.pass_width_max_m / BIN_M)))
    pair = _best_pair(x, y, angles, edges, k_min, k_max, prev)
    if pair is not None:
        theta, offs, (il, ir) = _refine(x, y, pair[0], (pair[2], pair[1]), p)
        w = _walls_from(x, y, theta, offs[0], offs[1], il, ir, p, prev)
        if w is not None:
            return w
    if prev is None:
        return None     # one wall alone is too easy to mistake for a room wall: only while tracking a known passage
    single = _best_single(x, y, angles, edges, prev)
    if single is None:
        return None
    theta, (off,), (m,) = _refine(x, y, single[0], (single[1],), p)
    if m.sum() < p.pass_min_points:
        return None
    width = prev.width if prev is not None else p.pass_width_nom_m
    side = single[2] or (1 if off >= 0.0 else -1)        # no prev: an edge on wall lies towards our centre line
    if side > 0:
        off_l, off_r, il, ir = off, off - width, m, np.zeros_like(m)
    else:
        off_l, off_r, il, ir = off + width, off, np.zeros_like(m), m
    return _walls_from(x, y, theta, off_l, off_r, il, ir, p, prev, single=True)


def _walls_from(x, y, theta, off_l, off_r, il, ir, p, prev, single=False):
    """Checks and builds the Walls: points per wall, the width, the runs along the passage."""
    nl, nr = int(il.sum()), int(ir.sum())
    if not single and (nl < p.pass_min_points or nr < p.pass_min_points):
        return None
    width = off_l - off_r
    if not p.pass_width_min_m - BIN_M <= width <= p.pass_width_max_m + BIN_M:
        return None
    u = math.cos(theta) * x + math.sin(theta) * y
    runs = [_run(np.sort(u[m])) for m in (il, ir) if m.sum() >= 2]
    if not runs:
        return None
    x_in, x_out = max(r[0] for r in runs), max(r[1] for r in runs)
    if len(runs) == 2 and min(r[1] for r in runs) - x_in < MIN_OVERLAP_M:
        return None     # the two "walls" do not share a stretch of the passage (one is the board or a stray line)
    if x_out - x_in < MIN_LEN_M:
        return None
    if prev is None and x_in < 0.10:
        return None     # the first fit: the walls start ahead of the axle (a thing beside the robot is no passage)
    return Walls(theta, off_l, off_r, x_in, x_out, nl, nr, single)


class PID:
    """PID with D on the measurement, low passed, and a clamped I (the M3 wall follower's)."""

    def __init__(self, kp, ki, kd, i_limit, d_tau):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit, self.d_tau = i_limit, d_tau
        self.reset()

    def reset(self):
        self.i = 0.0
        self.prev_meas = None
        self.d_meas = 0.0
        self.p_term = self.i_term = self.d_term = 0.0

    def update(self, target, meas, dt, out_limit):
        e = target - meas
        if self.prev_meas is not None and dt > 1e-3:
            raw = (meas - self.prev_meas) / dt
            a = dt / (self.d_tau + dt)
            self.d_meas += a * (raw - self.d_meas)
        self.prev_meas = meas
        self.p_term = self.kp * e
        self.d_term = -self.kd * self.d_meas
        i_new = max(-self.i_limit, min(self.i_limit, self.i + e * dt))
        out = self.p_term + self.ki * i_new + self.d_term
        if abs(out) < out_limit or self.ki == 0.0:
            self.i = i_new                  # only integrate while not saturated
        self.i_term = self.ki * self.i
        out = self.p_term + self.i_term + self.d_term
        return max(-out_limit, min(out_limit, out)), e


class Control:
    """Steers along the centre line in APPROACH and PASSAGE. reset() when one of them starts.

    Two sources: the LiDAR fit (walls) and the map's guess (prior, set by the node from the AMCL pose and the
    taught ENTRANCE). The LiDAR fit is used when it is fresh; the guess fills in while there is none."""

    def __init__(self, p):
        self.p = p
        self.pid = PID(p.pass_kp, p.pass_ki, p.pass_kd, p.pass_i_limit_m_s, p.pass_d_tau_s)
        self.walls, self.walls_t = None, None
        self.prior, self.prior_t = None, None
        self.last_t = None
        self.error = 0.0            # the last error, m (+ = the ahead point is left of the centre line)
        self.steer = 0.0            # the last steering angle, rad (+ = left)

    def reset(self):
        self.pid.reset()
        self.last_t = None

    @property
    def x_ahead(self):
        # the error point: pass_ahead_m ahead of the body centre
        return 0.5 * (self.p.body_front_m - self.p.body_rear_m) + self.p.pass_ahead_m

    def set_prior(self, prior, now):
        """The map's guess of the passage for this moment (None = no pose or no ENTRANCE)."""
        if prior is not None and self.walls is not None and self.walls.n_left + self.walls.n_right > 0:
            prior.off_left = prior.centre + 0.5 * self.walls.width     # keep the measured width
            prior.off_right = prior.off_left - self.walls.width
        self.prior, self.prior_t = prior, (now if prior is not None else None)

    def prior_fresh(self, now):
        return self.prior is not None and self.prior_t is not None and 0.0 <= now - self.prior_t <= self.p.pass_lost_s

    def forget(self):
        """Drop the walls and the guess (a new approach starts: fits from Phase 1 driving do not count)."""
        self.walls, self.walls_t, self.prior, self.prior_t = None, None, None, None
        self.reset()

    def update_walls(self, pts, now):
        """A new scan. Keeps the last good fit; returns the new one or None. With a fresh map guess the search
        starts from it (when there is no fresh fit) and a fit that disagrees with it is thrown away, the kept
        one too."""
        prior = self.prior if self.prior_fresh(now) else None
        if self.walls is not None and not agrees(self.walls, prior):
            self.walls, self.walls_t = None, None
        prev = self.walls if self.fresh(now) else prior
        w = find_walls(pts, self.p, prev)
        if w is not None and not agrees(w, prior):
            w = None
        if w is not None:
            self.walls, self.walls_t = w, now
        return w

    def fresh(self, now):
        return self.walls is not None and self.walls_t is not None and 0.0 <= now - self.walls_t <= self.p.pass_lost_s

    def active(self, now):
        """The Walls to steer by now: the fresh LiDAR fit, else the fresh map guess, else None."""
        if self.fresh(now):
            return self.walls
        if self.prior_fresh(now):
            return self.prior
        return None

    def command(self, now, walls=None, speed=None):
        """(v, wz) for the arbiter from walls (default: active(now)), at speed (default pass_speed_mps)."""
        p = self.p
        walls = walls if walls is not None else self.active(now)
        self.error = walls.side_error(self.x_ahead)
        dt = now - self.last_t if self.last_t is not None else 0.0
        self.last_t = now
        self.steer, _ = self.pid.update(0.0, self.error, dt, math.radians(p.pass_steer_max_deg))
        v = p.pass_speed_mps if speed is None else speed
        return v, steer_to_wz(v, self.steer + math.radians(p.steer_trim_deg), p.wheelbase_cmd_m)

    def at_entrance(self, walls=None):
        """The body front is at or past the line where the walls start."""
        walls = walls if walls is not None else self.walls
        if walls is None or (walls.single and walls.source == 'lidar'):
            return False    # one wall seen: where the passage starts is not known well enough
        return walls.x_in <= self.p.body_front_m + 0.02


def surface(lidar_m=None, low_m=None, cam_m=None):
    """Bumper to the surface: the smallest of the readings that exist (inf and None do not count).
    Returns (metres, source) or (inf, '')."""
    best, src = float('inf'), ''
    for name, v in (('low', low_m), ('lidar', lidar_m), ('camera', cam_m)):
        if v is not None and math.isfinite(v) and v < best:
            best, src = float(v), name
    return best, src
