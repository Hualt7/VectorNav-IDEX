"""Pure pursuit along the planned path, with the steering correction measured in M3.

Speed: speed_mps, or cruise_mps on a nearly straight path far from the goal. The look ahead stays
lookahead_m at both speeds: pure pursuit steers by the shape of the path, not by time, and cruise only
runs where the path is nearly straight (see the cruise tests for the numbers).
"""
import math

from vectornav_m4.geometry import curvature_to_cmd, wrap

DRIVING = 'driving'
ARRIVED = 'arrived'
OFF_PATH = 'off_path'
BACKED_UP = 'backed_up'
NO_PATH = 'no_path'


class PurePursuit:
    def __init__(self, p):
        self.p = p
        self.path = []
        self.idx = 0
        self.back_start = None
        self.v_fwd, self.v_t = None, None     # forward speed of the last step and its time, for the climb

    def set_path(self, path):
        self.path = list(path)
        self.idx = 0
        self.v_fwd = None                     # a new path starts at speed_mps

    def _closest(self, x, y):
        # only look forward a little, so the robot never jumps back along the path
        best, best_d = self.idx, float('inf')
        for i in range(self.idx, min(len(self.path), self.idx + 40)):
            d = (self.path[i][0] - x) ** 2 + (self.path[i][1] - y) ** 2
            if d < best_d:
                best, best_d = i, d
        self.idx = best
        return best, math.sqrt(best_d)

    def _target(self, x, y):
        p = self.p
        for i in range(self.idx, len(self.path)):
            if math.hypot(self.path[i][0] - x, self.path[i][1] - y) >= p.lookahead_m:
                return self.path[i][0], self.path[i][1]
        # near the end: aim at a point beyond the goal along its heading, so steering stays calm
        gx, gy, gyaw = self.path[-1][:3]
        extra = max(0.0, p.lookahead_m - math.hypot(gx - x, gy - y))
        return gx + extra * math.cos(gyaw), gy + extra * math.sin(gyaw)

    def path_kappa(self, i):
        """Largest curvature (1/m) of the next cruise_straight_m of path from index i: heading change over
        arc length, each taken over two planner moves (2 step_m), so one short planner move is no spike.
        A window may start up to cruise_straight_m ahead, so a curve that starts there is seen in full."""
        p = self.p
        win = 2.0 * p.step_m
        pts = [(0.0, self.path[i][2])]
        for j in range(i + 1, len(self.path)):
            s = pts[-1][0] + math.hypot(self.path[j][0] - self.path[j - 1][0], self.path[j][1] - self.path[j - 1][1])
            if s > p.cruise_straight_m + win + 1e-9:
                break
            pts.append((s, self.path[j][2]))
        worst, b = 0.0, 0
        for a in range(len(pts)):
            if pts[a][0] > p.cruise_straight_m + 1e-9:
                break
            while b < len(pts) - 1 and pts[b][0] - pts[a][0] < win - 0.01:     # 1 cm: chords are a hair short
                b += 1
            ds = pts[b][0] - pts[a][0]
            if ds > 1e-6:
                worst = max(worst, abs(wrap(pts[b][1] - pts[a][1])) / ds)
            if b == len(pts) - 1:
                break           # the last window reaches the end: shorter windows would only repeat it
        return worst

    def speed(self, i, dgoal, now):
        """Forward speed: cruise_mps on a nearly straight path far from the goal, else speed_mps.
        It climbs at most accel_mps2 and drops at once. No time given = no cruise."""
        p = self.p
        want = p.speed_mps
        if (p.cruise_mps > p.speed_mps and now is not None and dgoal > p.cruise_goal_m
                and self.path_kappa(i) <= p.cruise_kappa_max):
            want = p.cruise_mps
        if want > p.speed_mps:
            fresh = self.v_fwd is not None and self.v_t is not None and 0.0 <= now - self.v_t <= p.follow_timeout_s
            last = self.v_fwd if fresh else p.speed_mps
            want = min(want, max(p.speed_mps, last + p.accel_mps2 * (now - self.v_t if fresh else 0.0)))
        self.v_fwd, self.v_t = want, now
        return want

    def step(self, pose, now=None):
        """pose: rear axle (x, y, yaw). now: time in s, needed for cruise. Returns (v, wz, status, info)."""
        p = self.p
        if not self.path:
            return 0.0, 0.0, NO_PATH, {}
        x, y, yaw = pose
        i, lateral = self._closest(x, y)
        gx, gy, gyaw = self.path[-1][:3]
        dgoal = math.hypot(gx - x, gy - y)
        # passed the line through the goal, square to the path's last heading
        passed = (x - gx) * math.cos(gyaw) + (y - gy) * math.sin(gyaw) > 0.0
        if dgoal < p.goal_stop_m or (passed and i >= len(self.path) - 10):
            return 0.0, 0.0, ARRIVED, {'dgoal': dgoal, 'lateral': lateral, 'idx': i}
        if lateral > p.off_path_m:
            return 0.0, 0.0, OFF_PATH, {'dgoal': dgoal, 'lateral': lateral, 'idx': i}
        tx, ty = self._target(x, y)
        alpha = wrap(math.atan2(ty - y, tx - x) - yaw)
        kappa = 2.0 * math.sin(alpha) / p.lookahead_m
        v, wz = curvature_to_cmd(self.speed(i, dgoal, now), kappa, p)
        return v, wz, DRIVING, {'dgoal': dgoal, 'lateral': lateral, 'idx': i, 'kappa': kappa}

    def backup_step(self, pose, limit_m=None):
        """Reverse in a straight line for backup_m. Returns (v, wz, status).
        limit_m (v3.2): another distance for this reverse, after a low mark the planner ends it earlier."""
        self.v_fwd = None                     # backing up is always speed_mps, and forward starts slow again
        if self.back_start is None:
            self.back_start = pose[:2]
        done = math.hypot(pose[0] - self.back_start[0], pose[1] - self.back_start[1])
        if done >= (self.p.backup_m if limit_m is None else limit_m):
            self.back_start = None
            return 0.0, 0.0, BACKED_UP
        v, wz = curvature_to_cmd(-self.p.speed_mps, 0.0, self.p)
        return v, wz, DRIVING

    def reset_backup(self):
        self.back_start = None
