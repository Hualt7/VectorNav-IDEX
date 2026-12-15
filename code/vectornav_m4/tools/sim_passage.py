"""Offline Phase 2 simulator (v3.1): a passage of two thin walls and the board with the dot, the LiDAR as rays
against those lines, the robot of sim_nav (0.137 m/s for 0.15, the steering table) with the sensor mount
in front, and our real passage maths. The tests drive the real nodes through it (test/fake_passage.py);
run as a script it drives the pure maths alone and writes sim_out/passage_*.csv and .svg.

    python3 tools/sim_passage.py                 # the four runs of the annex (PAS-01, PAS-03, PAS-04, noisy)
"""
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from vectornav_m4 import passage  # noqa: E402
from vectornav_m4.geometry import cmd_to_real_curvature  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402

REAL_SPEED = 0.137 / 0.15
MOUNT_M = 0.027         # the sensor mount ahead of the body front (17 Nov design)
DT = 0.05


class Passage:
    """Two walls width apart, length long, from the entrance centre along direction psi (map frame), and the
    board with the dot across the far end, board_m wide. All as thin line segments ((x0, y0), (x1, y1)).
    thick > 0: the walls are boxes that thick (open floor layout since 21 Nov), each drawn as its 4 sides."""

    def __init__(self, entrance=(0.0, 0.0), psi=0.0, width=0.25, length=0.60, board_m=0.80, wall_h=0.25,
                 dot_h=0.12, thick=0.0):
        self.entrance, self.psi, self.width, self.length = tuple(entrance), psi, width, length
        self.wall_h, self.dot_h = wall_h, dot_h
        c, s = math.cos(psi), math.sin(psi)
        ex, ey = entrance

        def at(u, v):
            return (ex + u * c - v * s, ey + u * s + v * c)
        self.left = (at(0.0, width / 2), at(length, width / 2))
        self.right = (at(0.0, -width / 2), at(length, -width / 2))
        self.board = (at(length, -board_m / 2), at(length, board_m / 2))
        self.surface = at(length, 0.0)          # the dot, on the board, at the passage centre
        self.segments = [self.left, self.right, self.board]
        if thick > 0.0:
            h = width / 2 + thick
            for sgn in (1, -1):
                self.segments += [(at(0.0, sgn * width / 2), at(0.0, sgn * h)),          # the box front, facing out
                                  (at(0.0, sgn * h), at(length, sgn * h))]              # its outer side

    def centre_error(self, x, y):
        """Signed distance of the map point from the passage centre line (+ = left of it, looking in)."""
        c, s = math.cos(self.psi), math.sin(self.psi)
        return -s * (x - self.entrance[0]) + c * (y - self.entrance[1])

    def along(self, x, y):
        """Distance of the map point along the passage from the entrance line."""
        c, s = math.cos(self.psi), math.sin(self.psi)
        return c * (x - self.entrance[0]) + s * (y - self.entrance[1])

    def waypoint(self, back_m=1.00, side_m=0.0, turn_deg=0.0):
        """A rear axle pose back_m before the entrance, side_m left of the centre line, turned turn_deg left."""
        c, s = math.cos(self.psi), math.sin(self.psi)
        ex, ey = self.entrance
        return [ex - back_m * c - side_m * s, ey - back_m * s + side_m * c, self.psi + math.radians(turn_deg)]


def raycast(segments, x, y, yaw, n=450, max_r=3.0, noise=0.0, rng=None):
    """Simulated MS200 scan against line segments: n beams over 360 deg, angle 0 = forward. inf = nothing."""
    a = -math.pi + 2 * math.pi / n * np.arange(n)
    dx, dy = np.cos(a + yaw), np.sin(a + yaw)
    best = np.full(n, np.inf)
    for (x0, y0), (x1, y1) in segments:
        ex, ey = x1 - x0, y1 - y0
        den = dx * ey - dy * ex
        ok = np.abs(den) > 1e-12
        t = np.where(ok, ((x0 - x) * ey - (y0 - y) * ex) / np.where(ok, den, 1.0), np.inf)
        u = np.where(ok, ((x0 - x) * dy - (y0 - y) * dx) / np.where(ok, den, 1.0), -1.0)
        hit = ok & (t > 0.0) & (u >= 0.0) & (u <= 1.0)
        best = np.where(hit & (t < best), t, best)
    best = np.where(best > max_r, np.inf, best)
    if noise > 0.0:
        rng = rng or np.random.default_rng(0)
        fin = np.isfinite(best)
        best[fin] = np.maximum(0.02, best[fin] + rng.normal(0.0, noise, fin.sum()))
    return best, -math.pi, 2 * math.pi / n


def ray_hit(segments, x, y, yaw, max_r=3.0):
    """Distance along one ray from (x, y) at yaw to the first segment, inf when none."""
    r, _, _ = raycast(segments, x, y, yaw, n=1, max_r=max_r)
    # n=1 gives the beam at -pi: cast at yaw + pi instead
    r, _, _ = raycast(segments, x, y, yaw + math.pi, n=1, max_r=max_r)
    return float(r[0])


def touches(pose, p, segments, step=0.01):
    """True when a wall point lies inside the body rectangle (with the mount in front)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    front = p.body_front_m + MOUNT_M
    for (x0, y0), (x1, y1) in segments:
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
        t = np.linspace(0.0, 1.0, n)
        px, py = x0 + t * (x1 - x0) - x, y0 + t * (y1 - y0) - y
        xr, yr = c * px + s * py, -s * px + c * py
        if np.any((xr >= -p.body_rear_m) & (xr <= front) & (np.abs(yr) <= p.body_half_width_m)):
            return True
    return False


def low_readings(pose, p, segments):
    """What the three low sensors read (m, inf = no echo): one ray straight ahead from each sensor face."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    face = p.low_x_m - p.rear_axle_x_m          # the sensor faces ahead of the rear axle
    out = []
    for side in (p.low_y_m, 0.0, -p.low_y_m):
        sx, sy = x + face * c - side * s, y + face * s + side * c
        out.append(ray_hit(segments, sx, sy, yaw, max_r=p.low_max_m))
    return out


def body_points(pose, p):
    """Body centre, bumper (with the mount) and tail in the map, for the distance from the centre line."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    bc = 0.5 * (p.body_front_m - p.body_rear_m)
    return {'centre': (x + bc * c, y + bc * s), 'bumper': (x + (p.body_front_m + MOUNT_M) * c,
                                                           y + (p.body_front_m + MOUNT_M) * s),
            'tail': (x - p.body_rear_m * c, y - p.body_rear_m * s)}


def move(pose, v_cmd, wz_cmd, p, dt=DT):
    """One step of the sim_nav robot model."""
    v = v_cmd * REAL_SPEED
    k = cmd_to_real_curvature(v_cmd, wz_cmd, p)
    pose[0] += v * math.cos(pose[2]) * dt
    pose[1] += v * math.sin(pose[2]) * dt
    pose[2] += v * k * dt
    return pose


def run(name, psg, pose, p=None, t_max=60.0, noise=0.01, out_dir=None, seed=0, entrance_goal='auto',
        amcl_sd=(0.02, 1.0)):
    """The pure maths alone: APPROACH to the entrance, then PASSAGE to pass_stop_m before the board.
    entrance_goal: the taught ENTRANCE (x, y, yaw) for the map's guess; 'auto' = taught perfectly (axle
    body_front_m before the entrance on the centre line), None = LiDAR only. amcl_sd: the AMCL error of this run
    (m, deg), drawn once as a fixed bias. Returns a dict with the result and the rows."""
    p = p or Params()
    rng = np.random.default_rng(seed)
    ctl = passage.Control(p)
    if entrance_goal == 'auto':
        entrance_goal = tuple(psg.waypoint(back_m=p.body_front_m))
    bias = (rng.normal(0.0, amcl_sd[0]), rng.normal(0.0, amcl_sd[0]), math.radians(rng.normal(0.0, amcl_sd[1])))
    sources = {}
    pose = list(pose)
    state = 'APPROACH'
    rows, t, touched, worst = [], 0.0, 0, {'centre': 0.0, 'bumper': 0.0, 'tail': 0.0}
    next_scan = 0.0
    while t < t_max:
        if t >= next_scan - 1e-9:
            next_scan += 0.1
            lx, ly = pose[0] + passage.lidar_x(p) * math.cos(pose[2]), pose[1] + passage.lidar_x(p) * math.sin(pose[2])
            r, amin, ainc = raycast(psg.segments, lx, ly, pose[2], noise=noise, rng=rng)
            if entrance_goal is not None:
                seen = (pose[0] + bias[0], pose[1] + bias[1], pose[2] + bias[2])
                ctl.set_prior(passage.map_prior(seen, entrance_goal, p), t)
            ctl.update_walls(passage.scan_to_axle(r, amin, ainc, p), t)
            lidar = passage.front_m(r, amin, ainc, p)
        v = wz = 0.0
        walls = ctl.active(t)
        if walls is not None:
            slow = state == 'PASSAGE' and walls.source == 'map'
            v, wz = ctl.command(t, walls, p.pass_speed_mps * p.pass_map_speed_frac if slow else None)
            key = (state, walls.source)
            sources[key] = sources.get(key, 0) + 1
            if state == 'APPROACH' and ctl.at_entrance(walls):
                state, v, wz = 'PASSAGE', 0.0, 0.0
                ctl.reset()
            elif state == 'PASSAGE' and lidar <= p.pass_stop_m:
                state, v, wz = 'FINISHED', 0.0, 0.0
        pts = body_points(pose, p)
        err = {k: psg.centre_error(*q) for k, q in pts.items()}
        if state == 'PASSAGE' or psg.along(*pts['bumper']) > 0.0:
            for k in worst:
                if psg.along(*pts[k]) > 0.0:
                    worst[k] = max(worst[k], abs(err[k]))
        touched += touches(pose, p, psg.segments)
        rows.append((round(t, 2), state, round(err['centre'], 4), round(err['bumper'], 4), round(err['tail'], 4),
                     round(math.degrees(pose[2] - psg.psi), 2), round(math.degrees(ctl.steer), 1), round(v, 3),
                     round(ctl.walls.width, 3) if ctl.walls else '', round(lidar, 3) if math.isfinite(lidar) else ''))
        if state == 'FINISHED':
            break
        move(pose, v, wz, p)
        t += DT
    res = {'name': name, 'state': state, 'touches': touched, 'worst': worst, 'rows': rows, 'time_s': t,
           'sources': sources,
           'end_m': lidar if math.isfinite(lidar) else None,
           'heading_err_deg': math.degrees((pose[2] - psg.psi + math.pi) % (2 * math.pi) - math.pi)}
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, 'passage_%s.csv' % name), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'state', 'centre_err_m', 'bumper_err_m', 'tail_err_m', 'heading_err_deg', 'steer_deg',
                        'v', 'width_m', 'lidar_m'])
            w.writerows(rows)
        svg(os.path.join(out_dir, 'passage_%s.svg' % name), psg, rows, p)
    return res


def svg(path, psg, rows, p):
    """A small picture: the walls, the board and the track of the body centre."""
    # not needed for the tests; kept simple
    with open(path, 'w') as f:
        f.write('<svg xmlns="http://www.w3.org/2000/svg" width="400" height="300" viewBox="-0.5 -0.4 2.0 1.2">')
        f.write('<rect x="-0.5" y="-0.4" width="2.0" height="1.2" fill="white"/>')
        for seg in psg.segments:
            (x0, y0), (x1, y1) = seg
            f.write('<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" stroke="black" stroke-width="0.01"/>'
                    % (psg.along(x0, y0), -psg.centre_error(x0, y0), psg.along(x1, y1), -psg.centre_error(x1, y1)))
        pts = ' '.join('%.3f,%.3f' % (0.0, 0.0) for _ in range(0))
        f.write('<text x="-0.45" y="-0.3" font-size="0.06">%s</text>' % os.path.basename(path))
        f.write('<polyline fill="none" stroke="red" stroke-width="0.006" points="%s"/>' % pts)
        f.write('</svg>')


RUNS = {
    'PAS01_025': dict(width=0.25, side=0.0, turn=0.0),
    'PAS03_025': dict(width=0.25, side=0.0, turn=0.0),
    'PAS04_029': dict(width=0.29, side=0.0, turn=0.0),
    'off_010_15deg': dict(width=0.25, side=0.10, turn=15.0),
}

if __name__ == '__main__':
    out = os.path.join(HERE, '..', 'sim_out')
    for name, kw in RUNS.items():
        psg = Passage(entrance=(2.0, 1.0), psi=math.radians(45.0), width=kw['width'])
        res = run(name, psg, psg.waypoint(1.00, kw['side'], kw['turn']), out_dir=out)
        print('%-14s %-9s touches %d  centre %.3f bumper %.3f tail %.3f m  end %s m  %.1f s'
              % (name, res['state'], res['touches'], res['worst']['centre'], res['worst']['bumper'],
                 res['worst']['tail'], res['end_m'], res['time_s']))
