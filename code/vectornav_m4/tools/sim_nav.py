"""Offline M4 simulator: a made-up lab, our real planner, follower, guards, mission and arbiter.

The robot model uses the M3 numbers: it drives 0.137 m/s when 0.15 is sent and turns
0.70 times as sharply as commanded. The LiDAR sees tall blocks only; low blocks are
seen only by the camera. With cruise_mps above speed_mps the near flags of the camera
(cam_slow_m) and the LiDAR (watch_slow_m) slow it down, as in the arbiter.

    python3 tools/sim_nav.py            # runs the four scenarios, writes sim_out/*.csv and *.svg
"""
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from vectornav_m4 import arbiter, camera, follower, gridmap, mission, watch  # noqa: E402
from vectornav_m4.geometry import cmd_to_real_curvature  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402

RES = 0.05
W, H = 160, 120          # 8.0 m x 6.0 m
START = (2.20, 2.00, math.pi)    # in the M3 U, top corridor, facing in
FINISH = (7.00, 5.00, 0.0)
REAL_SPEED = 0.137 / 0.15
DT = 0.05


def _fill(grid, x0, y0, x1, y1):
    i0, i1 = int(round(x0 / RES)), max(int(round(x1 / RES)), int(round(x0 / RES)) + 1)
    j0, j1 = int(round(y0 / RES)), max(int(round(y1 / RES)), int(round(y0 / RES)) + 1)
    grid[max(0, j0):min(H, j1), max(0, i0):min(W, i1)] = True


def _block(grid, cx, cy, sx, sy):
    _fill(grid, cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)


def make_lab():
    """Walls the robot maps: room border, the M3 U, a small room with one door, some blocks."""
    g = np.zeros((H, W), dtype=bool)
    g[0, :] = g[-1, :] = True
    g[:, 0] = g[:, -1] = True
    # M3 U: 2.0 m long, 1.75 m wide, 0.5 m corridors, open towards +x
    _fill(g, 0.50, 2.25, 2.50, 2.30)
    _fill(g, 0.50, 0.45, 2.50, 0.50)
    _fill(g, 0.45, 0.45, 0.50, 2.30)
    _fill(g, 1.00, 1.00, 2.50, 1.75)
    # room in the top right, door 0.8 m wide at y 4.6 to 5.4
    _fill(g, 5.50, 3.55, 8.00, 3.60)
    _fill(g, 5.45, 3.55, 5.50, 4.60)
    _fill(g, 5.45, 5.40, 5.50, 6.00)
    for cx, cy in ((3.6, 1.2), (4.8, 3.0), (3.2, 4.2), (6.2, 1.6), (7.2, 2.6)):
        _block(g, cx, cy, 0.30, 0.30)
    return g


def to_occupancy(g):
    return np.where(g, 100, 0).astype(np.int16).ravel().tolist()


def raycast(occ, x, y, yaw, n=450, max_r=3.0, step=0.02):
    """Simulated MS200 scan: n beams over 360 deg, angle 0 = forward."""
    a = -math.pi + 2 * math.pi / n * np.arange(n)
    r = np.arange(step, max_r, step)
    px = x + np.cos(a + yaw)[:, None] * r[None, :]
    py = y + np.sin(a + yaw)[:, None] * r[None, :]
    ix = np.clip((px / RES).astype(int), 0, W - 1)
    iy = np.clip((py / RES).astype(int), 0, H - 1)
    hit = occ[iy, ix]
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
    ranges = np.where(first >= 0, r[np.maximum(first, 0)], np.inf)
    return ranges, -math.pi, 2 * math.pi / n


def low_ranges(occ, pose, p, rects=(), rays=7, step=0.005):
    """What the three low sensors read (left, centre, right in m, inf = no echo): the nearest hit of a few rays
    across the beam of each sensor. occ: grid of everything that stands on the floor (walls, tall and low
    blocks). rects: more low boxes as exact rectangles (cx, cy, sx, sy), so a box can be thinner than a cell."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    face = p.low_x_m - p.rear_axle_x_m          # the sensor faces ahead of the rear axle
    half = math.radians(p.low_beam_deg) / 2.0
    a = yaw + np.linspace(-half, half, rays)
    r = np.arange(step, p.low_max_m + step, step)
    out = []
    for side in (p.low_y_m, 0.0, -p.low_y_m):
        sx, sy = x + face * c - side * s, y + face * s + side * c
        px = sx + np.cos(a)[:, None] * r[None, :]
        py = sy + np.sin(a)[:, None] * r[None, :]
        hit = occ[np.clip((py / RES).astype(int), 0, H - 1), np.clip((px / RES).astype(int), 0, W - 1)]
        for cx, cy, bx, by in rects:
            hit = hit | ((np.abs(px - cx) <= bx / 2.0) & (np.abs(py - cy) <= by / 2.0))
        first = hit.any(axis=0)
        out.append(float(r[first.argmax()]) if first.any() else math.inf)
    return out


def body_points(pose, p, step=0.02):
    """Outline of the robot body, for touch checks."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    xs = np.arange(-p.body_rear_m, p.body_front_m + 1e-9, step)
    ys = np.arange(-p.body_half_width_m, p.body_half_width_m + 1e-9, step)
    loc = [(a, -p.body_half_width_m) for a in xs] + [(a, p.body_half_width_m) for a in xs]
    loc += [(-p.body_rear_m, b) for b in ys] + [(p.body_front_m, b) for b in ys]
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in loc]


def camera_view(pose, rects, p):
    """Fake camera analysis from obstacle rectangles: nearest point in the strip ahead of the lens."""
    cam_x = 0.170
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = x + cam_x * c, y + cam_x * s
    nearest, pts = float('inf'), []
    for cx, cy, sx, sy in rects:
        for a in np.linspace(-sx / 2, sx / 2, 9):
            for b in np.linspace(-sy / 2, sy / 2, 9):
                dx, dy = cx + a - lx, cy + b - ly
                f, side = c * dx + s * dy, -s * dx + c * dy
                if f > 0.05 and abs(side) <= p.cam_half_m and f < 3.0:
                    nearest = min(nearest, f)
                    if f < p.cam_mark_max_m:
                        pts.append((cx + a, cy + b))
    big = 5000
    return {'n_close': big if nearest < p.cam_stop_m else 0,
            'n_near': big if nearest < p.cam_release_m else 0,
            'valid_frac': 0.8, 'nearest_m': nearest}, pts


def run(name, hidden_tall=(), hidden_low=(), p=None, t_max=300.0, out_dir=None, pose_noise=0.0, seed=0):
    p = p or Params()
    rng = np.random.default_rng(seed)
    lab = make_lab()
    truth = lab.copy()
    for r in hidden_tall:
        _block(truth, *r)
    touch = truth.copy()
    for r in hidden_low:
        _block(touch, *r)
    touch_dist = gridmap.distance_transform(touch) * RES - RES / 2
    occ_data = to_occupancy(lab)
    gm_plan = gridmap.GridMap(W, H, RES, 0.0, 0.0, occ_data, p)
    gm_watch = gridmap.GridMap(W, H, RES, 0.0, 0.0, occ_data, p)
    events = []
    ms = mission.Mission(gm_plan, p, log=lambda *a: events.append(a))
    pp = follower.PurePursuit(p)
    det = watch.BlockDetector(p)
    guard = camera.Guard(p)
    pose = list(START)
    t = 0.0
    ms.set_goal(FINISH, t)
    rows, paths = [], []
    cmd, cmd_t = None, None
    cam_stop = False
    min_clear = float('inf')
    touches = 0
    last_status = None
    rear_ok = True
    next_scan, next_cam = 0.0, 0.0
    cam_near = lidar_near = True                    # near until a sensor says otherwise
    v_last = 0.0
    while t < t_max and ms.state not in (mission.ARRIVED, mission.NO_PATH):
        est = (pose[0] + rng.normal(0, pose_noise), pose[1] + rng.normal(0, pose_noise), pose[2])
        # LiDAR, 10 Hz
        if t >= next_scan:
            next_scan += 0.1
            lx, ly = pose[0] + 0.075 * math.cos(pose[2]), pose[1] + 0.075 * math.sin(pose[2])
            ranges, amin, ainc = raycast(truth, lx, ly, pose[2])
            pts = watch.scan_to_map(ranges, amin, ainc, (est[0] + 0.075 * math.cos(est[2]),
                                                         est[1] + 0.075 * math.sin(est[2]), est[2]), p)
            rear_ok = watch.rear_clear(pts, est, p)
            lidar_near = (not (ms.state == mission.DRIVING and ms.path)
                          or watch.is_near(pts, gm_watch, ms.path, pp.idx, p))
            if ms.state == mission.DRIVING and ms.path:
                bp = watch.blocking_points(pts, gm_watch, ms.path, pp.idx, p)
                if det.update(len(bp)):
                    det.reset()
                    marks = [tuple(q) for q in bp]
                    gm_watch.add_marks(marks, t)
                    gm_plan.add_marks(marks, t)
                    near = mission.nearest_mark_ahead(gm_plan, est, p.body_half_width_m + 0.05)
                    ms.replan_request('lidar', t, near, rear_ok)
            else:
                det.reset()
                if ms.state in (mission.REPLANNING, mission.NO_PATH_RETRY, mission.BACKING_UP):
                    seen = [tuple(q) for q in watch.nearby_off_map(pts, gm_watch, est, 1.5, p)]
                    gm_watch.add_marks(seen, t)
                    gm_plan.add_marks(seen, t)
        # camera, 12.4 Hz
        if t >= next_cam:
            next_cam += 1 / 12.4
            rects = list(hidden_low) + list(hidden_tall)
            a, cpts = camera_view(pose, rects, p)
            was = cam_stop
            cam_stop = guard.update(a, t)
            cam_near = a['nearest_m'] < getattr(p, 'cam_slow_m', 0.60)
            if cpts:
                gm_plan.add_marks(cpts, t)
                gm_watch.add_marks(cpts, t)
            if cam_stop and not was:
                ms.replan_request('camera', t, a['nearest_m'], rear_ok)
        # mission and follower, 20 Hz
        if ms.tick(est, t, rear_ok):
            pp.set_path(ms.path)
            paths.append(list(ms.path))
        status = None
        if ms.state == mission.DRIVING:
            v, wz, status, info = pp.step(est, t)
            cmd, cmd_t = (v, wz), t
        elif ms.state == mission.BACKING_UP:
            v, wz, status = pp.backup_step(est)
            cmd, cmd_t = (v, wz), t
        else:
            pp.reset_backup()
        if status in (follower.ARRIVED, follower.OFF_PATH, follower.BACKED_UP) and status != last_status:
            ms.follower_status(status, t)
        last_status = status
        # the made-up LiDAR, planner and pose never go quiet here
        v, wz, why = arbiter.arbitrate(t, p, cam_stop=cam_stop, state=ms.state, cmd=cmd, cmd_t=cmd_t,
                                       rear_ok=rear_ok, watch_ok=True, state_ok=True, pose_ok=True)
        v, wz, _ = arbiter.slow_clamp(v, wz, cam_near or lidar_near, p, v_last, DT)
        v_last = v
        # robot: real speed and real (weaker) turning, as measured in M3
        v_real = v * REAL_SPEED
        k_real = cmd_to_real_curvature(v, wz, p)
        pose[0] += v_real * math.cos(pose[2]) * DT
        pose[1] += v_real * math.sin(pose[2]) * DT
        pose[2] += v_real * k_real * DT
        cl = min(touch_dist[min(H - 1, max(0, int(by / RES))), min(W - 1, max(0, int(bx / RES)))]
                 for bx, by in body_points(pose, p))
        min_clear = min(min_clear, cl)
        if cl <= 0.0:
            touches += 1
        rows.append((round(t, 2), round(pose[0], 3), round(pose[1], 3), round(pose[2], 3), ms.state,
                     round(v, 3), round(wz, 3), why, int(cam_stop), int(rear_ok)))
        t += DT
    err = math.hypot(pose[0] - FINISH[0], pose[1] - FINISH[1])
    result = {'name': name, 'state': ms.state, 'time_s': round(t, 1), 'goal_err_m': round(err, 3),
              'min_clear_m': round(float(min_clear), 3), 'touch_steps': touches, 'replans': ms.replans,
              'plans': len(paths), 'events': events}
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, name + '.csv'), 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['t', 'x', 'y', 'yaw', 'state', 'v', 'wz', 'why', 'cam_stop', 'rear_ok'])
            wr.writerows(rows)
        write_svg(os.path.join(out_dir, name + '.svg'), lab, hidden_tall, hidden_low, paths, rows, result)
    return result


def write_svg(path, lab, tall, low, paths, rows, result, scale=100):
    """Map, hidden blocks, every planned path (thin) and the driven track (thick)."""
    def X(x):
        return x * scale

    def Y(y):
        return (H * RES - y) * scale
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="DejaVu Sans" font-size="13">'
           % (W * RES * scale, H * RES * scale + 30), '<rect width="100%" height="100%" fill="white"/>']
    ys, xs = np.nonzero(lab)
    for iy, ix in zip(ys, xs):
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#333"/>'
                   % (X(ix * RES), Y((iy + 1) * RES), RES * scale, RES * scale))
    for (cx, cy, sx, sy), col in [(r, '#d9534f') for r in tall] + [(r, '#f0ad4e') for r in low]:
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s"/>'
                   % (X(cx - sx / 2), Y(cy + sy / 2), sx * scale, sy * scale, col))
    for k, pth in enumerate(paths):
        pts = ' '.join('%.1f,%.1f' % (X(q[0]), Y(q[1])) for q in pth)
        out.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="2" stroke-dasharray="6,4"/>'
                   % (pts, '#2b6cb0' if k == 0 else '#8e44ad'))
    track = ' '.join('%.1f,%.1f' % (X(r[1]), Y(r[2])) for r in rows[::4])
    out.append('<polyline points="%s" fill="none" stroke="#2ca02c" stroke-width="3"/>' % track)
    for (x, y, _), lab_ in ((START, 'START'), (FINISH, 'FINISH')):
        out.append('<circle cx="%.1f" cy="%.1f" r="6" fill="#111"/><text x="%.1f" y="%.1f">%s</text>'
                   % (X(x), Y(y), X(x) + 8, Y(y) - 8, lab_))
    out.append('<text x="10" y="%d">%s: %s, %.1f s, goal error %.2f m, closest %.2f m, replans %d</text>'
               % (H * RES * scale + 20, result['name'], result['state'], result['time_s'], result['goal_err_m'],
                  result['min_clear_m'], result['replans']))
    out.append('</svg>')
    with open(path, 'w') as f:
        f.write('\n'.join(out))


SCENARIOS = {
    'A_clear': {},
    'B_tall_block': {'hidden_tall': [(3.00, 1.40, 0.30, 0.30)]},
    'C_low_block': {'hidden_low': [(4.45, 3.85, 0.20, 0.20)]},
    'D_door_shut': {'hidden_tall': [(5.47, 5.00, 0.10, 0.80)]},
}

if __name__ == '__main__':
    out = os.path.join(os.getcwd(), 'sim_out')
    for name, kw in SCENARIOS.items():
        r = run(name, out_dir=out, **kw)
        print({k: v for k, v in r.items() if k != 'events'})
        for e in r['events']:
            print('   ', e)
