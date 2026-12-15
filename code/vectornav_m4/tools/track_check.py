"""Track check for PTH-03: how close the robot drove to the planned path, and the tightest planned turns.

    python3 tools/track_check.py                         the newest run in ~/m4_logs
    python3 tools/track_check.py ~/m4_logs/run_20261118_101500
    python3 tools/track_check.py run_20261118_101500_arbiter.csv --tol 0.08

Driving rows: arbiter rows in DRIVING that passed the follower's command (why = follow) and have a pose.
Back up rows are left out. Each row is compared with the path that was being followed at that time
(path N starts at the N-th successful plan in the planner log). The pose is the rear axle on the map,
the same point the planner plans for. Only reads the logs.
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run_logs  # noqa: E402


def dist_to_path(px, py, path):
    """Distance from points (arrays) to the polyline through the path points."""
    xy = np.array([(q[0], q[1]) for q in path], dtype=float)
    pts = np.stack([np.asarray(px, float), np.asarray(py, float)], axis=1)
    if len(xy) == 1:
        return np.hypot(pts[:, 0] - xy[0, 0], pts[:, 1] - xy[0, 1])
    a, b = xy[:-1], xy[1:]
    ab = b - a
    ll = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    ap = pts[:, None, :] - a[None, :, :]
    t = np.clip((ap * ab[None, :, :]).sum(axis=2) / ll[None, :], 0.0, 1.0)
    near = a[None, :, :] + t[:, :, None] * ab[None, :, :]
    return np.sqrt(((pts[:, None, :] - near) ** 2).sum(axis=2)).min(axis=1)


def tightest(path):
    """(tightest left radius, tightest right radius) in m from the path's curvature; inf = no turn that way."""
    left = max([q[3] for q in path if q[3] > 1e-6], default=0.0)
    right = max([-q[3] for q in path if q[3] < -1e-6], default=0.0)
    return (1.0 / left if left else math.inf), (1.0 / right if right else math.inf)


def check(run, tol=0.08):
    """run: dict from run_logs.find_run. Returns a dict of numbers (also used by the tests)."""
    arb = run_logs.rows(run['arbiter'])
    plan_rows = run_logs.rows(run['planner'])
    paths = [run_logs.read_path(f) for f in run['paths']]
    starts = run_logs.path_starts(plan_rows)
    timed = len(starts) == len(paths) and len(paths) > 0
    drive = [r for r in arb if r.get('state') == 'DRIVING' and r.get('why') == 'follow'
             and run_logs.num(r.get('x')) is not None and run_logs.num(r.get('y')) is not None]
    d = np.full(len(drive), np.nan)
    if paths and drive:
        t = np.array([run_logs.num(r['t'], 0.0) for r in drive])
        x = np.array([float(r['x']) for r in drive])
        y = np.array([float(r['y']) for r in drive])
        if timed:
            which = np.searchsorted(np.array(starts), t, side='right') - 1     # path being followed at t
            for k, path in enumerate(paths):
                sel = which == k
                if sel.any():
                    d[sel] = dist_to_path(x[sel], y[sel], path)
            # rows before the first path (should not happen): the first path
            sel = which < 0
            if sel.any():
                d[sel] = dist_to_path(x[sel], y[sel], paths[0])
        else:
            d = np.min([dist_to_path(x, y, p) for p in paths], axis=0)
    turns = [tightest(p) for p in paths]
    off_path = sum(1 for r in plan_rows if r.get('kind') == 'state' and r.get('c') == 'REPLANNING'
                   and r.get('d') == 'off path')
    ok = d[~np.isnan(d)]
    return {
        'rows': len(drive), 'within': int((ok <= tol).sum()), 'share': float((ok <= tol).mean()) if len(ok) else math.nan,
        'max_m': float(ok.max()) if len(ok) else math.nan, 'mean_m': float(ok.mean()) if len(ok) else math.nan,
        'p95_m': float(np.percentile(ok, 95)) if len(ok) else math.nan, 'paths': len(paths), 'timed': timed,
        'left_r': min([a for a, _ in turns], default=math.inf), 'right_r': min([b for _, b in turns], default=math.inf),
        'turns': turns, 'off_path_replans': off_path, 'tol': tol,
    }


def show_r(r):
    return 'no turn' if math.isinf(r) else '%.2f m' % r


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run', nargs='?', help='a log file of the run, or the start of its names (default: newest)')
    ap.add_argument('--tol', type=float, default=0.08, help='distance limit in m (PTH-03: 0.08)')
    ap.add_argument('--logs', default=None, help='log folder (default ~/m4_logs or $VN_LOGS)')
    a = ap.parse_args(argv)
    run = run_logs.find_run(a.run, a.logs)
    if not run['arbiter']:
        raise SystemExit('no arbiter log for this run (planner log %s)' % run['planner'])
    if not run['paths']:
        raise SystemExit('no path file for this run (was a goal sent?)')
    c = check(run, a.tol)
    print('run       %s' % os.path.basename(run['arbiter']))
    print('paths     %d planned%s' % (c['paths'], '' if c['timed'] else
                                      ' (no planner log times: each row is compared with the nearest path)'))
    for k, (lr, rr) in enumerate(c['turns'], 1):
        print('  path %d  tightest left turn %s, tightest right turn %s' % (k, show_r(lr), show_r(rr)))
    print('turns     tightest planned: left %s, right %s' % (show_r(c['left_r']), show_r(c['right_r'])))
    if not c['rows']:
        print('RESULT    no driving rows (was it a dry run, or did the robot never drive?)')
        return c
    print('track     %d driving rows: %.1f %% within %.2f m of the planned path (%d rows)'
          % (c['rows'], 100.0 * c['share'], a.tol, c['within']))
    print('          largest %.3f m, mean %.3f m, 95 %% of rows within %.3f m' % (c['max_m'], c['mean_m'], c['p95_m']))
    print('replans   off path: %d' % c['off_path_replans'])
    print('RESULT    %.1f %% within %.2f m (PTH-03 needs 95 %%), %d off path replans (needs 0). Wall touches: see the video.'
          % (100.0 * c['share'], a.tol, c['off_path_replans']))
    return c


if __name__ == '__main__':
    main()
