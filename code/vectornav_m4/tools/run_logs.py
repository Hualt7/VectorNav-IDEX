"""Find and read the CSV logs of one run, for run_summary.py and track_check.py.

Every node starts its own log, run_<date>_<time>_<node>.csv, so the time in the names of one run can
differ by a second or two. A run is found by its planner log; the other logs are the ones whose time is
closest to it (within 30 s). Path files are named after the planner log: run_<date>_<time>_path<N>.csv.
"""
import csv
import glob
import math
import os
import re
import time

NAME = re.compile(r'run_(\d{8}_\d{6})_([A-Za-z_]+?)(\d*)\.csv$')
MOVING = ('DRIVING', 'BACKING_UP', 'APPROACH', 'PASSAGE')      # states in which the robot may move
NEAR_S = 30.0


def logs_dir():
    return os.path.expanduser(os.environ.get('VN_LOGS', '~/m4_logs'))


def _stamp(path):
    m = NAME.search(os.path.basename(path))
    return time.mktime(time.strptime(m.group(1), '%Y%m%d_%H%M%S')) if m else None


def find_run(arg=None, folder=None):
    """arg: any log file of the run, the start of its names (run_20261118_101500), or None for the newest run.
    Returns {'planner': path or None, 'arbiter': ..., 'lidar_watch': ..., 'camera': ..., 'low': ..., 'paths': [...]}."""
    folder = folder or logs_dir()
    if arg:
        arg = os.path.expanduser(arg)
        if os.path.isdir(arg):
            folder, arg = arg, None
    if not arg:
        plans = sorted(glob.glob(os.path.join(folder, 'run_*_planner.csv')), key=os.path.getmtime)
        if not plans:
            raise SystemExit('no run_*_planner.csv in %s' % folder)
        arg = plans[-1]
    if not os.path.dirname(arg):
        arg = os.path.join(folder, arg)         # a bare name: in the log folder
    if not arg.endswith('.csv'):
        hits = sorted(glob.glob(arg + '*.csv'))
        if not hits:
            raise SystemExit('no log starts with %s' % arg)
        arg = hits[0]
    folder = os.path.dirname(os.path.abspath(arg))
    t0 = _stamp(arg)
    if t0 is None:
        raise SystemExit('not a run log name (run_<date>_<time>_<node>.csv): %s' % arg)
    out = {'paths': []}
    for node in ('planner', 'arbiter', 'lidar_watch', 'camera', 'low'):
        best = None
        for f in glob.glob(os.path.join(folder, 'run_*_%s.csv' % node)):
            dt = abs(_stamp(f) - t0)
            if dt <= NEAR_S and (best is None or dt < best[0]):
                best = (dt, f)
        out[node] = best[1] if best else None
    if out['planner']:
        stem = out['planner'][:-len('_planner.csv')]
        found = glob.glob(stem + '_path*.csv')
        out['paths'] = sorted(found, key=lambda f: int(re.search(r'_path(\d+)\.csv$', f).group(1)))
    return out


def low_log(run):
    """The low sensor log that goes with a run: the one found next to it, else the newest one started before
    the run. The low sensor node runs for the whole session, so its log is older than the run's other logs."""
    if run.get('low'):
        return run['low']
    if not run.get('planner'):
        return None
    t0 = _stamp(run['planner'])
    older = [f for f in glob.glob(os.path.join(os.path.dirname(run['planner']), 'run_*_low.csv'))
             if _stamp(f) is not None and _stamp(f) <= t0]
    return max(older, key=_stamp) if older else None


def rows(path):
    """All rows of a CSV log as dicts (by column name, so new columns at the end change nothing)."""
    if not path or not os.path.isfile(path):
        return []
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def num(v, default=None):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


def read_path(path):
    """Path file -> list of (x, y, yaw, kappa)."""
    return [(float(r['x']), float(r['y']), float(r['yaw']), float(r['kappa'])) for r in rows(path)]


def path_starts(planner_rows):
    """Time each path became the one to follow: the k-th successful plan row is path k."""
    out = []
    for r in planner_rows:
        if r.get('kind') == 'plan' and r.get('b') == 'ok':
            out.append(num(r.get('t'), 0.0))
    return out
