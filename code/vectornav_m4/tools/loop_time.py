#!/usr/bin/env python3
"""Loop time for REQ-03: the steps of the 20 Hz control loop, from the arbiter log of a run, with PASS or FAIL.

    python3 ~/ros2_ws/src/vectornav_m4/tools/loop_time.py                        the newest run in ~/m4_logs
    python3 ~/ros2_ws/src/vectornav_m4/tools/loop_time.py run_20261125_101500
    python3 ~/ros2_ws/src/vectornav_m4/tools/loop_time.py run_20261125_101500_arbiter.csv --all

The arbiter writes one row per loop step. Column t is the clock at the start of the step, so a step is the
time from one row to the next (0.05 s when the loop is on time).
Pass rule: 99 % of the steps within 0.10 s, and no step above 0.25 s.
Fewer than 20 steps (1 s of the loop) are not judged: no PASS, no FAIL, exit code 1.
Pauses before the mission: while TAB 3 starts, the other nodes load and the loop can stall. The robot cannot
move then (the state is WAIT), so by default only the steps from the first row whose state is not WAIT to the
end of the log are counted. The steps left out are still shown, with their largest one. --all counts every
step of the log. A log where the state never leaves WAIT is counted whole.
A step where the clock went back (the clock was set) is left out and shown. Only reads the log.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run_logs  # noqa: E402

STEP_OK_S = 0.10        # REQ-03: 99 % of the steps within this
STEP_MAX_S = 0.25       # REQ-03: no step above this
SHARE_PCT = 99.0
STEPS_MIN = 20          # 1 s of the loop: fewer steps are not a measurement
EPS = 1e-6              # t has 3 decimals: 0.100 must count as within 0.10


def arbiter_log(arg=None, folder=None):
    """The arbiter log to read: the file itself when one is given, else the one of the run (default: newest)."""
    if arg:
        path = os.path.expanduser(arg)
        if os.path.isfile(path) and path.endswith('_arbiter.csv'):
            return path
    run = run_logs.find_run(arg, folder)
    if not run['arbiter']:
        raise SystemExit('no arbiter log for this run (planner log %s)' % run['planner'])
    return run['arbiter']


def check(rows, every=False, ok_s=STEP_OK_S, max_s=STEP_MAX_S, share_pct=SHARE_PCT):
    """rows: the arbiter log as dicts. every: count the steps before the mission too."""
    pts = [(t, r.get('state') or '') for t, r in ((run_logs.num(r.get('t')), r) for r in rows) if t is not None]
    start = 0 if every else next((i for i, (_, st) in enumerate(pts) if st != 'WAIT'), None)
    out = {'rows': len(pts), 'whole': every, 'no_mission': start is None, 'start_s': None,
           'left_out': 0, 'left_out_max_s': None, 'back': 0}
    if start is None:
        start = 0                   # the state never left WAIT: count the whole log
    steps, before = [], []
    for i in range(1, len(pts)):
        d = pts[i][0] - pts[i - 1][0]
        if d < 0.0:
            out['back'] += 1        # the clock was set back: not a loop time
        elif i > start:
            steps.append((d, pts[i - 1][0]))
        else:
            before.append(d)
    if pts:
        out['start_s'] = pts[start][0] - pts[0][0]
    out['left_out'] = len(before)
    out['left_out_max_s'] = max(before) if before else None
    out['steps'] = n = len(steps)
    if not n:
        out.update(within=0, share=None, max_s=None, max_at_s=None, mean_s=None, over=0, ok=None)
        return out
    out['within'] = sum(1 for d, _ in steps if d <= ok_s + EPS)
    out['share'] = out['within'] / n
    worst = max(steps)
    out['max_s'], out['max_at_s'] = worst[0], worst[1] - pts[0][0]
    out['mean_s'] = sum(d for d, _ in steps) / n
    out['over'] = sum(1 for d, _ in steps if d > max_s + EPS)
    out['share_ok'] = out['within'] * 100.0 >= share_pct * n - 1e-9
    out['ok'] = out['share_ok'] and out['over'] == 0
    return out


def pct(share):
    """Percent with 2 decimals, cut off, so that a share just under the limit never shows as the limit."""
    return math.floor(share * 10000.0 + 1e-9) / 100.0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run', nargs='?', help='an arbiter log, any log of the run, or the start of its names '
                                           '(default: the newest run)')
    ap.add_argument('--logs', default=None, help='log folder (default ~/m4_logs or $VN_LOGS)')
    ap.add_argument('--all', action='store_true', help='count every step, the ones before the mission too')
    ap.add_argument('--within', type=float, default=STEP_OK_S, help='a step on time, in seconds (0.10)')
    ap.add_argument('--share', type=float, default=SHARE_PCT, help='percent of the steps that must be on time (99)')
    ap.add_argument('--max', type=float, default=STEP_MAX_S, help='no step may be longer, in seconds (0.25)')
    a = ap.parse_args(argv)
    path = arbiter_log(a.run, a.logs)
    c = check(run_logs.rows(path), a.all, a.within, a.max, a.share)
    print('log       %s (%d rows)' % (os.path.basename(path), c['rows']))
    if c['whole']:
        print('counted   every step of the log (--all)')
    elif c['no_mission']:
        print('counted   every step of the log: the state never left WAIT, so there is no mission in it')
    else:
        print('counted   from the first row that is not WAIT (%.1f s after the log starts) to the end of the log'
              % c['start_s'])
        if c['left_out']:
            print('left out  %d steps before that, the largest %.3f s (--all counts them too)'
                  % (c['left_out'], c['left_out_max_s']))
    if c['back']:
        print('left out  %d steps where the clock went back (the clock was set)' % c['back'])
    if not c['steps']:
        print('RESULT    no steps to check in this log')
        return c
    if c['steps'] < STEPS_MIN:
        c['ok'] = None
        print('RESULT    NOT JUDGED: only %d steps in this log (%d needed, 1 s of the loop)' % (c['steps'], STEPS_MIN))
        return c
    print('steps     %d, mean %.3f s' % (c['steps'], c['mean_s']))
    print('within    %d of %d steps within %.2f s = %.2f %% (needs %g %%)'
          % (c['within'], c['steps'], a.within, pct(c['share']), a.share))
    print('largest   %.3f s, at %.1f s after the log starts; %d steps above %.2f s (needs 0)'
          % (c['max_s'], c['max_at_s'], c['over'], a.max))
    print('RESULT    %s: %.2f %% of %d steps within %.2f s (%s, needs %g %%), largest step %.3f s (%s, limit %.2f s)'
          % ('PASS' if c['ok'] else 'FAIL', pct(c['share']), c['steps'], a.within,
             'ok' if c['share_ok'] else 'TOO FEW', a.share, c['max_s'],
             'ok' if c['over'] == 0 else 'TOO LONG', a.max))
    return c


if __name__ == '__main__':
    res = main()
    sys.exit(0 if res.get('ok') else 1)
