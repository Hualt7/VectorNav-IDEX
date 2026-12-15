#!/usr/bin/env python3
"""Stop delay for REQ-04 (lost data): for each cut that scripts_v32/vn_cut.sh wrote down, how long the arbiter took
to hold the robot, the reason it gave, and how far the robot was told to drive in that time.

    python3 ~/ros2_ws/src/vectornav_m4/tools/cut_delay.py                        the newest run in ~/m4_logs
    python3 ~/ros2_ws/src/vectornav_m4/tools/cut_delay.py run_20261129_101500

Cuts: the lines of cuts.csv (in the log folder) whose t lies inside the run's arbiter log. Same clock.
Delay: from the cut to the first arbiter row after it where the drive command did not pass (why is not follow).
Told to drive: v_out times the step time, summed from the cut to that row. The roll after the stop command is
not in it. Pose: how far the robot's own pose moved from the last row before the cut until 2 s after the hold.
After a LiDAR cut the pose can freeze, then this number is too small: the pose age is shown next to it.
A cut while the robot was not driving (why was not follow just before it) shows no delay and says so.
The pass rule of REQ-04 (stop within 0.25 m) is measured with the tape. Only reads the logs.
"""
import argparse
import csv
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run_logs  # noqa: E402

num = run_logs.num
REST_S = 2.0            # the pose this long after the hold is taken as the rest pose
EPS = 1e-6              # t has 3 decimals


def read_cuts(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline='') as f:
        return [r for r in csv.DictReader(f) if num(r.get('t')) is not None]


def delay(arb, t_cut):
    """arb: arbiter rows as dicts. Returns None when the cut is not inside the log, else a dict of the numbers."""
    rows = [(num(r.get('t')), r) for r in arb]
    rows = [(t, r) for t, r in rows if t is not None]
    if len(rows) < 2 or not rows[0][0] <= t_cut <= rows[-1][0]:
        return None
    i0 = next(i for i, (t, _) in enumerate(rows) if t >= t_cut)       # the first row at or after the cut
    before = rows[max(0, i0 - 1)][1]
    out = {'state': before.get('state'), 'why_before': before.get('why'), 'v_before': num(before.get('v_out'), 0.0),
           'driving': before.get('why') == 'follow', 'held': False}
    j = next((k for k in range(i0, len(rows)) if rows[k][1].get('why') != 'follow'), None)
    if j is None:
        return out
    out.update(held=True, delay_s=rows[j][0] - t_cut, why=rows[j][1].get('why'), state_held=rows[j][1].get('state'))
    told, t_last, v_last = 0.0, t_cut, out['v_before']
    for k in range(i0, j + 1):
        told += abs(v_last) * (rows[k][0] - t_last)
        t_last, v_last = rows[k][0], num(rows[k][1].get('v_out'), 0.0)
    out['told_m'] = told
    rest = next((r for t, r in rows[j:] if t >= rows[j][0] + REST_S - EPS), rows[-1][1])
    a, b = (num(before.get('x')), num(before.get('y'))), (num(rest.get('x')), num(rest.get('y')))
    out['pose_m'] = math.hypot(b[0] - a[0], b[1] - a[1]) if None not in a + b else None
    out['pose_age_s'] = num(rest.get('pose_age_s'))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run', nargs='?', help='a log file of the run, or the start of its names (default: newest)')
    ap.add_argument('--logs', default=None, help='log folder (default ~/m4_logs or $VN_LOGS)')
    ap.add_argument('--cuts', default=None, help='the cut file (default: cuts.csv in the log folder)')
    a = ap.parse_args(argv)
    run = run_logs.find_run(a.run, a.logs)
    if not run['arbiter']:
        raise SystemExit('no arbiter log for this run (planner log %s)' % run['planner'])
    path = a.cuts or os.path.join(os.path.dirname(os.path.abspath(run['arbiter'])), 'cuts.csv')
    arb = run_logs.rows(run['arbiter'])
    print('run       %s' % os.path.basename(run['arbiter']))
    print('cuts      %s' % path)
    res = []
    for c in read_cuts(path):
        d = delay(arb, num(c['t']))
        if d is None:
            continue                    # a cut of another run
        d.update(source=c.get('source'), t=num(c['t']))
        res.append(d)
        print()
        print('cut       %s at %s, t = %s (%s, %s, %s)' % (c.get('source'), c.get('wall'), c.get('t'), c.get('how'),
                                                         c.get('target'), c.get('result')))
        gone = num(c.get('gone_s'))
        if gone is not None:
            print('gone      the program had ended %.2f s after the cut (the data stopped inside that time)' % gone)
        if not d['driving']:
            print('RESULT    %s: no stop delay from this cut, the robot was not driving at it (state %s, why %s). '
                  'Cut again while it drives.' % (c.get('source'), d['state'], d['why_before']))
            continue
        if not d['held']:
            print('RESULT    %s: the robot was NOT held after this cut, up to the end of the log' % c.get('source'))
            continue
        print('hold      %.2f s after the cut, reason "%s" (state %s)' % (d['delay_s'], d['why'], d['state_held']))
        print('told      to drive %.3f m in that time (speed %.2f m/s at the cut; the roll after it is not in it)'
              % (d['told_m'], d['v_before']))
        if d['pose_m'] is not None:
            print('pose      moved %.3f m from the cut to %.0f s after the hold (pose age then %s s; check by tape)'
                  % (d['pose_m'], REST_S, '%.2f' % d['pose_age_s'] if d['pose_age_s'] is not None else '?'))
        print('RESULT    %s: held %.2f s after the cut, reason "%s", told to drive %.3f m (REQ-04: 0.25 m by tape)'
              % (c.get('source'), d['delay_s'], d['why'], d['told_m']))
    if not res:
        print('RESULT    no cut of %s lies inside this run' % os.path.basename(path))
    return res


if __name__ == '__main__':
    main()
