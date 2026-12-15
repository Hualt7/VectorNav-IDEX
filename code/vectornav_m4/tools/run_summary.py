"""Run summary for OBS-01 and REQ-01: per goal sent, the replans, the stop reasons, the time from the goal
command to arrived, and the goal error.

    python3 tools/run_summary.py                          the newest run in ~/m4_logs
    python3 tools/run_summary.py ~/m4_logs/run_20261118_101500

Times are seconds after the goal command (the 'goal' row of the planner log).
Stops: stretches of arbiter rows in a moving state (DRIVING, BACKING_UP, APPROACH, PASSAGE) where the
arbiter did not pass the follower's command; the 'why' column names the reason (camera, lidar, low, ...).
Goal error: the robot's own pose on the map (rear axle, arbiter log) where it came to rest after ARRIVED,
against the goal of the goal row. Check it with the tape. Only reads the logs.
Low stops and low marks (LOW-03 needs 0 and 0, LOW-02 a stop and a mark): from the low sensor log, between
the goal command and the end of that goal (ARRIVED, NO_PATH, WAIT, the next goal or the end of the log).
A low stop is a stretch of rows with stop = 1. A low mark is a row with numbers in mark_x and mark_y that
differ from the row before. The low sensor log is the one of the session: it can be older than the run.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run_logs  # noqa: E402

num = run_logs.num


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def stops(arb, t0, t1):
    """[(why, start, seconds)] of the stretches in [t0, t1) where the robot was held in a moving state."""
    out, cur, last_t, step = [], None, None, 0.05
    for r in arb:
        t = num(r.get('t'))
        if t is None or t < t0 or t >= t1:
            continue
        if last_t is not None and t > last_t:
            step = t - last_t                   # one row (20 Hz), so that a single row counts too
        held = r.get('state') in run_logs.MOVING and r.get('why') not in ('follow', '', None)
        why = r.get('why') if held else None
        if cur is not None and why != cur[0]:
            out.append((cur[0], cur[1], t - cur[1]))    # the stretch ends where this row starts
            cur = None
        if why is not None and cur is None:
            cur = (why, t)
        last_t = t
    if cur is not None:
        out.append((cur[0], cur[1], last_t - cur[1] + step))
    return out


def low_events(low, t0, t1):
    """Low stops and low marks in [t0, t1), from the rows of the low sensor log (read by column name).
    Returns {'rows': n, 'stops': [(start, seconds, why)], 'marks': [(time, x, y)]}."""
    out = {'rows': 0, 'stops': [], 'marks': []}
    cur, last_t, last_mark = None, None, None
    for r in low:
        t = num(r.get('t'))
        if t is None or t < t0 or t >= t1:
            continue
        out['rows'] += 1
        up = num(r.get('stop'), 0.0) >= 0.5
        if up and cur is None:
            cur = (t, r.get('why') or '')
        elif not up and cur is not None:
            out['stops'].append((cur[0], t - cur[0], cur[1]))      # the stop ends where this row starts
            cur = None
        mark = (r.get('mark_x'), r.get('mark_y'))
        x, y = num(mark[0]), num(mark[1])
        if x is not None and y is not None and mark != last_mark:
            out['marks'].append((t, x, y))
        last_mark = mark if x is not None and y is not None else None
        last_t = t
    if cur is not None:
        out['stops'].append((cur[0], last_t - cur[0], cur[1]))      # still up at the end
    return out


def summarise(run):
    """run: dict from run_logs.find_run. Returns one dict per goal command (also used by the tests)."""
    plan = run_logs.rows(run['planner'])
    arb = run_logs.rows(run['arbiter'])
    watch = run_logs.rows(run.get('lidar_watch'))
    low_path = run_logs.low_log(run)
    low = run_logs.rows(low_path)
    goals = [r for r in plan if r.get('kind') == 'goal']
    out = []
    for k, g in enumerate(goals):
        t0 = num(g['t'], 0.0)
        t1 = num(goals[k + 1]['t'], math.inf) if k + 1 < len(goals) else math.inf
        seg = [r for r in plan if t0 <= num(r.get('t'), -1.0) < t1]
        states = [r for r in seg if r.get('kind') == 'state']
        res = {'name': g.get('a'), 'goal': (num(g.get('b')), num(g.get('c')), num(g.get('d'), 0.0)),
               'tol_deg': num(g.get('e')), 't0': t0}
        res['paths'] = sum(1 for r in seg if r.get('kind') == 'plan' and r.get('b') == 'ok')
        res['replans'] = [(r.get('d'), num(r.get('t')) - t0) for r in states
                          if r.get('b') == 'DRIVING' and r.get('c') in ('REPLANNING', 'BACKING_UP')]
        res['requests'] = [(r.get('a'), num(r.get('b')), num(r.get('t')) - t0)
                           for r in seg if r.get('kind') == 'replan_request']
        res['failed_plans'] = [(r.get('b'), num(r.get('t')) - t0) for r in seg
                               if r.get('kind') == 'plan' and r.get('b') != 'ok']
        end = next((r for r in states if r.get('c') in ('ARRIVED', 'NO_PATH', 'WAIT')), None)
        res['end'] = end.get('c') if end else (states[-1].get('c') if states else 'PLANNING')
        res['end_why'] = end.get('d') if end else ''
        res['time_s'] = num(end.get('t')) - t0 if end else None
        res['stops'] = [(w, s - t0, d) for w, s, d in stops(arb, t0, t1)]
        res['lidar_blocked'] = [(num(r.get('t')) - t0, num(r.get('nearest_m')), num(r.get('x')), num(r.get('y')))
                                for r in watch if r.get('event') == 'blocked' and t0 <= num(r.get('t'), -1.0) < t1]
        # low sensor log: from the goal command to the end of this goal. None = not counted (no log, no rows)
        res['low_log'] = os.path.basename(low_path) if low_path else None
        res['low_stops'] = res['low_marks'] = None
        if low_path and low and 'stop' in low[0]:
            ev = low_events(low, t0, num(end.get('t'), t1) if end else t1)
            if ev['rows']:
                res['low_stops'] = [(s - t0, d, w) for s, d, w in ev['stops']]
                res['low_marks'] = [(t - t0, x, y) for t, x, y in ev['marks']]
        res['error_m'] = res['heading_err_deg'] = res['rest'] = None
        if end is not None and end.get('c') == 'ARRIVED':
            ta = num(end.get('t'))
            rest = [r for r in arb if ta <= num(r.get('t'), -1.0) < t1 and num(r.get('x')) is not None]
            stay = []
            for r in rest:                  # where it came to rest: the last row while still ARRIVED
                if r.get('state') not in ('ARRIVED', 'DRIVING'):
                    break
                stay.append(r)
            r = stay[-1] if stay else (rest[0] if rest else None)
            if r is not None and res['goal'][0] is not None:
                x, y, yaw = float(r['x']), float(r['y']), num(r.get('yaw'), 0.0)
                res['rest'] = (x, y, math.degrees(yaw))
                res['error_m'] = math.hypot(x - res['goal'][0], y - res['goal'][1])
                res['heading_err_deg'] = wrap_deg(math.degrees(yaw) - res['goal'][2])
        out.append(res)
    return out


def counted(items):
    c = {}
    for it in items:
        c[it] = c.get(it, 0) + 1
    return ', '.join('%s %d' % kv for kv in sorted(c.items(), key=lambda kv: -kv[1]))


def show_low(res):
    """The new lines of v3.2: low stops and low marks of this goal, from the low sensor log."""
    if res.get('low_stops') is None:
        print('low       not counted: %s' % ('the low sensor log has no rows in this time (was the node running?)'
                                            if res.get('low_log') else 'no low sensor log for this run'))
        return
    print('low       low stops: %d, low marks: %d (low sensor log, from the goal command to the end of this goal)'
          % (len(res['low_stops']), len(res['low_marks'])))
    for t, d, why in res['low_stops'][:8]:
        print('  low stop at %6.1f s for %4.1f s: %s' % (t, d, why or 'no reason in the log'))
    for t, x, y in res['low_marks'][:8]:
        print('  low mark at %6.1f s: x %.3f, y %.3f (map)' % (t, x, y))
    more = max(0, len(res['low_stops']) - 8) + max(0, len(res['low_marks']) - 8)
    if more:
        print('  (%d more)' % more)


def show(res):
    g = res['goal']
    tol = res['tol_deg']
    head = 'any heading' if tol is None or tol >= 180.0 else 'heading %.0f deg within %.0f deg' % (g[2], tol)
    print('goal      %s at (%.2f, %.2f), %s' % (res['name'], g[0] or 0.0, g[1] or 0.0, head))
    print('paths     %d (replans: %d)' % (res['paths'], max(0, res['paths'] - 1)))
    if res['requests']:
        w, near, t = res['requests'][0]
        print('requests  %d replan requests: %s. First: %s at %.1f s, %s ahead of the rear wheels'
              % (len(res['requests']), counted(r[0] for r in res['requests']), w, t,
                 '%.2f m' % near if near is not None else 'distance not known'))
    else:
        print('requests  none')
    for why, t in res['replans']:
        print('  replan  at %6.1f s: %s' % (t, why))
    for why, t in res['failed_plans']:
        print('  no plan at %6.1f s: %s' % (t, why))
    if res['lidar_blocked']:
        t, near, x, y = res['lidar_blocked'][0]
        print('lidar     first blocked row at %.1f s: %s away, first point x %s, y %s (map)'
              % (t, '%.2f m' % near if near is not None else '?', '%.3f' % x if x is not None else '?',
                 '%.3f' % y if y is not None else '?'))
    if res['stops']:
        tot = {}
        for w, _, d in res['stops']:
            tot.setdefault(w, [0, 0.0])
            tot[w][0] += 1
            tot[w][1] += d
        print('stops     ' + ', '.join('%s %d times, %.1f s in all' % (w, n, s)
                                       for w, (n, s) in sorted(tot.items(), key=lambda kv: -kv[1][1])))
        for w, t, d in res['stops'][:12]:
            print('  stop    at %6.1f s for %4.1f s: %s' % (t, d, w))
        if len(res['stops']) > 12:
            print('  (%d more)' % (len(res['stops']) - 12))
    else:
        print('stops     none')
    show_low(res)
    if res['end'] == 'ARRIVED':
        print('arrived   %.1f s after the goal command' % res['time_s'])
    else:
        print('end       %s%s%s' % (res['end'], ' (%s)' % res['end_why'] if res['end_why'] else '',
                                    ' at %.1f s' % res['time_s'] if res['time_s'] is not None else ', not arrived'))
    if res['error_m'] is not None:
        x, y, h = res['rest']
        print('error     %.3f m from the goal, heading %+.0f deg (rest at x %.3f, y %.3f, %.0f deg; robot pose, check by tape)'
              % (res['error_m'], res['heading_err_deg'], x, y, h))
    t = '%.1f s' % res['time_s'] if res['time_s'] is not None else 'no end'
    e = '%.2f m' % res['error_m'] if res['error_m'] is not None else 'no error (not arrived)'
    print('RESULT    %s %s in %s, goal error %s, replans %d, stops %d'
          % (res['name'], res['end'], t, e, max(0, res['paths'] - 1), len(res['stops'])))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run', nargs='?', help='a log file of the run, or the start of its names (default: newest)')
    ap.add_argument('--logs', default=None, help='log folder (default ~/m4_logs or $VN_LOGS)')
    a = ap.parse_args(argv)
    run = run_logs.find_run(a.run, a.logs)
    print('run       %s (arbiter log: %s)' % (os.path.basename(run['planner']),
                                              os.path.basename(run['arbiter']) if run['arbiter'] else 'none'))
    low_path = run_logs.low_log(run)
    print('low log   %s' % (os.path.basename(low_path) if low_path else 'none (low stops and marks are not counted)'))
    res = summarise(run)
    if not res:
        print('RESULT    no goal was taken in this run')
        dropped = [r for r in run_logs.rows(run['planner']) if r.get('kind') == 'goal_dropped']
        for r in dropped:
            print('  dropped %s: %s' % (r.get('a'), r.get('b')))
    for r in res:
        print()
        show(r)
    done = [r for r in res if r.get('low_stops') is not None]
    if done:
        print()
        print('LOW       this run: low stops: %d, low marks: %d, counted for %d of %d goals (LOW-03 needs 0 and 0)'
              % (sum(len(r['low_stops']) for r in done), sum(len(r['low_marks']) for r in done), len(done), len(res)))
    return res


if __name__ == '__main__':
    main()
