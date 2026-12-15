#!/usr/bin/env python3
"""System load for REQ-03: mean CPU and largest memory from a file of scripts_v32/vn_syslog.sh, with PASS or FAIL.

    python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py                  the newest syslog_*.csv, every line
    python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py --run            only the time of the newest run in ~/m4_logs
    python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py --run run_20261125_101500
    python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py FILE.csv --from 10:15:30 --to 10:18:00

The file is looked for in ~/shared (robot tab), then ~/vn_shared (Jetson), or in $VN_SYSLOG_DIR.
--run takes the first and the last time of the run's arbiter log (column t, the same clock as the file's t).
--from and --to take a clock time of the Jetson (HH:MM or HH:MM:SS, as in the file's time column) or a t number.
Pass rule: mean CPU 80 % or less, and memory never above 5.9 GB. 1 GB is 1024 x 1024 kB here, as free -h counts.
No PASS and no FAIL (exit code 1) when there is too little to judge: fewer than 2 lines, or with --run when
the lines cover less than 90 % of the run (the logger was started late or stopped early).
Only reads files.
"""
import argparse
import csv
import glob
import math
import os
import re
import sys

CPU_MAX_PCT = 80.0      # REQ-03: mean CPU, all cores
MEM_MAX_GB = 5.9        # REQ-03: memory in use
LINES_MIN = 2           # one line alone is not a measurement
COVER_MIN = 0.90        # --run: the lines must cover this share of the run
EPS = 1e-9
CLOCK = re.compile(r'^(\d{1,2}):(\d{2})(?::(\d{2}))?$')


def folders():
    if os.environ.get('VN_SYSLOG_DIR'):
        return [os.path.expanduser(os.environ['VN_SYSLOG_DIR'])]
    return [os.path.expanduser('~/shared'), os.path.expanduser('~/vn_shared')]


def newest():
    for d in folders():
        files = sorted(glob.glob(os.path.join(d, 'syslog_*.csv')), key=os.path.getmtime)
        if files:
            return files[-1]
    raise SystemExit('no syslog_*.csv in %s. Start scripts_v32/vn_syslog.sh on the Jetson first.' % ' or '.join(folders()))


def num(v):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x and abs(x) != float('inf') else None


def read(path):
    """Lines of the file as dicts with t, clock (seconds of the day), cpu and mem. Read by column name."""
    out = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            t = num(r.get('t'))
            if t is None:
                continue
            m = re.search(r'(\d{1,2}):(\d{2}):(\d{2})', r.get('time') or '')
            clock = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) if m else None
            out.append({'t': t, 'time': r.get('time') or '', 'clock': clock,
                        'cpu': num(r.get('cpu_pct')), 'mem': num(r.get('mem_used_gb'))})
    return out


def limit(text):
    """'10:15:30' -> ('clock', seconds of the day), '1795600000.5' -> ('t', number), None -> None."""
    if text is None:
        return None
    m = CLOCK.match(text.strip())
    if m:
        return ('clock', int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3) or 0))
    x = num(text)
    if x is None:
        raise SystemExit('not a time: %s. Give HH:MM, HH:MM:SS or a t number.' % text)
    return ('t', x)


def inside(row, lo, hi):
    for lim, sign in ((lo, 1), (hi, -1)):
        if lim is None:
            continue
        v = row[lim[0]]
        if v is None or sign * (v - lim[1]) < 0:
            return False
    return True


def summarise(rows, lo=None, hi=None, cpu_max=CPU_MAX_PCT, mem_max=MEM_MAX_GB):
    """rows from read(). lo, hi from limit(). Returns the numbers and ok (None when there is nothing to judge)."""
    sel = [r for r in rows if inside(r, lo, hi)]
    cpu = [r['cpu'] for r in sel if r['cpu'] is not None]
    mem = [r['mem'] for r in sel if r['mem'] is not None]
    gaps = [b['t'] - a['t'] for a, b in zip(sel, sel[1:])]
    out = {'lines': len(sel), 'of': len(rows), 'first': sel[0] if sel else None, 'last': sel[-1] if sel else None,
           'cpu_mean': sum(cpu) / len(cpu) if cpu else None, 'cpu_max': max(cpu) if cpu else None,
           'mem_max': max(mem) if mem else None, 'mem_mean': sum(mem) / len(mem) if mem else None,
           'gap_max': max(gaps) if gaps else None, 'ok': None}
    if cpu and mem:
        out['cpu_ok'] = out['cpu_mean'] <= cpu_max + EPS
        out['mem_ok'] = out['mem_max'] <= mem_max + EPS
        out['ok'] = out['cpu_ok'] and out['mem_ok']
    return out


def shown(value, limit_value, decimals):
    """The number as it is printed. Above the limit it is rounded up, so a FAIL line never shows the limit itself."""
    k = 10 ** decimals
    if value > limit_value + EPS:
        return math.ceil(value * k - 1e-6) / k
    return round(value, decimals)


def coverage(sel, lo, hi):
    """--run: (seconds of the run, seconds of it that the lines cover). A line stands for the time since the
    line before it, so up to one line period is missing at each end and is not held against the logger."""
    run_s = hi[1] - lo[1]
    gaps = sorted(b['t'] - a['t'] for a, b in zip(sel, sel[1:]))
    period = gaps[len(gaps) // 2] if gaps else 1.0
    return run_s, min(run_s, sel[-1]['t'] - sel[0]['t'] + 2.0 * period)


def run_window(arg, logs):
    """First and last time of the run's arbiter log, as limits for summarise."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    try:
        import run_logs
    except ImportError:
        raise SystemExit('--run needs run_logs.py next to this file (the package tools folder). '
                         'Use --from and --to instead.')
    run = run_logs.find_run(arg or None, logs)
    if not run['arbiter']:
        raise SystemExit('no arbiter log for this run (planner log %s)' % run['planner'])
    ts = [t for t in (run_logs.num(r.get('t')) for r in run_logs.rows(run['arbiter'])) if t is not None]
    if not ts:
        raise SystemExit('no rows in %s' % run['arbiter'])
    return ('t', min(ts)), ('t', max(ts)), os.path.basename(run['arbiter'])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('file', nargs='?', help='a syslog_*.csv (default: the newest)')
    ap.add_argument('--run', nargs='?', const='', default=None,
                    help='only the time of this run (a log file or the start of its names; no name: the newest run)')
    ap.add_argument('--logs', default=None, help='log folder for --run (default ~/m4_logs or $VN_LOGS)')
    ap.add_argument('--from', dest='start', default=None, help='start: HH:MM[:SS] of the Jetson clock, or a t number')
    ap.add_argument('--to', dest='end', default=None, help='end: HH:MM[:SS] of the Jetson clock, or a t number')
    ap.add_argument('--cpu-max', type=float, default=CPU_MAX_PCT, help='limit for the mean CPU in percent (80)')
    ap.add_argument('--mem-max', type=float, default=MEM_MAX_GB, help='limit for the memory in GB (5.9)')
    a = ap.parse_args(argv)
    path = os.path.expanduser(a.file) if a.file else newest()
    if not os.path.isfile(path):
        raise SystemExit('not found: %s' % path)
    rows = read(path)
    lo, hi, what = limit(a.start), limit(a.end), ''
    if a.run is not None:
        if lo or hi:
            raise SystemExit('give --run or --from and --to, not both')
        lo, hi, what = run_window(a.run, a.logs)
    s = summarise(rows, lo, hi, a.cpu_max, a.mem_max)
    print('file      %s (%d lines)' % (os.path.basename(path), len(rows)))
    if not s['lines']:
        print('RESULT    no line of this file in that time%s. Was the logger running during the run?'
              % (' (run %s)' % what if what else ''))
        return s
    span = s['last']['t'] - s['first']['t']
    print('time      %d lines, %s to %s (%.0f s)%s' % (s['lines'], s['first']['time'], s['last']['time'], span,
                                                    ', the time of %s' % what if what else
                                                    ', the time given' if lo or hi else ', the whole file'))
    too_little = ''
    if what:
        run_s, covered = coverage([r for r in rows if inside(r, lo, hi)], lo, hi)
        share = 100.0 * covered / run_s if run_s > 0 else 100.0
        print('run       %.0f s long, the lines cover %.0f s of it (%.0f %%)' % (run_s, covered, math.floor(share)))
        s['run_s'], s['covered_s'] = run_s, covered
        if run_s > 0 and covered < COVER_MIN * run_s - EPS:
            too_little = 'the lines cover only %.0f %% of the run (%.0f %% needed)' % (math.floor(share),
                                                                                    100 * COVER_MIN)
            print('LOOK      %s. Start vn_syslog.sh before the goal is sent, stop it after the run.' % too_little)
    if s['gap_max'] is not None and s['gap_max'] > 2.0:
        print('LOOK      the largest gap between two lines is %.1f s: the logger itself was held up' % s['gap_max'])
    if s['ok'] is None:
        print('RESULT    no CPU or no memory numbers in these lines')
        return s
    if s['lines'] < LINES_MIN:
        too_little = too_little or 'only %d line (%d needed)' % (s['lines'], LINES_MIN)
    cpu_mean, mem_max = shown(s['cpu_mean'], a.cpu_max, 2), shown(s['mem_max'], a.mem_max, 3)
    print('cpu       mean %.2f %%, largest %.1f %% (all cores; the mean may be %.0f %% at most)'
          % (cpu_mean, s['cpu_max'], a.cpu_max))
    print('memory    largest %.3f GB, mean %.3f GB (it may be %.1f GB at most; 1 GB = 1024 x 1024 kB)'
          % (mem_max, s['mem_mean'], a.mem_max))
    if too_little:
        # the numbers above are shown, but they are not a result for REQ-03
        s['ok'] = None
        print('RESULT    NOT JUDGED: %s' % too_little)
        return s
    print('RESULT    %s: mean CPU %.2f %% (%s, limit %.0f %%), memory %.3f GB at most (%s, limit %.1f GB)'
          % ('PASS' if s['ok'] else 'FAIL', cpu_mean, 'ok' if s['cpu_ok'] else 'TOO HIGH', a.cpu_max,
             mem_max, 'ok' if s['mem_ok'] else 'TOO HIGH', a.mem_max))
    return s


if __name__ == '__main__':
    res = main()
    sys.exit(0 if res.get('ok') else 1)
