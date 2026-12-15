"""REQ-02 trial sheet: the 15 trials of Milestone 1 on one page, and one folder with the logs of every trial.

    python3 ~/ros2_ws/src/vectornav_m4/tools/trial_sheet.py                     show the sheet
    python3 ~/ros2_ws/src/vectornav_m4/tools/trial_sheet.py 3                   the newest run is trial 3
    python3 ~/ros2_ws/src/vectornav_m4/tools/trial_sheet.py 3 run_20261122_101500   a given run is trial 3

Trials 1 to 5 are clear route runs (LOC-02), 6 to 10 newly blocked routes (OBS-01), 11 to 15 past mapped
obstacles (Phase 1 of REQ-01). Run it after Ctrl+C in TAB 3, so the logs are complete.
The folder is ~/shared/REQ-02_trials (~/REQ-02_trials without ~/shared, or $VN_TRIALS). For each trial it
holds T<nn>_<set>_<run>/ with the run's logs and settings files (run_*_params.json), and it fills date, run,
end, time from the goal command, goal error (robot pose, check it with the tape) and settings in
trial_sheet.csv. Pass or fail, contacts, reason and mount are written by hand
(pass: 0.20 m, 180 s, 0 contacts, no help).
A trial that already has a run is never written over: every result is kept, failures too.
It only reads the logs and writes in that folder. It never moves the robot.
"""
import argparse
import csv
import glob
import os
import shutil
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run_logs  # noqa: E402
import run_summary  # noqa: E402

SETS = ['LOC-02'] * 5 + ['OBS-01'] * 5 + ['REQ-01'] * 5
HEAD = ['trial', 'set', 'date', 'run', 'end', 'time_s', 'goal_error_m', 'pass', 'contacts', 'reason', 'mount',
        'settings']
LIMIT_M, LIMIT_S = 0.20, 180.0      # Milestone 1: goal region and time


def folder():
    if os.environ.get('VN_TRIALS'):
        return os.path.expanduser(os.environ['VN_TRIALS'])
    shared = os.path.expanduser('~/shared')
    return os.path.join(shared if os.path.isdir(shared) else os.path.expanduser('~'), 'REQ-02_trials')


def load(path):
    if not os.path.isfile(path):
        return [dict(zip(HEAD, [str(i + 1), s] + [''] * (len(HEAD) - 2))) for i, s in enumerate(SETS)]
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def save(path, rows):
    tmp = path + '.tmp'
    with open(tmp, 'w', newline='') as f:
        w = csv.DictWriter(f, HEAD)
        w.writeheader()
        w.writerows(rows)
    os.replace(tmp, path)


def run_files(run):
    """Every file of the run: the node logs with their settings files, the path files, and the low sensor log
    of the session (the low node runs for the whole session, so its log can be older than the run)."""
    logs = [run[k] for k in ('planner', 'arbiter', 'lidar_watch', 'camera', 'low') if run.get(k)]
    if not run.get('low') and run.get('planner'):
        t0 = run_logs._stamp(run['planner'])
        older = [f for f in glob.glob(os.path.join(os.path.dirname(run['planner']), 'run_*_low.csv'))
                 if run_logs._stamp(f) is not None and run_logs._stamp(f) <= t0]
        if older:
            logs.append(max(older, key=run_logs._stamp))
    out = []
    for f in logs:
        out.append(f)
        j = f[:-len('.csv')] + '_params.json'
        if os.path.isfile(j):
            out.append(j)
    return out + list(run.get('paths') or [])


def show(rows):
    widths = {h: max(len(h), *(len(r.get(h, '')) for r in rows)) for h in HEAD}
    print('  '.join(h.ljust(widths[h]) for h in HEAD))
    for r in rows:
        print('  '.join(r.get(h, '').ljust(widths[h]) for h in HEAD))
    done = [r for r in rows if r.get('run')]
    passed = [r for r in done if r.get('pass', '').strip().lower() == 'pass']
    print('trials with a run: %d of %d, written pass: %d (REQ-02 needs 13 of 15)' % (len(done), len(rows), len(passed)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('trial', nargs='?', type=int, help='trial number 1 to 15 (none: only show the sheet)')
    ap.add_argument('run', nargs='?', help='a log file of the run, or the start of its names (default: newest)')
    ap.add_argument('--logs', default=None, help='log folder (default ~/m4_logs or $VN_LOGS)')
    a = ap.parse_args(argv)
    base = folder()
    sheet = os.path.join(base, 'trial_sheet.csv')
    rows = load(sheet)
    if a.trial is None:
        show(rows)
        return 0
    if not 1 <= a.trial <= len(rows):
        print('NOTHING DONE. The trial number must be 1 to %d. I got: %d' % (len(rows), a.trial))
        return 1
    row = rows[a.trial - 1]
    if row.get('run'):
        print('NOTHING DONE. Trial %d already has run %s. Every result is kept, failures too: '
              'give the next free trial number.' % (a.trial, row['run']))
        return 1
    run = run_logs.find_run(a.run, a.logs)
    stem = os.path.basename(run['planner'])[:-len('_planner.csv')]
    used = [r['trial'] for r in rows if r.get('run') == stem]
    if used:
        print('NOTHING DONE. Run %s is already trial %s.' % (stem, used[0]))
        return 1
    res = run_summary.summarise(run)
    dest = os.path.join(base, 'T%02d_%s_%s' % (a.trial, row['set'], stem))
    os.makedirs(dest, exist_ok=True)
    files = run_files(run)
    for f in files:
        shutil.copy2(f, dest)
    settings = next((os.path.basename(f) for f in files if f.endswith('_planner_params.json')), '')
    g = res[0] if res else None
    row.update(date=time.strftime('%Y-%m-%d', time.localtime(run_logs._stamp(run['planner']))), run=stem,
               end=g['end'] if g else 'no goal taken',
               time_s='%.1f' % g['time_s'] if g and g['time_s'] is not None else '',
               goal_error_m='%.3f' % g['error_m'] if g and g['error_m'] is not None else '',
               settings=settings and os.path.join(os.path.basename(dest), settings))
    save(sheet, rows)
    print('trial   %d (%s): run %s, %d files into %s' % (a.trial, row['set'], stem, len(files), dest))
    if g is None:
        print('LOOK    no goal was taken in this run')
    elif len(res) > 1:
        print('LOOK    %d goals in this run: the sheet has the first (%s)' % (len(res), g['name']))
    if g is not None:
        inside = g['end'] == 'ARRIVED' and g['time_s'] is not None and g['time_s'] <= LIMIT_S \
            and g['error_m'] is not None and g['error_m'] <= LIMIT_M
        print('result  %s, %s s, goal error %s m: %s' % (row['end'], row['time_s'] or '?', row['goal_error_m'] or '?',
                                                       'inside 0.20 m and 180 s by the robot pose' if inside
                                                       else 'NOT inside 0.20 m and 180 s by the robot pose'))
    print('By hand in %s: pass or fail (after the tape and the contacts), contacts, reason, mount.' % sheet)
    show(rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
