"""Counts the dot log (DOT-01 to DOT-04): how many colour frames, how many with the dot, the longest run,
the depth, and why the rest were rejected.

    python3 ~/vn_scripts/dot_count.py                 # the newest run_*_dot.csv in ~/m4_logs
    python3 ~/vn_scripts/dot_count.py FILE.csv
"""
import csv
import glob
import os
import statistics
import sys


def count(path):
    rows = list(csv.DictReader(open(path, newline='')))
    found = [r for r in rows if r['found'] == '1']
    longest = run = 0
    for r in rows:
        run = run + 1 if r['found'] == '1' else 0
        longest = max(longest, run)
    depths = [float(r['depth_m']) for r in found if r['depth_m'] not in ('', 'nan')]
    why = {}
    for r in rows:
        if r['found'] != '1':
            why[r['why']] = why.get(r['why'], 0) + 1
    return {'frames': len(rows), 'found': len(found), 'longest_run': longest,
            'depth_median_m': statistics.median(depths) if depths else None,
            'depth_min_m': min(depths) if depths else None, 'depth_max_m': max(depths) if depths else None,
            'rejected': why, 'duration_s': (float(rows[-1]['t']) - float(rows[0]['t'])) if len(rows) > 1 else 0.0}


def main(argv):
    if len(argv) > 1:
        path = argv[1]
    else:
        files = sorted(glob.glob(os.path.expanduser('~/m4_logs/run_*_dot.csv')))
        if not files:
            print('no run_*_dot.csv in ~/m4_logs')
            return 1
        path = files[-1]
    c = count(path)
    print('file     %s' % path)
    print('frames   %d in %.1f s' % (c['frames'], c['duration_s']))
    print('dot      %d frames (%.0f%%), longest run %d in a row'
          % (c['found'], 100.0 * c['found'] / max(1, c['frames']), c['longest_run']))
    if c['depth_median_m'] is not None:
        print('depth    median %.2f m (%.2f to %.2f)' % (c['depth_median_m'], c['depth_min_m'], c['depth_max_m']))
    for why, n in sorted(c['rejected'].items(), key=lambda kv: -kv[1]):
        print('rejected %-14s %d' % (why, n))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
