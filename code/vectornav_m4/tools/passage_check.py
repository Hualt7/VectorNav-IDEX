"""Reads the passage log (PAS-01, PAS-03, PAS-04): per state the rows, the last and the largest distance from
the centre line at the body centre and at the bumper, the width the node measured, and how the run ended.

    python3 ~/vn_scripts/passage_check.py                 # the newest run_*_passage.csv in ~/m4_logs
    python3 ~/vn_scripts/passage_check.py FILE.csv
"""
import csv
import glob
import os
import statistics
import sys


def check(path):
    rows = list(csv.DictReader(open(path, newline='')))
    out = {'states': {}, 'end': None}
    for st in ('APPROACH', 'PASSAGE'):
        rs = [r for r in rows if r['state'] == st and r['d_centre_m'] != '']
        if not rs:
            continue
        dc = [abs(float(r['d_centre_m'])) for r in rs]
        db = [abs(float(r['d_bumper_m'])) for r in rs]
        ws = [float(r['width_m']) for r in rs if r['width_m'] != '']
        out['states'][st] = {'rows': len(rs), 'last_centre_m': dc[-1], 'max_centre_m': max(dc),
                             'last_bumper_m': db[-1], 'max_bumper_m': max(db),
                             'width_median_m': statistics.median(ws) if ws else None,
                             'seconds': float(rs[-1]['t']) - float(rs[0]['t'])}
    ends = [r for r in rows if r['why'].startswith(('target reached', 'at the entrance', 'walls lost'))]
    if ends:
        r = ends[-1]
        out['end'] = {'why': r['why'], 'surface_m': r['surface_m'], 'source': r['source'], 't': r['t']}
    return out


def main(argv):
    if len(argv) > 1:
        path = argv[1]
    else:
        files = sorted(glob.glob(os.path.expanduser('~/m4_logs/run_*_passage.csv')))
        if not files:
            print('no run_*_passage.csv in ~/m4_logs')
            return 1
        path = files[-1]
    c = check(path)
    print('file     %s' % path)
    for st, d in c['states'].items():
        print('%-9s %d rows, %.1f s: centre line error last %.3f m, largest %.3f m; at the bumper last %.3f m, '
              'largest %.3f m%s' % (st, d['rows'], d['seconds'], d['last_centre_m'], d['max_centre_m'],
                                    d['last_bumper_m'], d['max_bumper_m'],
                                    '; width %.3f m' % d['width_median_m'] if d['width_median_m'] is not None else ''))
    if c['end']:
        print('end      %s (surface %s m by %s, t %s)' % (c['end']['why'], c['end']['surface_m'] or '?',
                                                        c['end']['source'] or '?', c['end']['t']))
    else:
        print('end      no "target reached", "at the entrance" or "walls lost" row')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
