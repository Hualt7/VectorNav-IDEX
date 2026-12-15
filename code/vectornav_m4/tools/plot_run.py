"""Report figure: the saved map, every path the planner made in a run, and the track the robot drove.

    python3 tools/plot_run.py vn_lab.yaml ~/m4_logs/run_20261103_101500

(the second argument is the start of the file names of one run, without _planner.csv)
"""
import csv
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from plan_map import load_map  # noqa: E402


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return
    grid, y = load_map(sys.argv[1])
    stem = os.path.expanduser(sys.argv[2])
    h, w = grid.shape
    res, ox, oy, scale = y['resolution'], y['origin'][0], y['origin'][1], 60

    def X(x):
        return (x - ox) * scale

    def Y(yy):
        return (h * res - (yy - oy)) * scale
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="DejaVu Sans" font-size="12">'
           % (w * res * scale, h * res * scale), '<rect width="100%" height="100%" fill="#eee"/>']
    for val, col in ((0, 'white'), (100, '#222')):
        for iy, ix in zip(*np.nonzero(grid == val)):
            out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s"/>'
                       % (ix * res * scale, (h - iy - 1) * res * scale, res * scale + 0.3, res * scale + 0.3, col))
    paths = sorted(glob.glob(stem + '*_path*.csv'))
    for k, f in enumerate(paths):
        pts = [(float(r['x']), float(r['y'])) for r in csv.DictReader(open(f))]
        out.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="2" stroke-dasharray="6,4"/>'
                   % (' '.join('%.1f,%.1f' % (X(a), Y(b)) for a, b in pts), '#2b6cb0' if k == 0 else '#8e44ad'))
    arb = glob.glob(stem + '*_arbiter.csv')
    if arb:
        rows = [r for r in csv.DictReader(open(arb[0])) if r['x'] != '']
        track = ' '.join('%.1f,%.1f' % (X(float(r['x'])), Y(float(r['y']))) for r in rows[::4])
        out.append('<polyline points="%s" fill="none" stroke="#2ca02c" stroke-width="3"/>' % track)
        stops = [r for r in rows if r['why'] == 'camera' and r['state'] == 'DRIVING']
        for r in stops[:1]:
            out.append('<circle cx="%.1f" cy="%.1f" r="7" fill="none" stroke="#d9534f" stroke-width="3"/>'
                       % (X(float(r['x'])), Y(float(r['y']))))
    out.append('</svg>')
    dst = stem + '_figure.svg'
    open(dst, 'w').write('\n'.join(out))
    print('%d paths, track from %s -> %s' % (len(paths), arb[0] if arb else 'no arbiter log', dst))


if __name__ == '__main__':
    main()
