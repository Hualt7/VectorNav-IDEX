"""Test T8 on a laptop: plan on the real saved map with Hybrid A* and plain A*, compare, draw.

    python3 tools/plan_map.py vn_lab.yaml --start 1.2,0.4,180 --goal 5.0,3.1,0 [--goal ...]

Prints a table (time, length, sharpest turn, closest approach) and writes plan_<map>.svg.
Also prints the map details report Section 2 asks for (resolution, origin, size).
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from vectornav_m4 import astar  # noqa: E402
from vectornav_m4.geometry import wrap  # noqa: E402
from vectornav_m4.gridmap import GridMap  # noqa: E402
from vectornav_m4.hybrid_astar import HybridAStar  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402


def read_yaml(path):
    """The few keys map_saver writes, without needing PyYAML."""
    out = {}
    for line in open(path):
        if ':' in line and not line.strip().startswith('#'):
            k, v = line.split(':', 1)
            out[k.strip()] = v.strip()
    out['origin'] = [float(q) for q in out['origin'].strip('[]').split(',')]
    for k in ('resolution', 'occupied_thresh', 'free_thresh'):
        out[k] = float(out.get(k, {'occupied_thresh': 0.65, 'free_thresh': 0.25}.get(k, 0.05)))
    out['negate'] = int(out.get('negate', 0))
    return out


def read_pgm(path):
    data = open(path, 'rb').read()
    fields, i = [], 0
    while len(fields) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        fields.append(data[i:j])
        i = j
    magic, w, h, maxval = fields[0], int(fields[1]), int(fields[2]), int(fields[3])
    if magic != b'P5' or maxval > 255:
        raise ValueError('only 8-bit binary PGM maps are handled')
    img = np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)
    return img


def load_map(yaml_path):
    """Same rules as nav2 map_server (trinary): -> OccupancyGrid-style values, row 0 at the bottom."""
    y = read_yaml(yaml_path)
    img = read_pgm(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), y['image']))
    p = img.astype(np.float64) / 255.0
    occ = p if y['negate'] else 1.0 - p
    grid = np.full(img.shape, -1, dtype=np.int16)
    grid[occ > y['occupied_thresh']] = 100
    grid[occ < y['free_thresh']] = 0
    grid[img == 205] = -1    # map_saver writes unknown cells as 205
    grid = grid[::-1]   # image row 0 is the top of the map
    return grid, y


def stats(res, gm, planner):
    if not res.ok:
        return {'ok': res.reason, 'time_s': res.time_s}
    kmax = 0.0
    for a, b in zip(res.path, res.path[1:]):
        ds = math.hypot(b[0] - a[0], b[1] - a[1])
        if ds > 1e-6:
            kmax = max(kmax, abs(wrap(b[2] - a[2])) / ds)
    clear = min(planner.clearance(*q[:3]) for q in res.path[6:]) if len(res.path) > 6 else float('nan')
    return {'ok': 'ok', 'time_s': res.time_s, 'length_m': res.length_m,
            'tightest_r_m': (1.0 / kmax) if kmax > 1e-6 else float('inf'), 'closest_m': clear}


def svg(path, grid, y, results, scale=60):
    h, w = grid.shape
    res, ox, oy = y['resolution'], y['origin'][0], y['origin'][1]

    def X(x):
        return (x - ox) * scale

    def Y(yy):
        return (h * res - (yy - oy)) * scale
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="DejaVu Sans" font-size="12">'
           % (w * res * scale, h * res * scale), '<rect width="100%" height="100%" fill="#eee"/>']
    for iy, ix in zip(*np.nonzero(grid == 0)):
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="white"/>'
                   % (ix * res * scale, (h - iy - 1) * res * scale, res * scale + 0.3, res * scale + 0.3))
    for iy, ix in zip(*np.nonzero(grid == 100)):
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#222"/>'
                   % (ix * res * scale, (h - iy - 1) * res * scale, res * scale, res * scale))
    for (name, r), col in zip(results, ['#2b6cb0', '#d9534f'] * 10):
        if r.ok:
            pts = ' '.join('%.1f,%.1f' % (X(q[0]), Y(q[1])) for q in r.path)
            out.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="2"/>' % (pts, col))
    out.append('</svg>')
    open(path, 'w').write('\n'.join(out))


def fix_argv(argv):
    # "--start -0.085,0,0" would be taken for an option: join it as "--start=-0.085,0,0" (same for --goal)
    out, i = [], 0
    while i < len(argv):
        if argv[i] in ('--start', '--goal') and i + 1 < len(argv):
            out.append('%s=%s' % (argv[i], argv[i + 1]))
            i += 2
        else:
            out.append(argv[i])
            i += 1
    return out


def parse(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument('map_yaml')
    ap.add_argument('--start', required=True, help='x,y,heading_deg of the rear axle')
    ap.add_argument('--goal', action='append', required=True)
    return ap.parse_args(fix_argv(argv))


def main(argv=None):
    a = parse(sys.argv[1:] if argv is None else argv)
    grid, y = load_map(a.map_yaml)
    h, w = grid.shape
    print('map: %d x %d cells at %.3f m = %.2f m x %.2f m, origin (%.2f, %.2f)'
          % (w, h, y['resolution'], w * y['resolution'], h * y['resolution'], y['origin'][0], y['origin'][1]))
    print('cells: %d free, %d occupied, %d unknown' % ((grid == 0).sum(), (grid == 100).sum(), (grid < 0).sum()))
    p = Params()
    gm = GridMap(w, h, y['resolution'], y['origin'][0], y['origin'][1], grid.ravel(), p)
    sx, sy, sh = (float(v) for v in a.start.split(','))
    start = (sx, sy, math.radians(sh))
    planner = HybridAStar(gm, p)
    results = []
    print('%-22s %-10s %7s %8s %10s %9s' % ('goal', 'planner', 'time s', 'length', 'tightest R', 'closest'))
    for g in a.goal:
        gx, gy, gh = (float(v) for v in g.split(','))
        goal = (gx, gy, math.radians(gh))
        for name, res in (('Hybrid A*', planner.plan(start, goal)), ('A*', astar.plan(gm, start, goal, p))):
            s = stats(res, gm, planner)
            results.append((name, res))
            if s['ok'] != 'ok':
                print('%-22s %-10s %7.2f %s' % (g, name, s['time_s'], s['ok']))
            else:
                print('%-22s %-10s %7.2f %7.2fm %9.2fm %8.2fm' % (g, name, s['time_s'], s['length_m'],
                                                                 s['tightest_r_m'], s['closest_m']))
    out = os.path.join(os.path.dirname(os.path.abspath(a.map_yaml)),
                       'plan_' + os.path.splitext(os.path.basename(a.map_yaml))[0] + '.svg')
    svg(out, grid, y, results)
    print('drawing:', out)


if __name__ == '__main__':
    main()
