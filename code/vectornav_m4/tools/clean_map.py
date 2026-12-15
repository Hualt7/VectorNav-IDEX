"""Tidy a saved map: list the occupied blobs, erase chosen ones (people who stood still), keep the rest.

    python3 tools/clean_map.py vn_lab.yaml --list            # table of blobs + vn_lab_blobs.png with numbers
    python3 tools/clean_map.py vn_lab.yaml --erase 4,9       # writes vn_lab_clean.pgm / .yaml
    python3 tools/clean_map.py vn_lab.yaml --rect 1.0,2.0,1.6,2.5 --erase 4   # also erase a box (metres, map frame)

Erased cells become free (white). Everything else is copied unchanged.
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from plan_map import load_map, read_pgm, read_yaml  # noqa: E402


def components(occ):
    """8-connected blobs of True cells -> label image, list of (label, cells, rows, cols)."""
    h, w = occ.shape
    lab = np.zeros((h, w), dtype=np.int32)
    out = []
    n = 0
    for sy, sx in zip(*np.nonzero(occ)):
        if lab[sy, sx]:
            continue
        n += 1
        stack = [(sy, sx)]
        lab[sy, sx] = n
        rows, cols = [], []
        while stack:
            y, x = stack.pop()
            rows.append(y)
            cols.append(x)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < h and 0 <= xx < w and occ[yy, xx] and not lab[yy, xx]:
                        lab[yy, xx] = n
                        stack.append((yy, xx))
        out.append((n, len(rows), np.array(rows), np.array(cols)))
    return lab, out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_yaml')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--erase', default='', help='blob numbers from --list, comma separated')
    ap.add_argument('--rect', action='append', default=[], help='x0,y0,x1,y1 in metres (map frame)')
    ap.add_argument('--min-cells', type=int, default=0, help='also erase every blob smaller than this')
    a = ap.parse_args()
    y = read_yaml(a.map_yaml)
    folder = os.path.dirname(os.path.abspath(a.map_yaml))
    img = read_pgm(os.path.join(folder, y['image']))          # image rows: top first
    grid, _ = load_map(a.map_yaml)                           # rows: bottom first
    res, ox, oy = y['resolution'], y['origin'][0], y['origin'][1]
    occ = grid == 100
    lab, blobs = components(occ)
    blobs.sort(key=lambda b: -b[1])
    print('%4s %7s %9s %9s %7s %7s' % ('blob', 'cells', 'centre_x', 'centre_y', 'wide_m', 'tall_m'))
    for n, cells, rows, cols in blobs:
        print('%4d %7d %9.2f %9.2f %7.2f %7.2f' % (
            n, cells, ox + (cols.mean() + 0.5) * res, oy + (rows.mean() + 0.5) * res,
            (cols.max() - cols.min() + 1) * res, (rows.max() - rows.min() + 1) * res))
    if a.list:
        try:
            from PIL import Image, ImageDraw
            h, w = occ.shape
            s = max(1, int(1200 / max(h, w)))
            pal = np.where(grid == 100, 0, np.where(grid == 0, 255, 160)).astype(np.uint8)[::-1]
            im = Image.fromarray(pal).convert('RGB').resize((w * s, h * s), Image.NEAREST)
            d = ImageDraw.Draw(im)
            for n, cells, rows, cols in blobs:
                cx, cy = cols.mean() * s, (h - 1 - rows.mean()) * s
                d.rectangle([cx - 6, cy - 6, cx + 6, cy + 6], outline=(220, 0, 0))
                d.text((cx + 8, cy - 6), str(n), fill=(220, 0, 0))
            out = os.path.join(folder, os.path.splitext(os.path.basename(a.map_yaml))[0] + '_blobs.png')
            im.save(out)
            print('picture:', out)
        except ImportError:
            print('(no PIL: no picture, table only)')
    kill = set(int(v) for v in a.erase.split(',') if v.strip())
    if a.min_cells:
        kill |= {n for n, cells, _, _ in blobs if cells < a.min_cells}
    mask = np.isin(lab, list(kill)) if kill else np.zeros_like(occ)
    for r in a.rect:
        x0, y0, x1, y1 = (float(v) for v in r.split(','))
        c0, c1 = sorted((int((x0 - ox) / res), int((x1 - ox) / res)))
        r0, r1 = sorted((int((y0 - oy) / res), int((y1 - oy) / res)))
        mask[max(0, r0):r1 + 1, max(0, c0):c1 + 1] |= occ[max(0, r0):r1 + 1, max(0, c0):c1 + 1]
    if not mask.any():
        return
    img2 = img.copy()
    img2[mask[::-1]] = 254            # map_saver writes free as 254
    base = os.path.splitext(os.path.basename(a.map_yaml))[0] + '_clean'
    open(os.path.join(folder, base + '.pgm'), 'wb').write(
        b'P5\n%d %d\n255\n' % (img2.shape[1], img2.shape[0]) + img2.tobytes())
    txt = open(a.map_yaml).read().replace(y['image'], base + '.pgm')
    open(os.path.join(folder, base + '.yaml'), 'w').write(txt)
    print('erased %d cells; wrote %s.pgm and %s.yaml' % (int(mask.sum()), base, base))


if __name__ == '__main__':
    main()
