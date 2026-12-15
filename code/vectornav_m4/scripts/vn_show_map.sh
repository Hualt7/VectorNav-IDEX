#!/usr/bin/env bash
# vn_show_map.sh : draw a saved map in the terminal with letters, so you can see it without RViz.
#
#   bash ~/vn_scripts/vn_show_map.sh                 the newest saved map
#   bash ~/vn_scripts/vn_show_map.sh /full/path/to/map.yaml
#
#   #  wall or block      .  free floor      (blank)  not seen, the planner treats it as a wall
#   S  START              F  FINISH (from m4_params.yaml)
# It only reads files. It never moves the robot and changes nothing.
set -u
MAPS="${VN_MAPS:-/home/ubuntu/ros2_ws/src/slam/maps}"
LOGS="${VN_LOGS:-$HOME/m4_logs}"
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
START_FILE="$LOGS/vn_start_pose.txt"                 # "x y heading_deg", only there after vn_start_here.sh
MAP="${1:-}"
if [ -z "$MAP" ]; then MAP="$(ls -t "$MAPS"/*.yaml 2>/dev/null | head -n 1)"; fi
if [ -z "$MAP" ] || [ ! -f "$MAP" ]; then echo "No saved map found in $MAPS"; exit 1; fi

# as wide as the window, so no row wraps (a plain Mac Terminal is 80 letters wide). VN_COLS sets it by hand.
COLS="${VN_COLS:-$(tput cols 2>/dev/null)}"
case "$COLS" in ''|*[!0-9]*) COLS=80 ;; esac
COLS=$((COLS - 2)); [ "$COLS" -lt 40 ] && COLS=40; [ "$COLS" -gt 160 ] && COLS=160

python3 - "$MAP" "$PARAMS" "$START_FILE" "$COLS" <<'PY'
import math, os, re, sys
yaml_path, params, start_file, cols = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
y = open(yaml_path).read()
res = float(re.search(r'resolution:\s*([-+0-9.eE]+)', y).group(1))
ox, oy = [float(v) for v in re.search(r'origin:\s*\[([^\]]+)\]', y).group(1).split(',')][:2]
img = re.search(r'image:\s*(\S+)', y).group(1)
d = open(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img), 'rb').read()
m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s', d)
w, h = int(m.group(1)), int(m.group(2))
px = d[m.end():m.end() + w * h]
rows = [px[r * w:(r + 1) * w] for r in range(h)]          # row 0 is the top of the map (largest y)
# keep only the part that was seen
seen_r = [r for r in range(h) if rows[r].count(205) < w]
if not seen_r:
    print('This map is empty: nothing was seen.'); sys.exit(1)
r0, r1 = seen_r[0], seen_r[-1]
c0 = min(next(c for c in range(w) if rows[r][c] != 205) for r in seen_r)
c1 = max(next(c for c in range(w - 1, -1, -1) if rows[r][c] != 205) for r in seen_r)
sx = max(1, math.ceil((c1 - c0 + 1) / cols))              # map cells per letter, sideways
sy = 2 * sx                                               # letters are about twice as tall as wide
marks = {}

def mark(letter, x, y):
    c, r = int((x - ox) / res), h - 1 - int((y - oy) / res)
    if c0 <= c <= c1 and r0 <= r <= r1:
        marks[((r - r0) // sy, (c - c0) // sx)] = letter
    else:
        print('LOOK  %s at x %.2f, y %.2f is outside the part of the map that was seen.' % (letter, x, y))
    return c, r

start = (0.0, 0.0)
if os.path.isfile(start_file):
    v = open(start_file).read().split()
    start = (float(v[0]), float(v[1]))
sc, sr = mark('S', *start)
g = re.search(r'^\s*goals:\s*"?\s*FINISH\s*:\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)', open(params).read(), re.M) \
    if os.path.isfile(params) else None
finish = (float(g.group(1)), float(g.group(2))) if g else None
if finish and math.hypot(finish[0] - start[0], finish[1] - start[1]) > 0.05:
    fc, fr = mark('F', *finish)
    if 0 <= fr < h and 0 <= fc < w and rows[fr][fc] != 254:
        print('LOOK  FINISH is not on free floor on this map (wall or not seen). The planner will say no path.')
else:
    print('LOOK  FINISH is not set yet (it is still the start spot).')
print('%s   one letter = %.2f m wide, %.2f m tall' % (os.path.basename(yaml_path), sx * res, sy * res))
for br in range(0, r1 - r0 + 1, sy):
    line = []
    for bc in range(0, c1 - c0 + 1, sx):
        if (br // sy, bc // sx) in marks:
            line.append(marks[(br // sy, bc // sx)]); continue
        cell = b''.join(rows[r][c0 + bc:min(c1 + 1, c0 + bc + sx)] for r in range(r0 + br, min(r1 + 1, r0 + br + sy)))
        if cell.count(0):
            line.append('#')
        elif cell.count(205) * 2 > len(cell):
            line.append(' ')
        else:
            line.append('.')
    print(''.join(line).rstrip())
print('#  wall    .  free floor    blank  not seen    S  START    F  FINISH')
PY
