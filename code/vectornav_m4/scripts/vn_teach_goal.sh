#!/usr/bin/env bash
# vn_teach_goal.sh : make the spot where the robot is parked now a named goal, with its heading.
#
#   bash ~/vn_scripts/vn_teach_goal.sh ENTRANCE        the robot must arrive within 10 deg of this heading
#   bash ~/vn_scripts/vn_teach_goal.sh G1 15           within 15 deg
#   bash ~/vn_scripts/vn_teach_goal.sh G2 180          any heading (like a goal set from tape numbers)
#
# Park the robot ON the goal, facing the way it should arrive, and keep it still.
# Mapping (TAB 1) or the map tab (TAB 2) must be running. The pose is read the same way as vn_pose.sh.
# The goal is the spot under the rear wheel centres (like FINISH), with the heading of the robot now.
# It writes NAME:x,y,heading_deg,tol_deg into the goals line of m4_params.yaml. Other goals are kept,
# an old goal with the same name is replaced in its place. The file is copied first (.bak_<date>).
# A goal taught while mapping belongs to that map: save the map before mapping stops.
# TAB 3 reads the goals when it starts. It only reads the pose and writes the file. It never moves the robot.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"
CHECK="${VN_CHECK:-$HOME/vn_check.py}"
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
NUM='^[-+]?[0-9]+([.][0-9]+)?$'
NAME_OK='^[A-Z][A-Z0-9_]*$'
NAME="$(printf '%s' "${1:-}" | tr '[:lower:]' '[:upper:]')"
TOL="${2:-10}"

if ! [[ "$NAME" =~ $NAME_OK ]] || [ $# -gt 2 ]; then
  echo "NOT STORED. Give one goal name (letters, numbers and _, starting with a letter), then maybe the tolerance."
  echo "Example:  bash ~/vn_scripts/vn_teach_goal.sh ENTRANCE 10"; exit 1
fi
if [ "$NAME" = "STOP" ] || [ "$NAME" = "RVIZ" ]; then
  echo "NOT STORED. $NAME is a word the planner uses for itself. Pick another name."; exit 1
fi
if ! [[ "$TOL" =~ $NUM ]] || ! awk -v t="$TOL" 'BEGIN { exit !(t > 0 && t <= 180) }'; then
  echo "NOT STORED. The heading tolerance is in degrees, more than 0 and at most 180 (180 = any heading). I got: $TOL"
  exit 1
fi
TOL="$(awk -v t="$TOL" 'BEGIN { printf "%g", t }')"
if [ ! -f "$PARAMS" ]; then echo "NOT STORED. Settings file not found: $PARAMS"; exit 1; fi
if ! grep -q -E '^[[:space:]]*ros__parameters:' "$PARAMS"; then
  echo "NOT STORED. $PARAMS has no ros__parameters line. Is it the settings file?"; exit 1
fi
if [ ! -f "$CHECK" ]; then
  echo "NOT STORED. The helper file $CHECK is missing (run sheet step 1.6)."; exit 2
fi

# the pose, the same way as vn_pose.sh
OUT="$(python3 "$CHECK" pose 2>&1)"
LINE="$(printf '%s\n' "$OUT" | grep -m1 '^Robot on the map:')"
NOW="$(printf '%s\n' "$LINE" | sed -E 's/.*x ([-+0-9.]+) m, y ([-+0-9.]+) m, heading ([-+0-9.]+) deg.*/\1 \2 \3/')"
THREE='^[-+0-9.]+ [-+0-9.]+ [-+0-9.]+$'
if [ -z "$LINE" ] || ! [[ "$NOW" =~ $THREE ]]; then
  echo "NOT STORED. No pose: mapping (TAB 1) or the map tab (TAB 2) is not running, or it is not ready yet."
  printf '%s\n' "$OUT" | tail -n 2 | sed 's/^/    /'
  exit 2
fi
# rear wheels sit this far from the robot's centre point (a minus number), from the settings file
REAR="$(sed -n -E 's/^[[:space:]]*rear_axle_x_m:[[:space:]]*([-+0-9.eE]+).*/\1/p' "$PARAMS" | head -n 1)"
REAR="${REAR:--0.085}"
GOAL="$(echo "$NOW $REAR" | awk '{
  pi = atan2(0, -1); h = $3 * pi / 180
  printf "%.3f,%.3f,%.1f\n", $1 + $4 * cos(h), $2 + $4 * sin(h), $3
}')"
ENTRY="$NAME:$GOAL,$TOL"

BAK="$PARAMS.bak_$(date +%Y%m%d_%H%M%S)"
[ -e "$BAK" ] && BAK="$BAK.$$"
cp -p "$PARAMS" "$BAK" || { echo "NOT STORED. Could not make the copy $BAK"; exit 1; }
[ -f "$PARAMS.orig" ] || cp -p "$PARAMS" "$PARAMS.orig"

# the goals line: replace NAME where it is, or add it (a new FINISH goes first, the helpers look for it there)
RES="$(python3 - "$PARAMS" "$NAME" "$ENTRY" <<'PY'
import re, sys
path, name, entry = sys.argv[1:4]
lines = open(path).read().split('\n')
goal_re = re.compile(r'^(\s*)goals:\s*(.*)$')
at = next((i for i, ln in enumerate(lines) if goal_re.match(ln)), None)
old, comment = '', ''
if at is None:
    top = next(i for i, ln in enumerate(lines) if re.match(r'^\s*ros__parameters:', ln))
    nxt = next((ln for ln in lines[top + 1:] if ln.strip()), '')
    indent = re.match(r'^(\s*)', nxt).group(1) or '    '
else:
    m = goal_re.match(lines[at])
    indent, rest = m.group(1), m.group(2)
    if rest[:1] in '"\'' and rest[:1] and rest[1:].find(rest[0]) >= 0:
        end = rest[1:].find(rest[0]) + 1
        old, comment = rest[1:end], rest[end + 1:]
    else:
        old, comment = (rest.split(' #', 1) + [''])[:2]
        comment = (' #' + comment) if comment else ''
parts = [g.strip() for g in old.split(';') if g.strip()]
names = [g.split(':', 1)[0].strip().upper() for g in parts]
was = parts[names.index(name)] if name in names else ''
if was:
    parts[names.index(name)] = entry
elif name == 'FINISH':
    parts.insert(0, entry)
else:
    parts.append(entry)
new = '%sgoals: "%s"%s' % (indent, '; '.join(parts), comment.rstrip())
if at is None:
    lines.insert(top + 1, new)
else:
    lines[at] = new
open(path, 'w').write('\n'.join(lines))
print('was\t' + (was or 'new name'))
print('goals\t' + new.strip())
PY
)" || { echo "NOT STORED. The goals line could not be written. The copy is $BAK"; exit 1; }

mkdir -p "$LOGS"
echo "$(date '+%Y-%m-%d %H:%M:%S') goal taught: $ENTRY (pose $NOW)" >>"$LOGS/vn_drill_log.txt"
echo "$LINE"
echo "stored  $ENTRY   (rear wheel centre x m, y m, heading deg, tolerance deg)"
printf '%s\n' "$RES" | sed -e 's/^was\t/was     /' -e 's/^goals\t/now     /'
echo "backup  $BAK"
if ps -eo args= 2>/dev/null | grep -q -E '[s]lam_toolbox|ros2 launch slam slam[.]launch'; then
  echo "NOTE    mapping runs: save the map before you stop mapping (bash ~/vn_scripts/vn_save_map.sh),"
  echo "        so that this goal and the saved map match."
fi
echo "TAB 3 reads the goals when it starts: start TAB 3 (again) after teaching. Then send it with:"
echo "        bash ~/vn_run/vn_go.sh $NAME"
