#!/usr/bin/env bash
# vn_finish_tape.sh : set FINISH from two tape measure numbers, without driving there.
#
#   bash ~/vn_scripts/vn_finish_tape.sh AHEAD LEFT
#   bash ~/vn_scripts/vn_finish_tape.sh 3.20 -0.80     3.20 m ahead of START, 0.80 m to the RIGHT
#   bash ~/vn_scripts/vn_finish_tape.sh clear          forget the old FINISH (back to "not set": 0, 0)
#
# Measure from the START mark (the middle between the two rear wheel tapes) to the FINISH mark.
#   AHEAD = metres along the way the robot faces on START.
#   LEFT  = metres to the robot's left. Write a minus for the right.
# FINISH is the spot where the rear wheel centres stop.
# It writes FINISH into the goals line of m4_params.yaml (the old file is kept once as .orig).
# Other goals in that line (taught with vn_teach_goal.sh) are kept. FINISH stays the first goal.
# A goal from tape numbers has heading 0 and no tolerance of its own, so any heading counts as arrived.
# The new FINISH is used the next time TAB 3 starts. It never moves the robot. Safe to run again.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
START_FILE="$LOGS/vn_start_pose.txt"
NUM='^[-+]?[0-9]+([.][0-9]+)?$'
mkdir -p "$LOGS"

write_goal() {   # $1 = "x,y"  : put it in the goals line, keep the first file once as .orig
  [ -f "$PARAMS.orig" ] || cp "$PARAMS" "$PARAMS.orig"
  OLD="$(grep -m1 -E '^[[:space:]]*goals:' "$PARAMS")"
  if [ -n "$OLD" ]; then
    # FINISH is replaced where it is (or put first), every other goal stays
    python3 - "$PARAMS" "FINISH:$1,0" <<'PY'
import re, sys
path, entry = sys.argv[1:3]
lines = open(path).read().split('\n')
at = next(i for i, ln in enumerate(lines) if re.match(r'^\s*goals:', ln))
m = re.match(r'^(\s*)goals:\s*(.*)$', lines[at])
rest = m.group(2)
if rest[:1] in ('"', "'") and rest[0] in rest[1:]:
    end = rest[1:].find(rest[0]) + 1
    old, comment = rest[1:end], rest[end + 1:].rstrip()
else:
    old, comment = rest.split(' #', 1)[0], ''
parts = [g.strip() for g in old.split(';') if g.strip() and g.split(':', 1)[0].strip().upper() != 'FINISH']
here = [g.split(':', 1)[0].strip().upper() for g in old.split(';') if g.strip()]
pos = here.index('FINISH') if 'FINISH' in here else 0
parts.insert(min(pos, len(parts)), entry)
lines[at] = '%sgoals: "%s"%s' % (m.group(1), '; '.join(parts), comment)
open(path, 'w').write('\n'.join(lines))
PY
  else
    printf '    goals: "FINISH:%s,0"\n' "$1" >>"$PARAMS"
  fi
  NEW="$(grep -m1 -E '^[[:space:]]*goals:' "$PARAMS")"
  echo "saved  $(echo "$NEW" | sed 's/^ *//')   (was: $(echo "${OLD:-not in the file}" | sed 's/^ *//'))"
}

if [ "${1:-}" = "clear" ]; then
  if [ ! -f "$PARAMS" ]; then echo "NOT SET. Settings file not found: $PARAMS"; exit 1; fi
  write_goal "0.0,0.0"
  echo "FINISH is not set now. With no FINISH the robot plans a path of 0.00 m and does not move."
  exit 0
fi
if [ $# -ne 2 ] || ! [[ "$1" =~ $NUM ]] || ! [[ "$2" =~ $NUM ]]; then
  echo "Give two numbers in metres: AHEAD LEFT. Example:  bash ~/vn_scripts/vn_finish_tape.sh 3.20 -0.80"
  exit 1
fi
if [ ! -f "$PARAMS" ]; then echo "NOT SET. Settings file not found: $PARAMS"; exit 1; fi
if [ -s "$START_FILE" ]; then START="$(head -n 1 "$START_FILE")"; else START="0 0 0"; fi
# rear wheels sit this far from the robot's centre point (a minus number), from the settings file
REAR="$(sed -n -E 's/^[[:space:]]*rear_axle_x_m:[[:space:]]*([-+0-9.eE]+).*/\1/p' "$PARAMS" | head -n 1)"
REAR="${REAR:--0.085}"

GOAL="$(echo "$1 $2 $START $REAR" | awk '{
  if (sqrt($1 * $1 + $2 * $2) < 0.30) { print "NEAR"; exit }
  if ($1 > 30 || $1 < -30 || $2 > 30 || $2 < -30) { print "FAR"; exit }
  pi = atan2(0, -1); c = cos($5 * pi / 180); s = sin($5 * pi / 180)
  a = $6 + $1                                  # ahead of the centre point = rear wheel offset + tape
  printf "%.2f,%.2f\n", $3 + a * c - $2 * s, $4 + a * s + $2 * c
}')"
case "$GOAL" in
  NEAR) echo "NOT SET. That is less than 0.30 m from START. FINISH was not changed."; exit 1 ;;
  FAR)  echo "NOT SET. More than 30 m? Give the numbers in metres. FINISH was not changed."; exit 1 ;;
esac
echo "START used: x, y, heading = $START"
write_goal "$GOAL"
echo "$(date '+%Y-%m-%d %H:%M:%S') FINISH by tape $1 $2 -> $GOAL" >>"$LOGS/vn_drill_log.txt"
echo "FINISH is used the next time TAB 3 starts."
