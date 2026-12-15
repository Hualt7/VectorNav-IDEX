#!/usr/bin/env bash
# vn_start_here.sh : tell the helpers that START is the spot where the robot stands right now.
# Only needed when START is NOT the spot where mapping began.
#
#   bash ~/vn_scripts/vn_start_here.sh          keep this spot as START
#   bash ~/vn_scripts/vn_start_here.sh clear    forget it: START is again where mapping began (0, 0, 0)
#
# Used by: vn_pose.sh (the AT START line), vn_finish_tape.sh (tape numbers are measured from START),
#          vn_show_map.sh (the S). vn_localize.sh only shows it: the file names no map, so type it there.
# The robot must stand on START with the wheels straight, and mapping (TAB 1) or the map tab
# (TAB 2) must be running. It only reads the pose and writes one small file. It never moves the robot.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"
CHECK="${VN_CHECK:-$HOME/vn_check.py}"
START_FILE="$LOGS/vn_start_pose.txt"
mkdir -p "$LOGS"

if [ "${1:-}" = "clear" ]; then
  rm -f "$START_FILE"
  echo "START is again the spot where mapping began: x 0, y 0, heading 0."; exit 0
fi
if [ ! -f "$CHECK" ]; then echo "NOT KEPT. The helper file $CHECK is missing (run sheet step 1.6)."; exit 2; fi
LINE="$(python3 "$CHECK" pose 2>&1 | grep -m1 '^Robot on the map:')"
if [ -z "$LINE" ]; then
  echo "NOT KEPT. No pose: mapping (TAB 1) or the map tab (TAB 2) is not running."; exit 2
fi
NOW="$(printf '%s\n' "$LINE" | sed -E 's/.*x ([-+0-9.]+) m, y ([-+0-9.]+) m, heading ([-+0-9.]+) deg.*/\1 \2 \3/')"
[ -s "$START_FILE" ] && echo "(the old START was: $(head -n 1 "$START_FILE"))"
echo "$NOW" | awk '{ printf "%.3f %.3f %.1f\n", $1, $2, $3 }' >"$START_FILE"
echo "$(date '+%Y-%m-%d %H:%M:%S') START kept: $(cat "$START_FILE")" >>"$LOGS/vn_drill_log.txt"
echo "$LINE"
echo "KEPT. START is now: x, y, heading = $(cat "$START_FILE")"
echo "Tape the four wheels here."
