#!/usr/bin/env bash
# vn_pose.sh : where does the software believe the robot is, and is that the START spot?
#
#   bash ~/vn_scripts/vn_pose.sh           says yes within 0.10 m and 10 deg of START
#   bash ~/vn_scripts/vn_pose.sh 0.05 3    your own limits (metres, degrees)
#
# START is where mapping began (0, 0, 0), or the spot kept by vn_start_here.sh.
# It works while mapping runs (TAB 1) and also with the saved map and AMCL (TAB 2).
# It only reads. It never moves the robot.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"
CHECK="${VN_CHECK:-$HOME/vn_check.py}"               # put there in run sheet step 1.6
START_FILE="$LOGS/vn_start_pose.txt"                 # "x y heading_deg"
LIM_M="${1:-0.10}"
LIM_DEG="${2:-10}"

if [ ! -f "$CHECK" ]; then
  echo "NO POSE. The helper file $CHECK is missing (run sheet step 1.6)."; exit 2
fi
OUT="$(python3 "$CHECK" pose 2>&1)"
LINE="$(printf '%s\n' "$OUT" | grep -m1 '^Robot on the map:')"
if [ -z "$LINE" ]; then
  echo "NO POSE. Mapping (TAB 1) or the map tab (TAB 2) is not running, or it is not ready yet."
  printf '%s\n' "$OUT" | tail -n 2 | sed 's/^/    /'
  exit 2
fi
NOW="$(printf '%s\n' "$LINE" | sed -E 's/.*x ([-+0-9.]+) m, y ([-+0-9.]+) m, heading ([-+0-9.]+) deg.*/\1 \2 \3/')"
if [ -s "$START_FILE" ]; then START="$(head -n 1 "$START_FILE")"; WHERE="kept by vn_start_here.sh"
else START="0 0 0"; WHERE="where mapping began"; fi

echo "$LINE"
echo "$NOW $START $LIM_M $LIM_DEG" | awk -v where="$WHERE" '{
  d = sqrt(($1 - $4) ^ 2 + ($2 - $5) ^ 2)
  a = $3 - $6; while (a > 180) a -= 360; while (a < -180) a += 360; if (a < 0) a = -a
  printf "START is at:      x %+.3f m, y %+.3f m, heading %+.1f deg (%s)\n", $4, $5, $6, where
  if (d <= $7 && a <= $8) { printf "AT START: yes (%.2f m and %.0f deg off)\n", d, a; exit 0 }
  printf "AT START: NO (%.2f m and %.0f deg off, the limits are %.2f m and %.0f deg)\n", d, a, $7, $8; exit 1
}'
