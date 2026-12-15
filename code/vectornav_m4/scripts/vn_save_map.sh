#!/usr/bin/env bash
# vn_save_map.sh : save the map that mapping (TAB 1) is making right now.
#
#   bash ~/vn_scripts/vn_save_map.sh              name = vn_map_<month day>_<time>
#   bash ~/vn_scripts/vn_save_map.sh vn_lab_sun   your own name
#
# What it does, in order:
#   1. listens to the map for a few seconds, so the newest map is the one that gets saved
#   2. saves it with the normal ROS map saver (the same line as in the run sheet)
#   3. checks that both files are really there, prints the size, and draws the map with letters
#   4. says how long mapping (TAB 1) has run, and if the robot stands AT START (same check as vn_pose.sh)
#   5. keeps the robot's pose next to the map (<name>.pose.txt, with the map's name, size and checksum).
#      vn_localize.sh starts AMCL there, so the robot can stay where it is (only for this map, unchanged).
# It never moves the robot. It never writes over an old map: every run makes a new name.
# Keep the robot still while it runs (about 15 seconds).
# The pose line and the time line are only told. They never stop the save.
set -u
export PYTHONUNBUFFERED=1
MAPS="${VN_MAPS:-/home/ubuntu/ros2_ws/src/slam/maps}"   # where Hiwonder keeps maps
LOGS="${VN_LOGS:-$HOME/m4_logs}"                        # our log folder
WARM="${VN_WARM_S:-6}"                                  # seconds to listen first
HERE="$(cd "$(dirname "$0")" && pwd)"
NAME="${1:-vn_map_$(date +%m%d_%H%M%S)}"

case "$NAME" in
  *[!A-Za-z0-9_-]*) echo "NOT SAVED. Use only letters, numbers, _ and - in the name."; exit 1 ;;
esac
if ! command -v ros2 >/dev/null 2>&1; then
  echo "NOT SAVED. ros2 was not found. Run this in a ROBOT TAB (inside the container)."; exit 1
fi
mkdir -p "$MAPS" "$LOGS" || { echo "NOT SAVED. Cannot make the folder $MAPS"; exit 1; }
OUT="$MAPS/$NAME"
if [ -e "$OUT.yaml" ] || [ -e "$OUT.pgm" ]; then
  echo "NOT SAVED. A map called $NAME is already there, and old maps are never written over."
  echo "Run the command again with no name, or with a new name."; exit 1
fi

# how long has TAB 1 (mapping) run? Read from the process list, so it costs no time.
RUN_S="$(ps -eo etimes=,args= 2>/dev/null | awk '/ros2 launch slam slam[.]launch[.]py/ { print $1; exit }')"
[ -n "$RUN_S" ] || RUN_S="$(ps -eo etimes=,args= 2>/dev/null | awk '/slam_toolbox_nod[e]/ { print $1 + 10; exit }')"
case "$RUN_S" in ''|*[!0-9]*) RUN_TXT="" ;; *) RUN_TXT="$((RUN_S / 60)) min $((RUN_S % 60)) s" ;; esac

echo "Listening to the map for $WARM s. Keep the robot still."
# the pose check runs at the same time as the listening, so it adds no seconds
POSE_OUT="$LOGS/vn_save_pose.txt"; : >"$POSE_OUT"
if [ -f "$HERE/vn_pose.sh" ]; then
  ( timeout -k 2 12 bash "$HERE/vn_pose.sh" "${VN_SAVE_LIM_M:-0.25}" "${VN_SAVE_LIM_DEG:-20}" >"$POSE_OUT" 2>&1 ) &
fi
timeout -s INT -k 2 "$WARM" ros2 topic hz /map >/dev/null 2>&1
echo "Saving as $NAME ..."
( cd "$MAPS" && ros2 run nav2_map_server map_saver_cli -f "$NAME" --ros-args \
    -p map_subscribe_transient_local:=true -p save_map_timeout:=20.0 ) >"$LOGS/vn_save_last.txt" 2>&1
RC=$?
if [ "$RC" -ne 0 ] || [ ! -s "$OUT.pgm" ] || [ ! -s "$OUT.yaml" ]; then
  echo "NOT SAVED. The last lines from the map saver:"
  tail -n 4 "$LOGS/vn_save_last.txt" | sed 's/^/    /'
  echo "Is TAB 1 (mapping) still running? Then run this command once more."
  rm -f "$OUT.pgm" "$OUT.yaml"     # no half maps left behind
  wait 2>/dev/null
  exit 1
fi

# size, origin and how much of the map is floor, wall or not seen (plain python, no extra packages)
python3 - "$OUT" <<'PY'
import re, sys
base = sys.argv[1]
y = open(base + '.yaml').read()
res = float(re.search(r'resolution:\s*([-+0-9.eE]+)', y).group(1))
org = [float(v) for v in re.search(r'origin:\s*\[([^\]]+)\]', y).group(1).split(',')]
d = open(base + '.pgm', 'rb').read()
m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s', d)
w, h = int(m.group(1)), int(m.group(2))
px = d[m.end():m.end() + w * h]
n = max(1, len(px))
wall, seen_not = px.count(0), px.count(205)
free = n - wall - seen_not
print('size    %d x %d cells at %.3f m  =  %.2f m x %.2f m' % (w, h, res, w * res, h * res))
print('origin  x %.2f, y %.2f   (the map corner, in metres from where mapping began)' % (org[0], org[1]))
print('cells   floor %d %%, wall %d %%, not seen %d %%' % (100 * free // n, 100 * wall // n, 100 * seen_not // n))
if w * res < 1.0 or h * res < 1.0:
    print('LOOK    this map is smaller than 1 m. Mapping has seen almost nothing.')
PY

echo "$OUT.yaml" >"$LOGS/vn_newest_map.txt"
[ "${VN_NO_PICTURE:-0}" = "1" ] || [ ! -f "$HERE/vn_show_map.sh" ] || bash "$HERE/vn_show_map.sh" "$OUT.yaml"

wait 2>/dev/null                 # the pose check from the start (12 s at most, long over by now)
POSE_LINE="$(grep -m1 -E '^(AT START|NO POSE)' "$POSE_OUT" 2>/dev/null)"
[ -n "$POSE_LINE" ] || POSE_LINE="NO POSE (no answer in time). Check it by itself:  bash ~/vn_scripts/vn_pose.sh"
echo "pose    $POSE_LINE"

# the last mapping pose, kept next to the map with the map's name and fingerprint (size and checksum)
NOW="$(grep -m1 '^Robot on the map:' "$POSE_OUT" 2>/dev/null \
       | sed -E 's/.*x ([-+0-9.]+) m, y ([-+0-9.]+) m, heading ([-+0-9.]+) deg.*/\1 \2 \3/')"
THREE='^[-+0-9.]+ [-+0-9.]+ [-+0-9.]+$'
if [[ "$NOW" =~ $THREE ]]; then
  KEPT="$(echo "$NOW" | awk '{ printf "%.3f %.3f %.1f", $1, $2, $3 }')"
  {
    echo "# vn_save_map.sh: where the robot stood when this map was saved (x m, y m, heading deg on the map)."
    echo "# vn_localize.sh starts AMCL here, but only on the map named below, unchanged (size and checksum)."
    echo "map: $NAME"
    echo "yaml: $(cksum <"$OUT.yaml" | awk '{ print $1, $2 }')"
    echo "pgm: $(cksum <"$OUT.pgm" | awk '{ print $1, $2 }')"
    echo "pose: $KEPT"
    echo "saved: $(date '+%Y-%m-%d %H:%M:%S')"
  } >"$OUT.pose.txt"
  echo "kept    the pose x, y, heading = $KEPT with the map ($NAME.pose.txt)."
  echo "        TAB 2 (vn_localize.sh) starts AMCL there: leave the robot where it is, or type its spot then."
else
  KEPT="none"
  rm -f "$OUT.pose.txt"           # never an old pose file under this name
  echo "kept    NO pose with the map (no pose in time). TAB 2 then starts at 0 0 0, or type the spot:"
  echo "        bash ~/vn_scripts/vn_localize.sh $OUT.yaml X Y DEG"
fi
[ -z "$RUN_TXT" ] || echo "time    TAB 1 (mapping) has run $RUN_TXT"
echo "$(date '+%Y-%m-%d %H:%M:%S') saved $OUT.yaml | mapping ran ${RUN_TXT:-?} | $POSE_LINE | pose kept: $KEPT" \
  >>"$LOGS/vn_drill_log.txt"
echo "SAVED   $OUT.yaml"
