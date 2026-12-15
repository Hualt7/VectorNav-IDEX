#!/usr/bin/env bash
# vn_localize.sh : THE FALLBACK. Find the robot on a SAVED map with AMCL. This is the TAB 2 line.
#
#   bash ~/vn_scripts/vn_localize.sh                         newest saved map, start pose as below
#   bash ~/vn_scripts/vn_localize.sh /full/path/map.yaml     that map, start pose as below
#   bash ~/vn_scripts/vn_localize.sh newest X Y DEG          newest map, robot standing at X, Y (m), heading DEG
#   bash ~/vn_scripts/vn_localize.sh /full/path/map.yaml X Y DEG
#
# Before you run it:
#   1. mapping is stopped (Ctrl+C in TAB 1, wait for the prompt)
#   2. the drivers box is running in TAB 1 (robot.launch.py sim:=false)
#   3. the robot stands on its start pose, wheels straight
# The start pose, first that applies:
#   a. the three numbers typed on the line (all three, or none)
#   b. the pose kept with the map by vn_save_map.sh (<map>.pose.txt): where the robot stood when the map
#      was saved. Only when that file names this map and the map is unchanged (size and checksum).
#   c. where mapping began (0, 0, 0)
# The spot kept by vn_start_here.sh (vn_start_pose.txt) names no map, so it is never used here by itself
# (audit 16 Nov, finding (e)): a left-over from an older map would put AMCL in the wrong place. Type it.
# It refuses to start while mapping still runs, or when a map tab already runs (so it is safe to run twice).
# It never moves the robot. The tab stays busy: leave it running. Ctrl+C stops it.
set -u
MAPS="${VN_MAPS:-/home/ubuntu/ros2_ws/src/slam/maps}"
LOGS="${VN_LOGS:-$HOME/m4_logs}"
START_FILE="$LOGS/vn_start_pose.txt"
NUM='^[-+]?[0-9]+([.][0-9]+)?$'

MAP="${1:-newest}"
if [ "$MAP" = "newest" ]; then MAP="$(ls -t "$MAPS"/*.yaml 2>/dev/null | head -n 1)"; fi
if [ -z "$MAP" ] || [ ! -f "$MAP" ]; then echo "NOT STARTED. No saved map found (looked for: ${MAP:-$MAPS/*.yaml})"; exit 1; fi
MAP="$(cd "$(dirname "$MAP")" && pwd)/$(basename "$MAP")"          # full path
IMG="$(sed -n -E 's/^image:[[:space:]]*//p' "$MAP" | head -n 1)"
case "$IMG" in /*) ;; *) IMG="$(dirname "$MAP")/$IMG" ;; esac
if [ ! -s "$IMG" ]; then echo "NOT STARTED. The picture file of this map is missing: $IMG"; exit 1; fi

POSE_FILE="${MAP%.yaml}.pose.txt"

belongs() {   # $1 = pose file. Prints why it does not belong to the loaded map, nothing when it does.
  local name
  name="$(sed -n -E 's/^map:[[:space:]]*//p' "$1" | head -n 1)"
  if [ "$name" != "$(basename "$MAP" .yaml)" ]; then echo "it is for the map '${name:-none}'"
  elif [ "$(sed -n -E 's/^yaml:[[:space:]]*//p' "$1" | head -n 1)" != "$(cksum <"$MAP" | awk '{ print $1, $2 }')" ]; then
    echo "$(basename "$MAP") changed after the pose was kept"
  elif [ "$(sed -n -E 's/^pgm:[[:space:]]*//p' "$1" | head -n 1)" != "$(cksum <"$IMG" | awk '{ print $1, $2 }')" ]; then
    echo "$(basename "$IMG") changed after the pose was kept"
  fi
}

if [ $# -eq 2 ] || [ $# -eq 3 ] || [ $# -gt 4 ]; then
  echo "NOT STARTED. Give the map and all three start numbers X Y DEG, or no numbers at all."
  echo "Example:  bash ~/vn_scripts/vn_localize.sh newest 0.15 0 0"; exit 1
fi
START=""
if [ $# -eq 4 ]; then START="$2 $3 $4"; WHERE="typed on the line"
else
  if [ -f "$POSE_FILE" ]; then
    WHY="$(belongs "$POSE_FILE")"
    if [ -z "$WHY" ]; then
      START="$(sed -n -E 's/^pose:[[:space:]]*//p' "$POSE_FILE" | head -n 1)"
      WHERE="where the robot stood when this map was saved, from $(basename "$POSE_FILE")"
    else
      echo "ignored: $POSE_FILE ($WHY)"
    fi
  fi
  if [ -s "$START_FILE" ]; then
    echo "ignored: $START_FILE, the START kept by vn_start_here.sh ($(head -n 1 "$START_FILE")). It names no map."
    echo "         If the robot stands on that spot now, type it:  bash ~/vn_scripts/vn_localize.sh $MAP X Y DEG"
  fi
  [ -n "$START" ] || { START="0 0 0"; WHERE="where mapping began"; }
fi
# shellcheck disable=SC2086
set -- $START
if ! [[ "$1" =~ $NUM ]] || ! [[ "$2" =~ $NUM ]] || ! [[ "$3" =~ $NUM ]]; then
  echo "NOT STARTED. The start pose must be three numbers: X Y DEG. I got: $START"; exit 1
fi
SX="$1"; SY="$2"; SDEG="$3"
SYAW="$(echo "$SDEG" | awk '{ printf "%.4f", $1 * atan2(0, -1) / 180 }')"    # the launch wants radians

if [ "${VN_FORCE:-0}" != "1" ]; then
  NODES="$(timeout 10 ros2 node list --no-daemon --spin-time 2 2>/dev/null || timeout 10 ros2 node list 2>/dev/null)"
  if printf '%s\n' "$NODES" | grep -q 'slam_toolbox'; then
    echo "NOT STARTED. Mapping still runs. Mapping and the saved map must never run together."
    echo "Press Ctrl+C in TAB 1, wait for the prompt, start the drivers box there, then run this again."; exit 1
  fi
  if printf '%s\n' "$NODES" | grep -q -E '/amcl$|/map_server$'; then
    echo "NOT STARTED. A map tab is already running (amcl or map_server is in the node list)."
    echo "To start it fresh: press Ctrl+C in that tab, wait for the prompt, then run this again."; exit 1
  fi
  PUBS="$(timeout 6 ros2 topic info /scan_raw 2>/dev/null | grep -i 'Publisher count' | grep -o '[0-9][0-9]*' | head -n 1)"
  if [ "${PUBS:-0}" = "0" ]; then
    echo "NOT STARTED. No LiDAR scans: the drivers are not running."
    echo "Start the drivers box in TAB 1 first, wait 15 seconds, then run this again."; exit 1
  fi
fi

AGE_MIN=$(( ( $(date +%s) - $(stat -c %Y "$MAP") ) / 60 ))
echo "map:    $MAP   (saved $AGE_MIN minutes ago)"
[ "$AGE_MIN" -gt 60 ] && echo "note:   this map is more than an hour old. Fine, if the name above is the map you want."
echo "start:  x $SX m, y $SY m, heading $SDEG deg   ($WHERE)"
echo "The robot must stand on that spot now. Lines from map_server and amcl come after about 5 seconds."
case "$WHERE" in where\ the\ robot\ stood*)
  echo "LOOK:   the robot must not have moved since the map was saved. If it was carried back to START,"
  echo "        Ctrl+C now and type the spot:  bash ~/vn_scripts/vn_localize.sh $MAP X Y DEG" ;;
esac
echo "$(date '+%Y-%m-%d %H:%M:%S') localize on $MAP start $SX $SY $SDEG" >>"$LOGS/vn_drill_log.txt" 2>/dev/null
exec ros2 launch vectornav_m4 m4_localize.launch.py robot:=false map:="$MAP" \
     start_x:="$SX" start_y:="$SY" start_yaw:="$SYAW"
