#!/usr/bin/env bash
# vn_ready.sh : is the robot ready? Every line starts with OK or LOOK.
#
#   bash ~/vn_scripts/vn_ready.sh          the long list, about 20 s. Before the slot, with TAB 1 running.
#   bash ~/vn_scripts/vn_ready.sh quick    6 lines, about 8 s. Right after TAB 1 was started.
#                                          (a sensor that does not answer gets a second try: then about 15 s)
#
# The lines: POSE (does the software know where the robot is), LIDAR, CAMERA, BATTERY, LOW (the three low
# sensors), and one loud LOW MODE line with low_mode from m4_params.yaml (missing = off, as in params.py).
# LOW is OK only when left, centre and right each give a real reading (nothing within 2 m = no echo: hold a
# hand 0.3 m in front). With low_mode off the robot ignores the low sensors, so LOW is only told, never a LOOK.
# v3.2: a LOWTAB line only when the low sensor tab runs in another low_mode than m4_params.yaml says now
# (that tab reads low_mode once, when it starts).
# It only listens and reads files. It never moves the robot. Run it as often as you like.
set -u
export PYTHONUNBUFFERED=1
MAPS="${VN_MAPS:-/home/ubuntu/ros2_ws/src/slam/maps}"
LOGS="${VN_LOGS:-$HOME/m4_logs}"
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
HERE="$(cd "$(dirname "$0")" && pwd)"
MODE="${1:-full}"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
BAD=0
ok()   { printf 'OK    %-8s %s\n' "$1" "$2"; }
look() { printf 'LOOK  %-8s %s\n' "$1" "$2"; BAD=1; }

if ! command -v ros2 >/dev/null 2>&1; then
  echo "LOOK  ros2 was not found. Run this in a ROBOT TAB (inside the container)."; exit 1
fi
DEPTH="$(sed -n -E 's/^[[:space:]]*depth_topic:[[:space:]]*([^[:space:]#]+).*/\1/p' "$PARAMS" 2>/dev/null | head -n 1)"
DEPTH="${DEPTH:-/ascamera/camera_publisher/depth0/image_raw}"
# low_mode as the nodes will read it: quotes and comment taken off, missing = off (the safe default)
LOWMODE="$(grep -m1 -E '^[[:space:]]*low_mode:' "$PARAMS" 2>/dev/null | sed -E 's/^[^:]*:[[:space:]]*//; s/[[:space:]]*#.*//' \
           | tr -d "\"' " | tr '[:upper:]' '[:lower:]')"
LOWFROM="in m4_params.yaml"
[ -n "$LOWMODE" ] || { LOWMODE="off"; LOWFROM="not in m4_params.yaml, so off"; }

# One message of a topic into a file. Right after a start or a restart the first answer can be
# "not published yet", so a sensor that gave nothing gets one more try before it is called LOOK.
listen() {   # $1 = file, $2 = topic, $3 = field
  timeout -s INT -k 2 6 ros2 topic echo --once "$2" --field "$3" >"$1" 2>/dev/null
  grep -q '[A-Za-z0-9]' "$1" 2>/dev/null && return 0
  sleep 1
  timeout -s INT -k 2 6 ros2 topic echo --once "$2" --field "$3" >"$1" 2>/dev/null
}
# the four live checks run side by side, so the whole thing takes about 8 s
( bash "$HERE/vn_pose.sh" >"$TMP/pose" 2>&1; echo $? >"$TMP/pose.rc" ) &
( listen "$TMP/lidar" /scan_raw angle_increment ) &
( listen "$TMP/cam" "$DEPTH" encoding ) &
( timeout -s INT -k 2 6 ros2 topic echo --once /ros_robot_controller/battery --field data >"$TMP/bat" 2>/dev/null ) &
( timeout -s INT -k 2 6 ros2 topic echo --once /vn/low_mode --field data >"$TMP/low_tab" 2>/dev/null ) &
# the low sensors: one try when low_mode is off (only told then), two otherwise
for s in status left centre right; do
  if [ "$s" = "status" ]; then topic=/vn/low_status; field=data; else topic="/vn/low/$s"; field=range; fi
  if [ "$LOWMODE" = "off" ]; then
    ( timeout -s INT -k 2 6 ros2 topic echo --once "$topic" --field "$field" >"$TMP/low_$s" 2>/dev/null ) &
  else
    ( listen "$TMP/low_$s" "$topic" "$field" ) &
  fi
done
wait

case "$(cat "$TMP/pose.rc" 2>/dev/null)" in
  0) ok POSE "$(grep -m1 '^Robot on the map' "$TMP/pose")  $(grep -m1 '^AT START' "$TMP/pose")" ;;
  1) look POSE "$(grep -m1 '^AT START' "$TMP/pose")  $(grep -m1 '^Robot on the map' "$TMP/pose")" ;;
  *) look POSE "no pose yet. Mapping starts about 15 s after TAB 1. Wait 10 s and run this again." ;;
esac
if grep -q '[0-9]' "$TMP/lidar" 2>/dev/null; then ok LIDAR "scans arrive on /scan_raw"
else look LIDAR "no scan in two tries. TAB 1 is not running, or the LiDAR plug is loose."; fi
if grep -q '[A-Za-z0-9]' "$TMP/cam" 2>/dev/null; then ok CAMERA "depth pictures arrive ($(grep -m1 '[A-Za-z0-9]' "$TMP/cam" | tr -d "'\" "))"
else look CAMERA "no depth picture in two tries. Push the camera USB plug in, then start TAB 1 again."; fi
MV="$(grep -m1 -o '[0-9][0-9]*' "$TMP/bat" 2>/dev/null)"
if [ -n "$MV" ]; then
  V="$(echo "$MV" | awk '{ printf "%.2f", ($1 > 100 ? $1 / 1000 : $1) }')"
  if echo "$V" | awk '{ exit !($1 >= 7.4) }'; then ok BATTERY "$V V"
  else look BATTERY "$V V is low. Change or charge the robot battery before a run."; fi
else
  printf -- '--    %-8s %s\n' BATTERY "no reading. Check the battery by its charger light."
fi
# LOW: a real reading is a plain positive number (no echo comes as inf, a missing sensor gives nothing)
LOWTXT=""; NREAL=0
for s in left centre right; do
  R="$(grep -m1 -v -- '---' "$TMP/low_$s" 2>/dev/null | tr -d "\"' ")"
  if [[ "$R" =~ ^[0-9]*[.]?[0-9]+([eE][-+]?[0-9]+)?$ ]] && awk -v r="$R" 'BEGIN { exit !(r > 0) }'; then
    LOWTXT="$LOWTXT, $s $(awk -v r="$R" 'BEGIN { printf "%.2f m", r }')"; NREAL=$((NREAL + 1))
  elif [ -n "$R" ]; then LOWTXT="$LOWTXT, $s no echo"
  else LOWTXT="$LOWTXT, $s no message"; fi
done
LOWSTAT="$(grep -m1 -v -- '---' "$TMP/low_status" 2>/dev/null | tr -d "\"'")"
LOWTXT="${LOWTXT#, }; status: ${LOWSTAT:-no message}"
if [ "$LOWMODE" = "off" ]; then
  if [ "$NREAL" = "3" ]; then ok LOW "$LOWTXT"; else printf -- '--    %-8s %s\n' LOW "$LOWTXT (low_mode off: only told)"; fi
elif [ "$NREAL" = "3" ] && ! printf '%s' "$LOWSTAT" | grep -q -i 'fault'; then ok LOW "$LOWTXT"
elif printf '%s' "$LOWSTAT" | grep -q -i 'fault'; then
  look LOW "$LOWTXT. The node reports a fault: check the wires of that sensor, then start its tab again."
elif [ -z "$LOWSTAT" ] && [ "$NREAL" = "0" ]; then
  look LOW "$LOWTXT. The low sensor node is not running: start it in its own tab (bash ~/vn_scripts/vn_low_start.sh)."
elif [ "$NREAL" = "0" ] && ! grep -q '[0-9]' "$TMP/low_left" "$TMP/low_centre" "$TMP/low_right" 2>/dev/null \
     && ! grep -q 'inf' "$TMP/low_left" "$TMP/low_centre" "$TMP/low_right" 2>/dev/null; then
  look LOW "$LOWTXT. The node runs but sends no readings: check the Arduino USB plug and low_port."
else
  look LOW "$LOWTXT. Each sensor needs a real reading: hold a hand 0.3 m in front of the one that has none."
fi
# v3.2: the mode the low sensor tab was started with. A tab from before v3.2 says nothing: no line then
TABMODE="$(grep -m1 -v -- '---' "$TMP/low_tab" 2>/dev/null | tr -d "\"' " | tr '[:upper:]' '[:lower:]')"
if [ -n "$TABMODE" ] && [ "$TABMODE" != "$LOWMODE" ]; then
  look LOWTAB "the low sensor tab runs in mode $TABMODE, but m4_params.yaml says $LOWMODE. Ctrl+C in the low sensor tab, then: bash ~/vn_scripts/vn_low_start.sh"
fi
low_mode_line() {   # loud, so that a run with the low sensors off cannot happen by mistake
  case "$LOWMODE" in
    off)  echo "****  LOW MODE: off   ($LOWFROM) the robot does NOT stop for low obstacles  ****" ;;
    stop) echo "****  LOW MODE: stop  ($LOWFROM) the low sensors stop the robot  ****" ;;
    full) echo "****  LOW MODE: full  ($LOWFROM) the low sensors stop the robot, mark and replan  ****" ;;
    *)    echo "****  LOW MODE: $LOWMODE  ($LOWFROM) UNKNOWN: it must be off, stop or full  ****"; BAD=1 ;;
  esac
}
if [ "$MODE" = "quick" ]; then
  low_mode_line
  [ "$BAD" = "0" ] && echo "READY." || echo "NOT READY. Read the LOOK lines. To map and drive by keys, POSE and LIDAR must be OK."
  exit "$BAD"
fi

# the long list: things that do not change during a run
[ "${MACHINE_TYPE:-}" = "MentorPi_Acker" ] && ok ROBOT "MACHINE_TYPE is MentorPi_Acker" \
  || look ROBOT "MACHINE_TYPE is '${MACHINE_TYPE:-empty}', it should be MentorPi_Acker"
ros2 pkg prefix vectornav_m4 >/dev/null 2>&1 && ok PACKAGE "vectornav_m4 is built and found" \
  || look PACKAGE "vectornav_m4 not found. Paste: source ~/ros2_ws/install/setup.zsh"
for f in "$HOME/vn_check.py" "$HOME/vn_teleop.py" "$PARAMS"; do
  [ -f "$f" ] && ok FILE "$f" || look FILE "missing: $f"
done
NODES="$(timeout 10 ros2 node list 2>/dev/null)"
N="$(printf '%s\n' "$NODES" | grep -c '^/')"
WHAT=""
printf '%s\n' "$NODES" | grep -q 'slam_toolbox' && WHAT="$WHAT mapping"
printf '%s\n' "$NODES" | grep -q -E '/amcl$' && WHAT="$WHAT saved-map(AMCL)"
printf '%s\n' "$NODES" | grep -q 'vn_arbiter' && WHAT="$WHAT mission(TAB 3)"
printf '%s\n' "$NODES" | grep -q 'vn_teleop' && WHAT="$WHAT keyboard-drive"
ok NODES "$N running:${WHAT:- no mapping, no map tab, no mission, no keyboard drive}"
if printf '%s\n' "$NODES" | grep -q 'slam_toolbox' && printf '%s\n' "$NODES" | grep -q -E '/amcl$'; then
  look NODES "mapping AND the saved map run together. Stop one of them."
fi
mkdir -p "$MAPS" "$LOGS" 2>/dev/null
[ -w "$MAPS" ] && ok DISK "maps folder can be written, $(df -h "$MAPS" | awk 'NR==2 { print $4 }') free" \
  || look DISK "cannot write to $MAPS"
NEW="$(ls -t "$MAPS"/*.yaml 2>/dev/null | head -n 1)"
[ -n "$NEW" ] && ok MAP "newest saved map: $NEW" || ok MAP "no saved map yet"
G="$(grep -m1 -E '^[[:space:]]*goals:' "$PARAMS" 2>/dev/null | sed 's/^ *//')"
case "$G" in
  *'FINISH:0.0,0.0'*|*'FINISH:0,0'*|'') printf -- '--    %-8s %s\n' FINISH "not set yet (${G:-no goals line}). Normal before mapping." ;;
  *) ok FINISH "$G" ;;
esac
[ -s "$LOGS/vn_start_pose.txt" ] && ok START "kept spot: $(head -n 1 "$LOGS/vn_start_pose.txt") (x y heading_deg)" \
  || ok START "where mapping began (0, 0, 0)"
[ -n "$NEW" ] && [ -f "${NEW%.yaml}.pose.txt" ] \
  && ok MAPPOSE "kept with the newest map: $(sed -n -E 's/^pose:[[:space:]]*//p' "${NEW%.yaml}.pose.txt" | head -n 1) (x y heading_deg, TAB 2 starts there)"
ok CLOCK "robot clock says $(date '+%a %d %b, %I:%M %p'). It may be wrong: write the real time on paper."
low_mode_line
[ "$BAD" = "0" ] && echo "READY." || echo "NOT READY. Read the LOOK lines."
exit "$BAD"
