#!/usr/bin/env bash
# vn_low_start.sh : start the low obstacle sensors (three ultrasonic sensors on the Arduino). Its own ROBOT TAB.
#
#   bash ~/vn_scripts/vn_low_start.sh
#
# Start it once, before the dry run (run sheet step 2), and leave it running through the dry run and the
# mission. It is not started by m4.launch.py, so its self test stays valid and nobody has to hold a box in
# front of the robot again after the obstacles are in. Ctrl+C stops it.
# Good result: "LOW MODE: ...", "opened ...", then "LOW STOP: self test: waiting for ..." until each sensor
# has seen something (hold a box 0.5 m in front of a sensor that sees nothing), then "LOW CLEAR".
# v3.2: this tab reads low_mode once, when it starts, and tells TAB 3 which mode it runs in. After a change
# of low_mode start this tab again (Ctrl+C here, then this script), or TAB 3 will not take a goal.
# It only reads the Arduino's port. It never writes to it, never opens another port, never moves the robot.
set -u
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
LOGS="${VN_LOGS:-$HOME/m4_logs}"

if ! command -v ros2 >/dev/null 2>&1; then
  echo "NOT STARTED. ros2 was not found. Run this in a ROBOT TAB (inside the container)."; exit 1
fi
if [ ! -f "$PARAMS" ]; then echo "NOT STARTED. The settings file is missing: $PARAMS"; exit 1; fi
if [ "${VN_FORCE:-0}" != "1" ]; then
  NODES="$(timeout 10 ros2 node list --no-daemon --spin-time 2 2>/dev/null || timeout 10 ros2 node list 2>/dev/null)"
  if printf '%s\n' "$NODES" | grep -q '/vn_low_sensors$'; then
    echo "NOT STARTED. The low sensors already run in another tab. One is enough: leave that one running."
    echo "To start it fresh: press Ctrl+C in that tab, wait for the prompt, then run this again."; exit 1
  fi
fi

setting() {   # $1 = name: its value in the settings file, without quotes and comment
  sed -n -E "s/^[[:space:]]*$1:[[:space:]]*\"?([^\"#[:space:]]*)\"?.*/\1/p" "$PARAMS" | head -n 1
}
MODE="$(setting low_mode)"
PORT="$(setting low_port)"
PORT="${PORT:-/dev/vn_low}"
echo "LOW MODE: ${MODE:-off (not in the settings file)}"
case "${MODE:-off}" in
  off) echo "          the robot drives without the low sensors. They still send and log." ;;
  stop|full) echo "          the low sensors stop the robot. No data from them = no driving." ;;
esac
echo "          low_mode is read now, once. After a change of low_mode: Ctrl+C here and start this again."
if [ -e "$PORT" ]; then echo "port:     $PORT -> $(readlink -f "$PORT")"
else echo "port:     $PORT is missing. The node looks for the one Arduino Nano Every itself."; fi
for f in /dev/serial/by-id/*; do
  case "$f" in *[Aa]rduino*) echo "by-id:    $f -> $(readlink -f "$f")" ;; esac
done
mkdir -p "$LOGS" 2>/dev/null
echo "$(date '+%Y-%m-%d %H:%M:%S') low sensors started, mode ${MODE:-off}, port $PORT" >>"$LOGS/vn_drill_log.txt" 2>/dev/null
exec ros2 run vectornav_m4 vn_low_sensors --ros-args --params-file "$PARAMS"
