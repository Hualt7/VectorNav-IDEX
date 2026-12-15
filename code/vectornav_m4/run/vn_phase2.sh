#!/usr/bin/env bash
# vn_phase2.sh : start Phase 2 from where the robot stands, or let it go on from the hold at the entrance.
# THIS MOVES THE ROBOT when TAB 3 was started with drive:=true. To stop: Ctrl+C in TAB 3,
# bash ~/vn_run/vn_stop.sh, or lift the robot.
#
#   bash ~/vn_run/vn_phase2.sh            APPROACH the passage entrance from here, then the dot, then the PID
#                                         (the robot must stand about 1 m before the entrance, facing it)
#   bash ~/vn_run/vn_phase2.sh release    go on from the hold at the entrance (phase2_auto false)
#
# It sends on /vn/go, like vn_go.sh:  ros2 topic pub --once /vn/go std_msgs/msg/String "{data: PHASE2}"
# This file is NOT one of the helpers in ~/vn_scripts: those never move the robot.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"
WORD="$(printf '%s' "${1:-start}" | tr '[:upper:]' '[:lower:]')"

case "$WORD" in
  start) MSG=PHASE2 ;;
  release) MSG=RELEASE ;;
  *) echo "NOT SENT. Use:  bash ~/vn_run/vn_phase2.sh   or   bash ~/vn_run/vn_phase2.sh release"; exit 1 ;;
esac
if ! command -v ros2 >/dev/null 2>&1; then
  echo "NOT SENT. ros2 was not found. Run this in a ROBOT TAB (inside the container)."; exit 1
fi
mkdir -p "$LOGS"
echo "$(date '+%Y-%m-%d %H:%M:%S') go $MSG" >>"$LOGS/vn_drill_log.txt"
if timeout 15 ros2 topic pub --once /vn/go std_msgs/msg/String "{data: $MSG}" >/dev/null 2>&1; then
  echo "SENT    $MSG at $(date '+%H:%M:%S')."
  if [ "$MSG" = "PHASE2" ]; then
    echo "TAB 3 must show: PHASE 2 from here, then -> APPROACH. If it says DROPPED or refused, read why."
  else
    echo "TAB 3 must show: released, then -> FIND_DOT. If it says ignored, the robot was not holding."
  fi
else
  echo "NOT SENT? ros2 gave an error or no answer in 15 s. Is TAB 3 running? Send it again."; exit 1
fi
