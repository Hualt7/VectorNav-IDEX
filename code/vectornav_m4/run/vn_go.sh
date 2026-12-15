#!/usr/bin/env bash
# vn_go.sh : send a goal to the mission in TAB 3.
# THIS MOVES THE ROBOT when TAB 3 was started with drive:=true. To stop: Ctrl+C in TAB 3,
# bash ~/vn_run/vn_stop.sh, or lift the robot.
#
#   bash ~/vn_run/vn_go.sh FINISH        any goal name from the goals line of m4_params.yaml
#   bash ~/vn_run/vn_go.sh STOP          the planner stops and waits (TAB 3 keeps running)
#   bash ~/vn_run/vn_go.sh WAYPOINT      v3.1: the goal before the passage; after it the robot goes on by itself
#                                        (APPROACH, FIND_DOT, PASSAGE). WAYPOINT may be taught, or TAB 3 makes it
#                                        from ENTRANCE. Phase 2 from where the robot stands: vn_phase2.sh
#
# It sends the same line the team typed on 16 Nov:
#   ros2 topic pub --once /vn/go std_msgs/msg/String "{data: FINISH}"
# Only names that are in the goals line are sent (a typo would only give "unknown goal" in TAB 3).
# TAB 3 reads the goals when it starts: a goal taught later is only known after TAB 3 starts again.
# This file is NOT one of the helpers in ~/vn_scripts: those never move the robot.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
NAME_OK='^[A-Z][A-Z0-9_]*$'
NAME="$(printf '%s' "${1:-}" | tr '[:lower:]' '[:upper:]')"

if [ $# -ne 1 ] || ! [[ "$NAME" =~ $NAME_OK ]]; then
  echo "NOT SENT. Give one goal name. Example:  bash ~/vn_run/vn_go.sh FINISH"; exit 1
fi
if ! command -v ros2 >/dev/null 2>&1; then
  echo "NOT SENT. ros2 was not found. Run this in a ROBOT TAB (inside the container)."; exit 1
fi
if [ "$NAME" != "STOP" ]; then
  # the goals line: "A:x,y,h; B:x,y,h,tol" -> one entry per line
  G="$(grep -m1 -E '^[[:space:]]*goals:' "$PARAMS" 2>/dev/null | sed -E 's/^[[:space:]]*goals:[[:space:]]*//; s/[[:space:]]+#.*//' \
       | tr -d "\"'" | tr ';' '\n' | sed -E 's/^[[:space:]]+//; s/[[:space:]]+$//' | grep ':')"
  ENTRY="$(printf '%s\n' "$G" | awk -F: -v n="$NAME" 'toupper($1) == n { print; exit }')"
  if [ -z "$ENTRY" ] && [ "$NAME" = "WAYPOINT" ] && printf '%s\n' "$G" | awk -F: 'toupper($1) == "ENTRANCE" { f = 1 } END { exit !f }'; then
    # v3.1: TAB 3 makes WAYPOINT itself, pre_entry_m straight back from ENTRANCE
    ENTRY="WAYPOINT: made by TAB 3 before ENTRANCE (pre_entry_m)"
  fi
  if [ -z "$ENTRY" ]; then
    KNOWN="$(printf '%s\n' "$G" | cut -d: -f1 | tr '[:lower:]' '[:upper:]' | paste -sd ' ' -)"
    echo "NOT SENT. $NAME is not in the goals line of $PARAMS."
    echo "Known goals: ${KNOWN:-none}"; exit 1
  fi
  echo "goal    $ENTRY   (x, y, heading deg, tolerance deg if given)"
fi
mkdir -p "$LOGS"
echo "$(date '+%Y-%m-%d %H:%M:%S') go $NAME" >>"$LOGS/vn_drill_log.txt"
if timeout 15 ros2 topic pub --once /vn/go std_msgs/msg/String "{data: $NAME}" >/dev/null 2>&1; then
  echo "SENT    $NAME at $(date '+%H:%M:%S')."
  if [ "$NAME" = "STOP" ]; then echo "TAB 3 must show: -> WAIT"
  else echo "TAB 3 must show: goal $NAME, then path 1: (or path N:). If it says DROPPED, read why and send it again."; fi
else
  echo "NOT SENT? ros2 gave an error or no answer in 15 s. Is TAB 3 running? Send it again."; exit 1
fi
