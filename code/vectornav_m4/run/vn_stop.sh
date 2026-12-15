#!/usr/bin/env bash
# vn_stop.sh : EMERGENCY STOP for the mission in TAB 3.
#
#   bash ~/vn_run/vn_stop.sh
#
# The arbiter (TAB 3) stops the robot and keeps it stopped until TAB 3 is started again.
# It sends the arbiter's own emergency stop, 3 times in 0.3 s so that one lost message does not matter:
#   ros2 topic pub --once /vn/estop std_msgs/msg/Bool "{data: true}"
# Quicker when your hands are free: Ctrl+C in TAB 3, or lift the robot.
# To drive again: Ctrl+C in TAB 3, wait for the prompt, start TAB 3 again.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"

if ! command -v ros2 >/dev/null 2>&1; then
  echo "NOT SENT. ros2 was not found here. Press Ctrl+C in TAB 3 NOW, or lift the robot."; exit 1
fi
if timeout 15 ros2 topic pub --times 3 --rate 10 /vn/estop std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1; then
  echo "SENT    emergency stop at $(date '+%H:%M:%S'). TAB 3 must show: EMERGENCY STOP."
  echo "The robot stays stopped until TAB 3 is started again."
  RC=0
else
  echo "NOT SENT? ros2 gave an error or no answer in 15 s. Press Ctrl+C in TAB 3 NOW, or lift the robot."
  RC=1
fi
mkdir -p "$LOGS" 2>/dev/null && echo "$(date '+%Y-%m-%d %H:%M:%S') emergency stop sent (rc $RC)" >>"$LOGS/vn_drill_log.txt"
exit "$RC"
