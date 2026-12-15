#!/usr/bin/env bash
# vn_facts.sh : write down how mapping is set up on this robot. For the rehearsal, once.
#
#   bash ~/vn_scripts/vn_facts.sh
#
# Run it while mapping runs (TAB 1: ros2 launch slam slam.launch.py) and the robot stands still.
# It saves one text file in ~/m4_logs and prints its name. Send that file.
# It answers the questions the Monday drill depends on: how often the map is sent, how the map
# topic is offered, which mapping settings are in use. Good for the report too (section 2).
# It only reads. It never moves the robot. It takes up to 90 seconds.
set -u
export PYTHONUNBUFFERED=1
LOGS="${VN_LOGS:-$HOME/m4_logs}"
mkdir -p "$LOGS"
OUT="$LOGS/vn_facts_$(date +%m%d_%H%M%S).txt"
say() { echo; echo "=== $* ==="; }
{
  say "nodes"
  timeout 10 ros2 node list 2>&1
  SLAM="$(timeout 10 ros2 node list 2>/dev/null | grep -m1 'slam')"
  say "mapping node: ${SLAM:-NOT FOUND (is TAB 1 running?)}"
  if [ -n "$SLAM" ]; then
    for p in mode map_update_interval use_map_saver minimum_time_interval minimum_travel_distance \
             minimum_travel_heading transform_publish_period transform_timeout resolution max_laser_range \
             do_loop_closing scan_topic map_frame odom_frame base_frame; do
      printf '%-28s %s\n' "$p" "$(timeout 6 ros2 param get "$SLAM" "$p" 2>&1 | tail -n 1)"
    done
    say "all settings of $SLAM"
    timeout 15 ros2 param dump "$SLAM" 2>&1
  fi
  say "map topic: who sends, who listens, and how"
  timeout 10 ros2 topic info /map -v 2>&1
  say "map topic: how often (8 s)"
  timeout -s INT -k 2 8 ros2 topic hz /map 2>&1 | tail -n 4
  say "map to odom transform (one print)"
  timeout -s INT -k 2 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -m1 -A 3 'Translation'
  say "mapping programs"
  ps -eo pid,etime,pcpu,args | grep -i -E 'slam|amcl|map_server' | grep -v grep
  say "slam package files"
  ls ~/ros2_ws/src/slam/launch ~/ros2_ws/src/slam/launch/include ~/ros2_ws/src/slam/config 2>&1
  say "tools that keep a tab alive when the Wi-Fi drops"
  for t in tmux screen; do command -v "$t" >/dev/null 2>&1 && echo "$t: yes" || echo "$t: no"; done
  say "machine"
  echo "MACHINE_TYPE=${MACHINE_TYPE:-} ROS_DISTRO=${ROS_DISTRO:-} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-}"
  uptime
} >"$OUT" 2>&1
grep -E '^(map_update_interval|use_map_saver|minimum_time_interval|minimum_travel_distance|mode) ' "$OUT"
# only the lines of "ros2 topic info -v" (capital D). The settings dump has its own "durability: volatile"
# for another topic, and that one must not be shown here.
grep -m2 -E '^ *Durability: ' "$OUT"
PROG="$(grep -o -m1 -E '(async|sync)_slam_toolbox_node' "$OUT")"
echo "mapping program: ${PROG:-not found}"
echo "saved: $OUT"
