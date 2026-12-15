#!/usr/bin/env bash
# vn_syslog.sh : CPU and memory of the Jetson, one line a second (test REQ-03).
# Run it ON THE JETSON, in a JETSON TAB. Not in the container (a robot tab has no ~/vn_shared).
#
#   bash ~/vn_shared/vn_syslog.sh          until Ctrl+C
#   bash ~/vn_shared/vn_syslog.sh 300      stops by itself after 300 lines (5 minutes)
#
# Put it there once, in a ROBOT TAB:   cp ~/vn_scripts/vn_syslog.sh ~/shared/
# It writes ~/vn_shared/syslog_<date>_<time>.csv (in the container the same file is in ~/shared):
#   time          clock time of the Jetson
#   t             seconds since 1970, the clock of column t in the run logs
#   cpu_pct       CPU in use since the line before, all cores together, from /proc/stat (100 = every core busy)
#   mem_used_gb   MemTotal minus MemAvailable from /proc/meminfo, in GB (1 GB = 1024 x 1024 kB, as free -h counts)
# Start it before the goal is sent and stop it with Ctrl+C after the run. Then, in a ROBOT TAB:
#   python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py --run
# Plain bash and awk. It only reads /proc and writes this one file. It never moves the robot.
set -u
export LC_ALL=C
ROOT="${VN_SYSLOG_ROOT:-}"                  # for the tests: a folder with its own proc/stat and proc/meminfo
OUT_DIR="${VN_SYSLOG_DIR:-$HOME/vn_shared}"
PERIOD="${VN_SYSLOG_PERIOD_S:-1}"
MAX="${1:-0}"

case "$MAX" in
  ''|*[!0-9]*) echo "NOT STARTED. The number of lines must be a whole number. I got: $MAX"; exit 1 ;;
esac
if [ $# -gt 1 ]; then echo "NOT STARTED. Use:  bash ~/vn_shared/vn_syslog.sh   or   bash ~/vn_shared/vn_syslog.sh 300"; exit 1; fi
if [ ! -r "$ROOT/proc/stat" ] || [ ! -r "$ROOT/proc/meminfo" ]; then
  echo "NOT STARTED. Cannot read $ROOT/proc/stat and $ROOT/proc/meminfo."; exit 1
fi
if [ ! -d "$OUT_DIR" ]; then
  echo "NOT STARTED. The folder $OUT_DIR was not found."
  echo "This script is for the Jetson itself (a JETSON TAB), where ~/vn_shared is. In a robot tab that folder is ~/shared."
  exit 1
fi
OUT="$OUT_DIR/syslog_$(date +%Y%m%d_%H%M%S).csv"
if ! ( echo "time,t,cpu_pct,mem_used_gb" >"$OUT" ) 2>/dev/null; then echo "NOT STARTED. Cannot write $OUT"; exit 1; fi

sample() {   # $1 $2 = total and idle of the sample before. Prints: total idle cpu_pct mem_used_gb (- = not known)
  awk -v pt="$1" -v pi="$2" '
    $1 == "cpu" { for (i = 2; i <= 9 && i <= NF; i++) tot += $i; idle = $5 + $6 }   # idle and waiting for the disk
    $1 == "MemTotal:" { mt = $2 }
    $1 == "MemAvailable:" { ma = $2; have = 1 }
    END {
      cpu = "-"; mem = "-"
      if (pt != "" && tot - pt > 0) {
        c = 100 * (1 - (idle - pi) / (tot - pt))
        if (c < 0) c = 0
        if (c > 100) c = 100
        cpu = sprintf("%.1f", c)
      }
      if (mt > 0 && have) mem = sprintf("%.3f", (mt - ma) / 1048576)
      printf "%.0f %.0f %s %s\n", tot, idle, cpu, mem
    }' "$ROOT/proc/stat" "$ROOT/proc/meminfo" 2>/dev/null
}

N=0
finish() {
  echo
  echo "saved   $N lines: $OUT"
  echo "In a ROBOT TAB:  python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py --run"
  exit 0
}
trap finish INT TERM
echo "writing $OUT"
echo "one line a second: time, t, CPU percent (all cores), memory used in GB. Ctrl+C stops it."
read -r PT PI _ _ <<<"$(sample "" "")"
while :; do
  sleep "$PERIOD"
  read -r T I CPU MEM <<<"$(sample "$PT" "$PI")"
  [ "$CPU" = "-" ] && CPU=""
  [ "$MEM" = "-" ] && MEM=""
  LINE="$(date '+%Y-%m-%d %H:%M:%S,%s.%3N'),$CPU,$MEM"
  echo "$LINE" >>"$OUT"
  echo "$LINE"
  PT="$T"; PI="$I"
  N=$((N + 1))
  if [ "$MAX" -gt 0 ] && [ "$N" -ge "$MAX" ]; then finish; fi
done
