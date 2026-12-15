#!/usr/bin/env bash
# vn_copy_logs.sh : put the logs of this sitting and the maps into one dated folder and one zip, for the Mac.
#
#   bash ~/vn_scripts/vn_copy_logs.sh lab2          files from the last 12 hours
#   bash ~/vn_scripts/vn_copy_logs.sh lab2 30       files from the last 30 hours
#
# Run it after Ctrl+C in TAB 3, so the run logs are complete.
# The folder vn_out_<month day>_<time>_<label> holds:
#   m4_logs    every file of ~/m4_logs changed in that time, and the small helper files (drill log, START,
#              cuts.csv of vn_cut.sh)
#   maps       maps saved in that time, the newest map and the map TAB 2 used last, each with its pose file
#   m4_config  the settings files as they are now
#   syslog     the files of vn_syslog.sh (syslog_*.csv in ~/shared) changed in that time, when there are any
# The folder and its zip go to ~/shared (on the Jetson that is ~/vn_shared). Then it prints the Mac line.
# It only copies. It never deletes or moves a file, and it never moves the robot.
set -u
LOGS="${VN_LOGS:-$HOME/m4_logs}"
MAPS="${VN_MAPS:-/home/ubuntu/ros2_ws/src/slam/maps}"
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
SYSLOGS="${VN_SYSLOG_DIR:-$HOME/shared}"      # where the Jetson's vn_syslog.sh files show up in the container
LABEL="${1:-}"
HOURS="${2:-12}"

case "$LABEL" in
  ''|*[!A-Za-z0-9_-]*) echo "NOT COPIED. Give a short label: letters, numbers, _ and -. Example:  bash ~/vn_scripts/vn_copy_logs.sh lab2"; exit 1 ;;
esac
case "$HOURS" in
  ''|*[!0-9]*|0) echo "NOT COPIED. The hours must be a whole number, 1 or more. I got: $HOURS"; exit 1 ;;
esac
if [ -n "${VN_OUT:-}" ]; then BASE="$VN_OUT"
elif [ -d "$HOME/shared" ]; then BASE="$HOME/shared"
else BASE="$HOME/vn_out"; fi
NAME="vn_out_$(date +%m%d_%H%M)_$LABEL"
[ -e "$BASE/$NAME" ] || [ -e "$BASE/$NAME.zip" ] && NAME="${NAME}_$(date +%S)"
DEST="$BASE/$NAME"
mkdir -p "$DEST/m4_logs" "$DEST/maps" "$DEST/m4_config" || { echo "NOT COPIED. Cannot make $DEST"; exit 1; }
MIN=$((HOURS * 60))

if ps -eo args= 2>/dev/null | grep -q '[v]n_arbiter'; then
  echo "LOOK    TAB 3 still runs: its logs are not complete. Ctrl+C in TAB 3 first, then run this again."
fi

# logs: everything changed in that time, plus the small helper files whatever their age
if [ -d "$LOGS" ]; then
  find "$LOGS" -maxdepth 1 -type f -mmin "-$MIN" -exec cp -p {} "$DEST/m4_logs/" \;
  for f in vn_drill_log.txt vn_start_pose.txt vn_newest_map.txt vn_save_pose.txt vn_save_last.txt cuts.csv; do
    [ -f "$LOGS/$f" ] && cp -p "$LOGS/$f" "$DEST/m4_logs/"
  done
fi

# maps: one map = its .yaml, its picture and its pose file
copy_map() {   # $1 = map.yaml
  local y="$1" img
  [ -f "$y" ] || return 0
  cp -p "$y" "$DEST/maps/"
  img="$(sed -n -E 's/^image:[[:space:]]*//p' "$y" | head -n 1)"
  case "$img" in /*) ;; *) img="$(dirname "$y")/$img" ;; esac
  [ -f "$img" ] && cp -p "$img" "$DEST/maps/"
  [ -f "${y%.yaml}.pose.txt" ] && cp -p "${y%.yaml}.pose.txt" "$DEST/maps/"
  return 0
}
if [ -d "$MAPS" ]; then
  while IFS= read -r y; do copy_map "$y"; done < <(find "$MAPS" -maxdepth 1 -type f -name '*.yaml' -mmin "-$MIN")
  copy_map "$(ls -t "$MAPS"/*.yaml 2>/dev/null | head -n 1)"
fi
USED="$(sed -n -E 's/.* localize on ([^ ]+) start .*/\1/p' "$LOGS/vn_drill_log.txt" 2>/dev/null | tail -n 1)"
[ -n "$USED" ] && copy_map "$USED"

# settings as they are now (with the robot's own numbers and goals)
cp -p "$(dirname "$PARAMS")"/* "$DEST/m4_config/" 2>/dev/null

# CPU and memory files of the Jetson (vn_syslog.sh) from that time. Their folder is made only when there are some.
NS=0
if [ -d "$SYSLOGS" ]; then
  while IFS= read -r f; do
    mkdir -p "$DEST/syslog" && cp -p "$f" "$DEST/syslog/" && NS=$((NS + 1))
  done < <(find "$SYSLOGS" -maxdepth 1 -type f -name 'syslog_*.csv' -mmin "-$MIN")
fi

NL="$(find "$DEST/m4_logs" -type f | wc -l)"
NM="$(find "$DEST/maps" -type f -name '*.yaml' | wc -l)"
NC="$(find "$DEST/m4_config" -type f | wc -l)"
{
  echo "label   $LABEL"
  echo "made    $(date '+%Y-%m-%d %H:%M:%S') (robot clock, it may be wrong)"
  echo "window  files changed in the last $HOURS hours"
  echo "logs    $NL files from $LOGS"
  echo "maps    $NM maps from $MAPS"
  echo "config  $NC files from $(dirname "$PARAMS")"
  [ "$NS" -gt 0 ] && echo "syslog  $NS files from $SYSLOGS"
} >"$DEST/CONTENTS.txt"
if ! ( cd "$BASE" && python3 -m zipfile -c "$NAME.zip" "$NAME" ); then
  echo "NOT ZIPPED. The folder is there: $DEST"; exit 1
fi
cat "$DEST/CONTENTS.txt"
echo "zip     $BASE/$NAME.zip, $(du -h "$BASE/$NAME.zip" | cut -f1)"
[ "$NL" -gt 0 ] || echo "LOOK    no log file in that time. Give more hours, for example:  bash ~/vn_scripts/vn_copy_logs.sh $LABEL 30"
if [ "$BASE" = "$HOME/shared" ]; then
  echo "In a MAC TAB (not a robot tab):"
  echo "  scp ${VN_JETSON:-husainvectornav@JETSON_ADDRESS}:vn_shared/$NAME.zip ~/Desktop/"
else
  echo "In a JETSON TAB, then a MAC TAB:"
  echo "  docker cp MentorPi:$BASE/$NAME.zip ~/"
  echo "  scp ${VN_JETSON:-husainvectornav@JETSON_ADDRESS}:$NAME.zip ~/Desktop/"
fi
echo "COPIED  $NAME"
