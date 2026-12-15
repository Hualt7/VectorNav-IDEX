#!/usr/bin/env bash
# vn_cut.sh : stop ONE data source while the robot drives and write down the moment (test REQ-04, lost data).
#
#   bash ~/vn_scripts/vn_cut.sh lidar --dry    only show what would be stopped. Do this first, every session.
#   bash ~/vn_scripts/vn_cut.sh lidar          the LiDAR driver (the program that sends /scan_raw)
#   bash ~/vn_scripts/vn_cut.sh camera         the camera driver (the program that sends the depth picture)
#   bash ~/vn_scripts/vn_cut.sh low            our low sensor node
#   bash ~/vn_scripts/vn_cut.sh lowport        the Arduino's USB port goes away, the low sensor node keeps running
#   add --now to cut at once, without the Enter question
#
# Its own ROBOT TAB (inside the container). The script finds the one program, shows it and waits.
# Press Enter while the robot drives: that moment is the cut. It is printed and added to ~/m4_logs/cuts.csv
# as clock time with milliseconds and as t, seconds since 1970, the clock of column t in the run logs.
# The stop delay is the time from t to the first held row of the arbiter log (why is not follow).
#
# How the program is found: lidar and camera by the node that sends the topic (ros2 topic info -v), then
# the one process with that node name. low by its file name. If that finds nothing, give your own pattern
# (as for pgrep -f) and look again with --dry:
#   VN_CUT_LIDAR='ldlidar' bash ~/vn_scripts/vn_cut.sh lidar --dry      also VN_CUT_CAMERA and VN_CUT_LOW
# VN_CUT_SIGNAL is INT (default, like Ctrl+C), TERM or KILL. It goes to that one process id, never to a group.
# lowport writes 0 to the "authorized" file of the USB device 2341:0058 (VN_CUT_USB_ID) and prints the line
# that brings it back. If the file cannot be written, the plug is pulled by hand and Enter gives the time.
#
# SAFETY. The motor controller has no time out: the wheels keep the last command until a zero comes.
# So this script never stops the arbiter, the motor controller driver (controller, rrc), the planner, the
# follower or a whole launch, and it refuses when the pattern fits no program or more than one.
# Before the cut it shows the arbiter and the motor controller driver it found, each with its command line.
# After the cut it checks that they still run. A part it did not find is named and gets no OK.
# The motor controller driver is looked for as "controller|rrc". If yours has another name:
#   VN_CUT_MOTOR='part of its name' bash ~/vn_scripts/vn_cut.sh lidar --dry
# A person stays next to the robot. Do the first cut of a session with the wheels off the floor.
# To get the source back its tab is started again: the script says which.
set -u
export LC_ALL=C
LOGS="${VN_LOGS:-$HOME/m4_logs}"
PARAMS="${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}"
SYS="${VN_SYS:-/sys}"
SIG="$(printf '%s' "${VN_CUT_SIGNAL:-INT}" | tr '[:lower:]' '[:upper:]')"
WAIT_S="${VN_CUT_WAIT_S:-3}"            # how long the program may take to end
CHECK_S="${VN_CUT_CHECK_S:-1}"          # then this long until the arbiter and the motor driver are checked
USB_ID="$(printf '%s' "${VN_CUT_USB_ID:-2341:0058}" | tr '[:upper:]' '[:lower:]')"
# never stopped by this script: in any letter case, anywhere in the command line
PROTECT='arbiter|controller|rrc|planner|follower|ros2 launch|[.]launch[.](py|xml|yaml)'
ARBITER='lib/vectornav_m4/vn_arbiter'   # our arbiter, by its file name. Looked at again after a cut
MOTORPAT="${VN_CUT_MOTOR:-controller|rrc}"      # the motor controller driver, looked at again after a cut
ROS_S="${VN_CUT_ROS_S:-10}"             # how long ros2 may take to answer
USB_KEEP=' 1a86:55d4 1a86:7523 '        # motor controller and LiDAR adapter: never switched off
NUM='^[0-9]+([.][0-9]+)?$'

WHAT=""; DRY=0; NOW=0; BAD=0
for a in "$@"; do
  case "$a" in
    --dry) DRY=1 ;;
    --now) NOW=1 ;;
    lidar|camera|low|lowport) if [ -z "$WHAT" ]; then WHAT="$a"; else BAD=1; fi ;;
    *) BAD=1 ;;
  esac
done
if [ "$BAD" = "1" ] || [ -z "$WHAT" ]; then
  echo "NOT CUT. Give ONE source: lidar, camera, low or lowport. With --dry it only looks. Example:"
  echo "  bash ~/vn_scripts/vn_cut.sh lidar --dry"; exit 1
fi
case "$SIG" in
  INT|TERM|KILL) ;;
  *) echo "NOT CUT. VN_CUT_SIGNAL must be INT, TERM or KILL. I got: $SIG"; exit 1 ;;
esac
[[ "$WAIT_S" =~ $NUM ]] || WAIT_S=3
[[ "$CHECK_S" =~ $NUM ]] || CHECK_S=1
[[ "$ROS_S" =~ $NUM ]] || ROS_S=10

now() {     # seconds since 1970 with milliseconds: the clock of column t in the run logs
  if [ -n "${EPOCHREALTIME:-}" ]; then echo "${EPOCHREALTIME%???}"; else date +%s.%3N; fi
}
wall() {    # $1 = such a time. The same moment as clock time.
  date -d "@$1" '+%Y-%m-%d %H:%M:%S.%3N' 2>/dev/null || date '+%Y-%m-%d %H:%M:%S'
}
alive() {   # $1 = process id. Ended but not yet collected by its parent counts as gone.
  local s
  kill -0 "$1" 2>/dev/null || return 1
  s="$(cat "/proc/$1/stat" 2>/dev/null)" || return 0
  s="${s##*) }"
  [ "${s%% *}" != "Z" ]
}
gone_within() {   # $1 = process id, $2 = seconds. 0 when it is gone in that time. Looks every 0.05 s.
  local n=0 max
  max="$(awk -v s="$2" 'BEGIN { printf "%d", s / 0.05 + 0.5 }')"
  while alive "$1"; do
    [ "$n" -ge "$max" ] && return 1
    sleep 0.05; n=$((n + 1))
  done
  return 0
}
log_cut() {   # $1 t, $2 source, $3 how, $4 target, $5 gone_s, $6 result, $7 what. One line in cuts.csv.
  local f="$LOGS/cuts.csv" w
  w="$(wall "$1")"
  mkdir -p "$LOGS" 2>/dev/null
  if [ ! -s "$f" ]; then ( echo "wall,t,source,how,target,gone_s,result,what" >"$f" ) 2>/dev/null; fi
  if ( printf '%s,%s,%s,%s,%s,%s,%s,"%s"\n' "$w" "$1" "$2" "$3" "$4" "$5" "$6" "${7//\"/\"\"}" >>"$f" ) 2>/dev/null; then
    echo "logged  $f"
  else
    echo "LOOK    could not write $f. Write the time above on paper."
  fi
  ( echo "$w cut $2: $3, $4, $6" >>"$LOGS/vn_drill_log.txt" ) 2>/dev/null
}
ask_enter() {   # waits for Enter. No Enter (closed input) = no cut.
  if ! IFS= read -r _; then echo "NOT CUT. No Enter came. Nothing was stopped, nothing was logged."; exit 1; fi
}
readf() {     # $1 = a small file: its text without spaces and line ends. Nothing when it is not a file.
  [ -f "$1" ] && tr -d '[:space:]' <"$1" 2>/dev/null
}
usb_name() {  # $1 = USB device folder: the product name the board gives
  if [ -f "$1/product" ]; then tr -d '\n' <"$1/product" 2>/dev/null; else printf 'no name'; fi
}
why_protected() {
  echo "The motor controller has no time out, the wheels keep the last command. So this script never stops"
  echo "the arbiter, the motor controller driver (controller, rrc), the planner, the follower or a launch."
}

# ---------------------------------------------------------------- lowport: the Arduino's USB port
if [ "$WHAT" = "lowport" ]; then
  if ! [[ "$USB_ID" =~ ^[0-9a-f]{4}:[0-9a-f]{4}$ ]]; then
    echo "NOT CUT. VN_CUT_USB_ID must look like 2341:0058. I got: $USB_ID"; exit 1
  fi
  case "$USB_KEEP" in *" $USB_ID "*)
    echo "NOT CUT. $USB_ID is the motor controller or the LiDAR adapter, not the Arduino."; why_protected; exit 1 ;;
  esac
  echo "source  lowport (the USB port of the Arduino, id $USB_ID)"
  DEVS=""; ND=0
  for d in "$SYS"/bus/usb/devices/*; do
    [ -f "$d/idVendor" ] && [ -f "$d/idProduct" ] || continue
    id="$(printf '%s:%s' "$(readf "$d/idVendor")" "$(readf "$d/idProduct")" | tr '[:upper:]' '[:lower:]')"
    if [ "$id" = "$USB_ID" ]; then DEVS="$DEVS$d"$'\n'; ND=$((ND + 1)); fi
  done
  if [ "$ND" = "0" ]; then
    echo "NOT CUT. No USB device $USB_ID under $SYS/bus/usb/devices. Is the Arduino plugged in?"
    echo "Another board: VN_CUT_USB_ID=vendor:product (the two numbers of lsusb)."; exit 1
  fi
  if [ "$ND" != "1" ]; then
    echo "NOT CUT. $ND USB devices have the id $USB_ID, it must be one:"; printf '%s' "$DEVS" | sed 's/^/  /'; exit 1
  fi
  DEV="${DEVS%$'\n'}"
  AUTH="$DEV/authorized"
  if [ "$(readf "$DEV/bDeviceClass")" = "09" ]; then
    echo "NOT CUT. $DEV is a USB hub. Switching it off would take other devices with it."; exit 1
  fi
  BACK="echo 1 > $AUTH"
  echo "found   USB device $(basename "$DEV") ($(usb_name "$DEV")): $DEV"
  STATE="$(readf "$AUTH")"
  if [ "$STATE" = "0" ]; then
    echo "NOT CUT. This port is already switched off. To bring it back:"; echo "  $BACK"; exit 1
  fi
  BYHAND=0
  if [ ! -f "$AUTH" ] || [ ! -w "$AUTH" ]; then BYHAND=1; fi
  if [ "$DRY" = "1" ]; then
    if [ "$BYHAND" = "1" ]; then
      echo "DRY RUN. $AUTH cannot be written from here, so this cut is done by hand:"
      echo "        the script asks you to pull the Micro-USB plug of the Arduino and press Enter at the same moment."
    else
      echo "DRY RUN. Would write 0 to $AUTH and to nothing else."
      echo "back    $BACK"
    fi
    echo "Nothing was changed, nothing was logged."; exit 0
  fi
  HOW="usb off"; RES="port off"
  if [ "$BYHAND" = "0" ]; then
    if [ "$NOW" != "1" ]; then echo "Press Enter to cut NOW. Ctrl+C = no cut."; ask_enter; fi
    T0="$(now)"
    if ! ( echo 0 >"$AUTH" ) 2>/dev/null || [ "$(readf "$AUTH")" != "0" ]; then
      echo "LOOK    writing 0 to $AUTH did not work."; BYHAND=1
    fi
  fi
  if [ "$BYHAND" = "1" ]; then
    echo "The port cannot be switched off from here ($AUTH cannot be written)."
    echo "By hand: hold the Micro-USB plug of the Arduino. Pull it and press Enter at the same moment."
    ask_enter
    T0="$(now)"; HOW="plug by hand"; RES="by hand"
  fi
  echo "CUT     lowport at $(wall "$T0"), t = $T0 ($HOW, USB device $(basename "$DEV"))"
  log_cut "$T0" lowport "$HOW" "usb $(basename "$DEV")" "" "$RES" "$USB_ID $(usb_name "$DEV")"
  echo "The low sensor tab must now say: LOW STOP: no data. The arbiter log names the stop: low."
  echo "Read the delay: the first row of the arbiter log after t = $T0 where why is not follow."
  if [ "$HOW" = "usb off" ]; then echo "To get the port back, this one line:"; echo "  $BACK"
  else echo "To get the port back: push the plug in again."; fi
  echo "Then wait for LOW CLEAR in the low sensor tab. If it does not come: Ctrl+C there and"
  echo "  bash ~/vn_scripts/vn_low_start.sh"
  exit 0
fi

# ---------------------------------------------------------------- lidar, camera, low: one program
setting() {   # $1 = name: its value in the settings file, without quotes and comment
  sed -n -E "s/^[[:space:]]*$1:[[:space:]]*\"?([^\"#[:space:]]*)\"?.*/\1/p" "$PARAMS" 2>/dev/null | head -n 1
}
matches() {   # $1 = pattern: "pid command line" of every program that fits. This script is left out.
  pgrep -af -- "$1" 2>/dev/null | grep -v 'vn_cut[.]sh'
}
hint() {      # how to give a pattern by hand, and the programs that look like the one we want
  local like
  echo "Give the pattern yourself and look again with --dry, for example:"
  echo "  $VAR='part of the program name' bash ~/vn_scripts/vn_cut.sh $WHAT --dry"
  like="$(matches "$LIKE" | grep -v -i -E "$PROTECT" | head -n 8)"
  if [ -n "$like" ]; then
    echo "Programs that look like it (process id, command line):"
    printf '%s\n' "$like" | cut -c1-200 | sed 's/^/  /'
  fi
}
case "$WHAT" in
  lidar)
    LABEL="LiDAR driver"; VAR=VN_CUT_LIDAR; PAT="${VN_CUT_LIDAR:-}"; LIKE='lidar|laser|scan'
    TOPIC="$(setting scan_topic)"; TOPIC="${TOPIC:-/scan_raw}"
    BACKTXT="stop TAB 3 (Ctrl+C), then start the drivers tab again (TAB 1: Ctrl+C, wait for the prompt, start it)." ;;
  camera)
    LABEL="camera driver"; VAR=VN_CUT_CAMERA; PAT="${VN_CUT_CAMERA:-}"; LIKE='camera|depth'
    TOPIC="$(setting depth_topic)"; TOPIC="${TOPIC:-/ascamera/camera_publisher/depth0/image_raw}"
    BACKTXT="stop TAB 3 (Ctrl+C), then start the drivers tab again (TAB 1: Ctrl+C, wait for the prompt, start it)." ;;
  low)
    LABEL="low sensor node"; VAR=VN_CUT_LOW; PAT="${VN_CUT_LOW:-}"; LIKE='vn_low'; TOPIC=""
    BACKTXT="in the low sensor tab:  bash ~/vn_scripts/vn_low_start.sh  (its self test runs again)." ;;
esac
FROM="from $VAR"
if [ -z "$PAT" ] && [ "$WHAT" = "low" ]; then
  PAT='lib/vectornav_m4/vn_low_sensors'; FROM="our node, by its file name"
elif [ -z "$PAT" ]; then
  if ! command -v ros2 >/dev/null 2>&1; then
    echo "NOT CUT. ros2 was not found. Run this in a ROBOT TAB (inside the container)."; exit 1
  fi
  INFO="$(timeout "$ROS_S" ros2 topic info -v "$TOPIC" 2>&1)"; IRC=$?
  if [ "$IRC" = "124" ]; then
    echo "NOT CUT. ros2 gave no answer in $ROS_S s (ros2 topic info -v $TOPIC). Nothing was stopped. Try again."
    hint; exit 1
  fi
  if [ "$IRC" != "0" ] && ! printf '%s' "$INFO" | grep -q -i 'unknown topic'; then
    echo "NOT CUT. ros2 topic info -v $TOPIC did not work (exit $IRC). Nothing was stopped. ros2 said:"
    printf '%s\n' "$INFO" | grep -m 1 '[^[:space:]]' | cut -c1-200 | sed 's/^/  /'
    hint; exit 1
  fi
  SENDERS="$(printf '%s\n' "$INFO" \
             | awk '/^Node name:/ { n = $3 } /^Endpoint type: PUBLISHER/ { print n }' | sort -u)"
  NS="$(printf '%s\n' "$SENDERS" | grep -c '[A-Za-z0-9_]')"
  if [ "$NS" = "0" ]; then
    echo "NOT CUT. Nobody sends $TOPIC. Is the drivers tab (TAB 1) running? Was it cut already?"; hint; exit 1
  fi
  if [ "$NS" != "1" ]; then
    echo "NOT CUT. $NS nodes send $TOPIC, it must be one: $(printf '%s' "$SENDERS" | tr '\n' ' ')"; hint; exit 1
  fi
  NODE="$SENDERS"
  if ! [[ "$NODE" =~ ^[A-Za-z][A-Za-z0-9_]*$ ]]; then
    echo "NOT CUT. The sender of $TOPIC has no name I can use ($NODE). Wait 5 s and try again."; hint; exit 1
  fi
  PAT="(__node:=|/)$NODE( |\$)"; FROM="node $NODE sends $TOPIC"
fi
echo "source  $WHAT ($LABEL)"
echo "pattern $PAT   ($FROM)"
if printf '%s' "$PAT" | grep -q -i -E "$PROTECT"; then
  echo "NOT CUT. This pattern names a protected program."; why_protected; exit 1
fi
FOUND="$(matches "$PAT")"
N="$(printf '%s\n' "$FOUND" | grep -c '^[[:space:]]*[0-9]')"
if [ "$N" = "0" ]; then
  echo "NOT CUT. No running program fits this pattern. Nothing was stopped."
  [ "$WHAT" = "low" ] && echo "Is the low sensor tab running (bash ~/vn_scripts/vn_low_start.sh)?"
  hint; exit 1
fi
HELD="$(printf '%s\n' "$FOUND" | grep -i -E "$PROTECT")"
if [ -n "$HELD" ]; then
  echo "NOT CUT. The pattern fits a protected program. Nothing was stopped."
  printf '%s\n' "$HELD" | cut -c1-200 | sed 's/^/  /'
  why_protected; exit 1
fi
if [ "$WHAT" != "low" ] && printf '%s\n' "$FOUND" | grep -q 'vectornav_m4'; then
  echo "NOT CUT. The pattern fits one of our own nodes, not a driver. Nothing was stopped."
  printf '%s\n' "$FOUND" | cut -c1-200 | sed 's/^/  /'; hint; exit 1
fi
if [ "$WHAT" = "low" ] && printf '%s\n' "$FOUND" | grep -q -v 'vn_low_sensors'; then
  echo "NOT CUT. The pattern fits a program that is not vn_low_sensors. Nothing was stopped."
  printf '%s\n' "$FOUND" | cut -c1-200 | sed 's/^/  /'; exit 1
fi
if [ "$N" != "1" ]; then
  echo "NOT CUT. $N programs fit this pattern, it must be exactly one. Nothing was stopped."
  printf '%s\n' "$FOUND" | cut -c1-200 | sed 's/^/  /'
  [ "$WHAT" = "low" ] && echo "Two low sensor nodes? Stop every low sensor tab, then start one."
  hint; exit 1
fi
read -r PID CMD <<<"$FOUND"
if ! [[ "$PID" =~ ^[0-9]+$ ]] || [ "$PID" -le 1 ] || [ "$PID" = "$$" ] || [ "$PID" = "$PPID" ]; then
  echo "NOT CUT. Not a process id I may signal: $PID"; exit 1
fi
if ! alive "$PID"; then echo "NOT CUT. Process $PID is already gone."; exit 1; fi
SNAP="$(tr '\0' ' ' <"/proc/$PID/cmdline" 2>/dev/null)"
# the two programs that must keep running, looked for one by one
pids() { awk '$1 ~ /^[0-9]+$/ { printf "%s ", $1 }'; }
SEEN_A="$(matches "$ARBITER")"
SEEN_M="$(matches "$MOTORPAT" | grep -v -F -- "$ARBITER")"
PA="$(printf '%s\n' "$SEEN_A" | pids)"
PM="$(printf '%s\n' "$SEEN_M" | pids)"
echo "found   process $PID: $(printf '%s' "$CMD" | cut -c1-200)"
if [ -n "$PA" ]; then printf '%s\n' "$SEEN_A" | cut -c1-200 | sed 's/^/watch   arbiter: process /'
else echo "LOOK    no arbiter in the process list ($ARBITER). I cannot watch it."; fi
if [ -n "$PM" ]; then printf '%s\n' "$SEEN_M" | cut -c1-200 | sed 's/^/watch   motor controller driver: process /'
else
  echo "LOOK    no motor controller driver found (pattern $MOTORPAT). I cannot watch it."
  echo "        If it runs under another name:  VN_CUT_MOTOR='part of its name' bash ~/vn_scripts/vn_cut.sh $WHAT --dry"
fi

if [ "$DRY" = "1" ]; then
  echo "DRY RUN. Would send $SIG to process $PID and to nothing else."
  echo "back    $BACKTXT"
  echo "Nothing was stopped, nothing was logged."; exit 0
fi
if [ "$NOW" != "1" ]; then
  echo "Press Enter to cut NOW. Ctrl+C = no cut."
  ask_enter
  if ! alive "$PID" || [ "$(tr '\0' ' ' <"/proc/$PID/cmdline" 2>/dev/null)" != "$SNAP" ]; then
    echo "NOT CUT. Process $PID changed while I waited. Nothing was stopped. Run this again."; exit 1
  fi
fi
T0="$(now)"
if ! kill -s "$SIG" "$PID" 2>/dev/null; then
  echo "NOT CUT. The signal could not be sent to process $PID (gone, or not allowed). Nothing was logged."; exit 1
fi
RC=0
if gone_within "$PID" "$WAIT_S"; then
  GONE="$(awk -v a="$T0" -v b="$(now)" 'BEGIN { printf "%.2f", b - a }')"; RES="stopped"
else
  GONE=""; RES="still running"; RC=1
fi
echo "CUT     $WHAT at $(wall "$T0"), t = $T0 ($SIG to process $PID)"
if [ "$RES" = "stopped" ]; then
  echo "gone    the program ended within $GONE s"
else
  echo "LOOK    process $PID still runs $WAIT_S s after $SIG: its data may still come. This cut does not count."
  echo "        Try again with a harder signal:  VN_CUT_SIGNAL=TERM bash ~/vn_scripts/vn_cut.sh $WHAT   (or KILL)"
fi
log_cut "$T0" "$WHAT" "$SIG" "pid $PID" "$GONE" "$RES" "$CMD"
sleep "$CHECK_S"
LOST=""
for p in $PA $PM; do alive "$p" || LOST="$LOST $p"; done
if [ -n "$LOST" ]; then
  echo "DANGER  the arbiter or the motor controller driver ended too (process$LOST)."
  echo "DANGER  The wheels may keep their last command. LIFT THE ROBOT or switch it off NOW."
  ( echo "$(wall "$(now)") cut $WHAT: DANGER, process$LOST ended too" >>"$LOGS/vn_drill_log.txt" ) 2>/dev/null
  RC=1
else
  # an OK only for what was seen before the cut
  if [ -n "$PA" ] && [ -n "$PM" ]; then echo "OK      the arbiter and the motor controller driver still run."
  elif [ -n "$PA" ]; then echo "OK      the arbiter still runs."
  elif [ -n "$PM" ]; then echo "OK      the motor controller driver still runs."; fi
  if [ -z "$PA" ]; then echo "LOOK    the arbiter was not found before the cut, so it was NOT checked."; fi
  if [ -z "$PM" ]; then
    echo "LOOK    the motor controller driver was not found before the cut, so it was NOT checked. Look at the wheels."
  fi
fi
echo "Read the delay: the first row of the arbiter log after t = $T0 where why is not follow."
echo "To get it back: $BACKTXT"
exit "$RC"
