# VectorNav software v3.2 (package vectornav_m4), 25 Nov 2026

v3.2 = v3.1 plus two things. First, low_mode "full": when the low sensors stop the robot for something that is
not on the saved map, the robot marks it on its grid, backs up and plans a new path from where it stands
(report M5 section 4.5, test LOW-02). Second, the test tools for REQ-03 (CPU, memory, loop time), REQ-04 (cut
one data source while driving) and the low stop and low mark counts for LOW-03.
With low_mode "off" or "stop" the robot behaves exactly as in v3.1. Nothing in v3.2 has run on the robot yet.

Offline tests: 687 passed, 2 skipped (v3.1: 387 passed, 2 skipped). The 2 skipped need the vn_teleop.py and
scripts folder of the team pack next to the package (unchanged since v3). 300 tests are new:
test/test_low_marks_v32.py (166) and test/test_tools_v32.py (134). No old test was edited or deleted.

## What is new

| Part | What it does |
|---|---|
| Low sensor node, mode full (low.py, low_node.py) | With the saved map and the robot's place on it, each reading is judged: a mapped wall, or a new obstacle (under low_mark_max_m 0.50 m and no wall cell of the saved map inside the 15 degree beam within low_wall_match_m 0.05 m of the range). While a low stop holds and the planner state is DRIVING, a new obstacle seen 2 times in a row is marked: 3 points across the beam axis, 0.15 m wide, on /vn/obstacles with the source "low", and "low <distance>" on /vn/replan. Sent again every 1.0 s while the stop holds. A stop that lasts low_wall_hold_s 2.0 s on a mapped wall is marked too. One log row per mark (run_*_low.csv, why = "mark ...", mark_x, mark_y) |
| The stop itself | Unchanged. It is decided by the same lines as in v3.1 and never waits for the map, the pose or the planner. An error in the wall check is caught and only costs the mark |
| Grid (gridmap.py) | Low marks are kept for the whole run (until TAB 3 is started again). LiDAR marks still fade after 60 s |
| Mission (mission.py, planner_node.py) | After a low mark with a new cell: reverse straight until the low sensors read low_backup_clear_m 0.60 m or more, then plan from where the robot stands. If no path is found for 10 s the low marks are forgotten once per goal and the planner tries again. The limits are in the next section |
| LiDAR watch | Keeps the same low marks in its copy of the grid (mode full), and drops them when the planner says "forget_low" |
| Follower | Takes the longer reverse distance from /vn/backup_limit while it is fresh (0.5 s), never above the settings |
| Topic /vn/low_mode (new) | The low sensor node says the low_mode it was started with, with every status. The planner compares it with its own |
| scripts_v32/vn_cut.sh | REQ-04: stops ONE data source (lidar, camera, low, lowport) and writes the moment to ~/m4_logs/cuts.csv |
| scripts_v32/vn_syslog.sh | REQ-03: CPU and memory of the Jetson, one line a second, to ~/vn_shared/syslog_*.csv |
| tools/sys_summary.py, tools/loop_time.py | REQ-03: mean CPU and largest memory, and the steps of the 20 Hz loop, each with PASS or FAIL |
| tools/cut_delay.py | REQ-04: for each cut, the time until the arbiter held the robot and the reason it gave |
| tools/run_summary.py | Also counts low stops and low marks per goal (LOW-03 needs 0 and 0). The old lines are the same |
| scripts/vn_copy_logs.sh | Also takes cuts.csv and the syslog files of the sitting |

## Limits of low_mode full (what the robot does when the new route does not help)

1. **A mark needs a stop.** A reading between 0.25 m and 0.50 m alone is called "new" in the log but makes no
   mark and no new route. Only DRIVING marks: not Phase 2, not BACKING_UP, not WAIT.
2. **The reverse** ends when every low sensor that gives a reading reads 0.60 m or more (the report says the
   centre sensor; with the centre alone a box seen only by a side sensor would end the reverse at once). No
   echo counts as "far" only after it lasted 0.5 s. Hard ends: 0.60 m of distance (low_backup_max_m), 12 s,
   behind not clear (LiDAR), the centre sensor quiet or faulty for 0.5 s. No reverse at all when behind is
   not clear or the centre sensor gives no data: then the robot plans at once from where it stands.
3. **At most low_retry_max 3 reverses after low marks per goal.** And after a reverse that ran to its 0.60 m
   or 12 s limit with the sensors still reading close there is no further one for this goal. The screen says
   "the low sensors still read close after backing up 0.60 m ... Check the low sensors".
4. **A low stop that no reverse answers ends the run.** With a low mark already on the grid, a low stop that
   holds no_path_wait_s 10 s in DRIVING ends the run with NO_PATH and one loud line: "STOPPED: the low sensors
   held a stop for 10 s and there is no new route to try ... send the goal again". Without any low mark on the
   grid (no map or no pose in the low sensor node, quiet sensors) the robot waits as in mode stop.
5. **Forget once.** No path for 10 s: the low marks are forgotten, once per goal, never later than
   no_path_wait_s. A real obstacle is marked again when the robot meets it.
6. **Mixed modes.** The low sensor tab reads low_mode once, when it starts. TAB 3 reads it at every start.
   With low_mode stop or full, TAB 3 takes no goal while the low sensor tab runs in another mode, and says
   which tab to start again. With low_mode off or stop, TAB 3 and the LiDAR watch drop every "low" mark and
   every "low" replan request, so a low sensor tab left in full changes nothing.

7. **Only what the beams saw is marked.** One reading marks 0.15 m, three sensors about 0.25 m. The side of
   the body can pass over the part of a wide box that no beam saw. In the fake world a box up to 0.20 m wide
   on a straight part is passed with room (0.2 m), a 0.60 m wide one with 0.09 m, a 0.80 m wide one is
   touched, and a 0.30 m box met in a turn is touched. So LOW-02 uses a soft box about 0.10 m wide on a
   straight part, with a hand at the robot. Wide low things need a mark by hand or a wider box rule (not built).
8. **The wall check has about 0.03 m of room.** The 0.05 m band is measured to the centre of a 0.05 m wall
   cell. A pose that is 0.03 m off can call a wall straight ahead "new", and a stop there then gives a mark,
   a reverse and a new plan. Check: park square 0.30 m in front of a mapped wall for 10 s and read the class
   column of run_*_low.csv. Every line must say wall.
9. **A start with something 0.25 to 0.35 m ahead waits with no word from TAB 3** (between the stop line and
   the clear line nothing new happens). Before each goal read the LOW line of vn_ready.sh: all three ranges
   must be above 0.35 m.
10. **Reverse limit and clear distance are both 0.60 m.** After a stop very close to a box the reverse can
    end at its limit with the sensors a few mm under 0.60 m. The screen then says "Check the low sensors"
    and there is no further low reverse for this goal. Send the goal again.

## What changed after the review on 25 Nov, and why

1. **A close reading that moved with the robot** (the floor, a cable in front of a can, a stuck sensor) made
   the robot reverse 0.60 m again and again: 9 reverses, 5.4 m in the fake lab. Now limits 3 and 4 above:
   in the same fake run one reverse of 0.60 m after the mark, then the one 0.25 m reverse of v3.1 for a goal
   without a path, then NO_PATH 39 s after the goal. New setting low_retry_max.
2. **One lost echo ended the reverse** after 0.013 m, with the box still in front. Now no echo must last 0.5 s
   (low_stale_s) before it counts as "0.60 m or more". A real reading of 0.60 m or more ends it at once.
3. **Low sensor tab and TAB 3 in different modes.** Nothing checked it. With the tab left in full and TAB 3 on
   stop or off, the robot marked, planned again and reversed. Now limit 6 above, the new topic /vn/low_mode,
   a line in vn_low_start.sh, a LOWTAB line in vn_ready.sh when the two differ, and the reminder of
   vn_add_settings.sh says it too.
4. **The low sensor node kept the first /map it heard.** It outlives the map tab, so a map loaded later was
   ignored. Now every /map that differs (size, cell size, origin or walls) takes its place, with one line
   "NEW MAP ...". A map it cannot read leaves the one in use.
5. **The wait at a mark that is already on the grid had no end.** Now limit 4 above.
6. **Wall check at the beam edge.** A wall cell whose corner reached into the cone, but whose centre was more
   than half a cell outside, was missed. Now a wall cell counts when any part of it is inside the 15 degree
   cone (and its centre is within 0.05 m of the range, as before).
7. **Forget time.** With no_path_wait_s under low_forget_after_s in the robot's file the v3.1 rule ended the
   try first. Now the marks are forgotten after the smaller of the two.
8. **Fake world.** With the low sensors on, its touch check now reaches to the sensor faces (0.284 m ahead of
   the rear axle, not 0.195 m). The box run asserts the rest gap: 0.221 m in the fake world (LOW-01 asks for
   0.15 m or more; the fake robot stops at once, the real one rolls).
9. **vn_cut.sh** printed "OK ... the motor controller driver still run" without having seen one. Now it
   looks for the arbiter (lib/vectornav_m4/vn_arbiter) and the motor controller driver (controller|rrc, or
   VN_CUT_MOTOR) one by one, shows each with its command line before the Enter question, and gives an OK only
   for what it saw. "LOOK ... was not found before the cut, so it was NOT checked" for the other.
10. **vn_cut.sh blamed TAB 1 when ros2 was slow.** Now: "ros2 gave no answer in 10 s ... Try again", and when
    ros2 fails the first line of what it said.
11. **sys_summary.py --run** gave PASS when the logger covered a small part of the run. Now it prints the run
    length next to the covered length, and under 90 % it prints LOOK and "NOT JUDGED" (exit code 1). One
    single line is not judged either. A mean just above the limit is printed rounded up, so a FAIL line never
    shows the limit itself. loop_time.py does not judge fewer than 20 steps (1 s of the loop).
12. **The two new scripts are in scripts_v32/, not in scripts/.** An old test counts 12 helper scripts in the
    team pack and in the package, and old tests may not be edited. So scripts/ keeps the 12 scripts of v3.1,
    and the pack's scripts folder must hold the v3.2 copies of these 12. If the team would rather have 14 in
    scripts/, move the two files and change that one count line in test/test_teleop.py to 14.
13. **New tests for things no test noticed:** the planner backs up once for a mark that is sent again and
    again; marks need a fresh /vn/state; the logged cut moment is the moment of the signal (not the end of
    the program, not before Enter); a program that changed while the script waited at Enter is not cut;
    sys_summary.py ends with 1 when there is nothing to judge.
14. **Version.** package.xml and setup.py now say 3.2.0 (they said 0.1.0).

Not changed on purpose: the reverse still waits for all three sensors (limit 2 above). Report 4.5 point 4
should say "until the low sensors read 0.60 m or more, at most 0.60 m".

## New settings (params.py and config/m4_params.yaml, each with a `# v3.2:` comment)

| Setting | Default | Meaning |
|---|---|---|
| low_mark_max_m | 0.50 | a reading under this that no mapped wall explains is a new obstacle |
| low_wall_match_m | 0.05 | a wall cell inside the beam within this of the range = a mapped wall |
| low_beam_deg | 15.0 | beam of one sensor, for the wall check |
| low_mark_width_m | 0.15 | one mark is 3 points across the beam axis, this wide in total |
| low_backup_clear_m | 0.60 | after a low mark the robot reverses until the low sensors read this or more |
| low_backup_max_m | 0.60 | the low reverse never goes further than this |
| low_retry_max | 3 | reverses after a low mark per goal |
| low_wall_hold_s | 2.0 | a stop on a wall reading that lasts this long is marked too |
| low_forget_after_s | 10.0 | no path for this long (no_path_wait_s at most) = the low marks are forgotten, once per goal |

low_mode still defaults to "off". A robot file without the new lines works: every new setting has its default.
Fixed numbers in the tools (not settings): sys_summary.py needs 2 lines and with --run 90 % of the run,
loop_time.py needs 20 steps.

## Putting v3.2 on the robot, and how to start

Exactly as v3 (CHANGES_v3.md, "Putting v3 on the robot"): keep the robot's m4_params.yaml, unzip, build, put
the file back. Then, in a robot tab:

    cp ~/ros2_ws/src/vectornav_m4/scripts/*.sh ~/vn_scripts/
    cp ~/ros2_ws/src/vectornav_m4/scripts_v32/*.sh ~/vn_scripts/
    cp ~/vn_scripts/vn_syslog.sh ~/shared/
    bash ~/vn_scripts/vn_add_settings.sh ~/shared/vectornav_m4_v3.2.zip

The second line is new (the two new scripts have their own folder). The third puts the logger where the
Jetson sees it (~/shared in the container is ~/vn_shared on the Jetson). vn_add_settings.sh adds the 9 new
settings to the robot's file and changes nothing else. It does not change low_mode.

Which low_mode:

1. low_mode "stop" first: LOW-03 (the floor check: 5 runs with turns in front of walls, 0 low stops) and
   LOW-01. If the floor check shows floor echoes, do not go to full.
2. low_mode "full" only after the floor check passed. Change the one line in the robot's m4_params.yaml.
3. After every change of low_mode start BOTH again: the low sensor tab (Ctrl+C, then
   `bash ~/vn_scripts/vn_low_start.sh`) and TAB 3. `bash ~/vn_scripts/vn_ready.sh quick` shows a LOWTAB line
   when the low sensor tab still runs in the old mode, and TAB 3 drops the goal with the same words.
4. The low sensor tab starts after the map tab or before it: it takes the map when it comes.

First run in full: TAB 3 with drive:=false, send the goal, hold a box 0.20 m in front of the centre sensor
and read the low sensor tab: "LOW MARK: centre 0.20 m, new obstacle, marked at (x, y) ...". TAB 3 then says
"low mark at (x, y): 3 new cells, kept for the whole run".

## The new tools, with their command lines

REQ-04, cut one data source. Its own robot tab, while TAB 1, the low sensor tab and TAB 3 run:

    bash ~/vn_scripts/vn_cut.sh lidar --dry     look only. Do this first, every session, for each source
    bash ~/vn_scripts/vn_cut.sh lidar           the LiDAR driver (the program that sends /scan_raw)
    bash ~/vn_scripts/vn_cut.sh camera          the camera driver
    bash ~/vn_scripts/vn_cut.sh low             our low sensor node
    bash ~/vn_scripts/vn_cut.sh lowport         the USB port of the Arduino, the low sensor node keeps running
    VN_CUT_LIDAR='part of the program name' bash ~/vn_scripts/vn_cut.sh lidar --dry
    VN_CUT_MOTOR='part of its name' bash ~/vn_scripts/vn_cut.sh lidar --dry

In the dry run read the "watch" lines: the arbiter and the motor controller driver must both be there, with
command lines that are really these two programs. The script waits at "Press Enter to cut NOW": send the
goal, press Enter when the robot drives. `--now` cuts at once. Then, after Ctrl+C in TAB 3:

    python3 ~/ros2_ws/src/vectornav_m4/tools/cut_delay.py
    python3 ~/ros2_ws/src/vectornav_m4/tools/cut_delay.py run_20261129_101500

REQ-03, CPU and memory. On the Jetson itself (a Jetson tab, not the container), before the goal is sent:

    bash ~/vn_shared/vn_syslog.sh          until Ctrl+C
    bash ~/vn_shared/vn_syslog.sh 300      stops by itself after 300 lines

Then in a robot tab:

    python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py --run
    python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py --run run_20261125_101500
    python3 ~/ros2_ws/src/vectornav_m4/tools/sys_summary.py FILE.csv --from 10:15:30 --to 10:18:00
    python3 ~/ros2_ws/src/vectornav_m4/tools/loop_time.py
    python3 ~/ros2_ws/src/vectornav_m4/tools/loop_time.py run_20261125_101500 --all

LOW-03, low stops and low marks per goal, and the logs of the sitting:

    python3 ~/ros2_ws/src/vectornav_m4/tools/run_summary.py
    bash ~/vn_scripts/vn_copy_logs.sh lab2

The helper scripts are not listed in setup.py (as before): they get onto the robot with the copy lines above.
The two new scripts and the three new tools have their executable bit.

## What is tested only offline

All of it. Nothing of v3.2 ran on the robot or in ROS.

- The low sensors are a cone model (7 rays, 15 degrees) on a 0.05 m grid. No floor echoes, no noise, no soft
  or slanted surfaces, only the false readings a test types in.
- Fake ROS: one process, a fake clock, messages arrive at once and in order. No real DDS, no real TF timing.
  /vn/low_mode and the labels on /vn/obstacles were only sent between our own nodes on fake ROS.
- The pose in the fake world is exact. With a real AMCL error of a few cm the 0.05 m wall band will sometimes
  call a wall "new" and a box "wall".
- **The default route of the fake lab cannot be driven with the low sensors on.** In its U turn the right
  sensor reads a mapped wall at 0.23 m, under the 0.25 m stop line. Mode stop stands there for ever (this is
  the v3.1 robot). Mode full marks the wall after 2 s, backs up 0.07 m, gets a route through the same turn,
  stops again and ends with NO_PATH 22 s after the goal. So in the fake lab LOW-03 (0 low stops with turns in
  front of walls) fails. The cause is the planner's wall clearance against the low stop distance, not the
  marks. The real course may keep more distance. Check it in mode stop before full.
- vn_cut.sh ran against a fake ros2, a fake pgrep, stand-in processes and a made-up /sys. The real names of
  the LiDAR, camera and motor controller drivers are not known. The dry run on the robot is the check.
- vn_syslog.sh ran against made-up /proc files and once against the /proc of the test machine, not on the
  Jetson. vn_ready.sh, vn_low_start.sh and vn_add_settings.sh ran with a fake ros2.
- The motor controller has no time out. vn_cut.sh never stops the arbiter or the motor controller driver,
  but a person stays next to the robot, and the first cut of a session is done with the wheels off the floor.
