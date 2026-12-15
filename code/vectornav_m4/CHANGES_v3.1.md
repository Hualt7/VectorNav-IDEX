# VectorNav software v3.1 (package vectornav_m4), 22 Nov 2026

v3.1 = v3 plus Phase 2: after the WAYPOINT goal the robot goes on by itself, APPROACH (drives to the passage
entrance on the centre line), FIND_DOT (stands and looks for the red dot), PASSAGE (PID through the passage),
FINISHED (stopped before the surface with the dot). Nothing in v3.1 has run on the robot yet.

Offline tests: 387 passed, 2 skipped (v3: 371 passed, 2 skipped). The 2 skipped need the vn_teleop.py and scripts folder of the team pack next to the package (unchanged since v3).

## What is new

| Part | What it does |
|---|---|
| vn_passage (passage.py, passage_node.py) | Fits the two passage walls on each LiDAR scan and steers along their centre line with a PID (kp 6, ki 1, kd 0.5, error 0.25 m ahead of the body centre, 0.10 m/s). Sends on /vn/cmd_passage, never to the robot. Tells the planner approach_done, target_reached or walls_lost on /vn/passage_status. Log run_*_passage.csv (20 Hz while driving) |
| The map's guess (22 Nov) | The centre line through the taught ENTRANCE goal (or, without it, 1.00 m ahead of WAYPOINT, as taught on the LAB 1 sheet), seen from the AMCL pose. The LiDAR fit starts from it and must agree with it (0.12 m, 15 deg); while there is no fit the guess steers (in PASSAGE at half speed). Log column src_walls says which one steered |
| vn_dot (dot.py, dot_node.py) | Red mask, roundness 0.85 or more, size and height checks, 5 frames in a row. Topics /vn/dot_seen and /vn/dot. A red square beside the dot is not taken |
| Mission (mission.py, planner_node.py) | States APPROACH, HOLD (phase2_auto false), FIND_DOT, PASSAGE, FINISHED. No dot in dot_timeout_s: the robot stays out, goes back to the waypoint once, then stops ("DOT NOT FOUND") |
| Arbiter | In APPROACH and PASSAGE it takes the command from /vn/cmd_passage; every stop rule still applies |
| Camera guard | In Phase 2 the stop strip is the body half width (pass_cam_half_m), so the passage walls do not stop the robot |
| Low sensors | In Phase 2 only the centre sensor stops, at pass_low_stop_m 0.20 (5 cm inside the passage stop of 0.25) |
| run/vn_go.sh WAYPOINT, run/vn_phase2.sh | Phase 2 after the waypoint; vn_phase2.sh starts Phase 2 where the robot stands, `release` ends the hold |
| tools | sim_passage.py (offline passage simulator, box walls too), passage_check.py (PAS-01/03/04 numbers from a log), dot_count.py (DOT-01 counts) |

## Fixes made on 22 Nov, before the first robot run

1. **LiDAR offset.** lidar_x_from_axle_m was the M3 value 0.075. Since the chassis swap the LiDAR is 0.010 m
   ahead of the rear axle. New default -1 = work it out from rear_axle_x_m (URDF LiDAR x -0.0096 minus
   rear_axle_x_m): 0.010 m with the robot's own file. TAB 3 prints it: `LiDAR 0.010 m ahead of the axle`.
2. **Wall finder from offset or turned waypoints.** From 1 m away each inner wall face gives only about 3
   LiDAR points, so the first fit could lock on a room wall. It now starts from the map's guess (see above).
3. **Fits from the Phase 1 drive** ended the approach at once (a stale fit said "the walls start behind you").
   The walls are now fitted only from APPROACH on, and forgotten when an approach starts.
4. **One wall alone** is never a first fit, and never ends the approach.

## Simulator numbers (tools/sim_passage.py and the fake world of our nodes)

- 120 of 120 runs from waypoints up to 0.25 m beside the line or 15 deg turned, thin boards and 0.15 m thick
  box walls, ENTRANCE taught 0.03 to 0.04 m and 5 to 6 deg off, AMCL 0.02 to 0.04 m and 1 to 2 deg off:
  all through, no touch. The LiDAR fit steered on all but 4 of 31,000 steps; the guess only seeded it.
- Whole runs of our 7 nodes, waypoint to dot: at approach_done 0.003 m and 0.1 deg off the centre line at
  most; stop 0.21 to 0.22 m before the board (target 0.25 m: about 3 cm of reaction and roll; check
  against the LAB 1 roll numbers).
- PAS-01 (0.02 m off), PAS-03 (4 deg), PAS-04 (0.29 m passage, 0.03 m off): no touch, the bumper gap never
  smaller than at the start.

## Putting v3.1 on the robot

Exactly as v3 (CHANGES_v3.md, "Putting v3 on the robot"): keep the robot's m4_params.yaml, unzip, build, put
the file back, then `bash ~/vn_scripts/vn_add_settings.sh ~/shared/vectornav_m4_v3.1.zip`. It adds the Phase
2 settings the robot file lacks (lidar_x_from_axle_m -1.0 among them) and changes nothing else.

After LAB 1, from the tape numbers: camera_x_from_axle_m = C - F (rear wheel centres to the front, minus lens
to the front), and check body_front_m against C. The goals line needs ENTRANCE (taught with the front at
mark E) and WAYPOINT (rear axle over mark W), as on the LAB 1 sheet.

First run on the robot: TAB 3 with drive:=false, vn_go.sh WAYPOINT, and read the passage log: src_walls
must say lidar near the passage, width about 0.25.
