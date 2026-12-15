"""Every M4 setting in one place. The yaml in config/ overrides these."""
from dataclasses import dataclass


@dataclass
class Params:
    # robot (measured in M3 unless noted)
    wheelbase_cmd_m: float = 0.145   # Hiwonder turns angular.z into a servo angle with this
    rear_axle_x_m: float = -0.085    # rear axle in base_footprint: URDF lidar x (-0.0096) minus our measured 0.075
    body_rear_m: float = 0.045       # body behind the rear axle (sim model)
    body_front_m: float = 0.195      # body ahead of the rear axle
    body_half_width_m: float = 0.095 # measure on the robot
    margin_m: float = 0.05           # extra space kept around the body
    # driving
    speed_mps: float = 0.15          # the slow speed: near obstacles, curves, the goal, and backing up
    cruise_mps: float = 0.15         # forward speed on a nearly straight path far from the goal; = speed_mps is off
    cruise_straight_m: float = 0.8   # this much path ahead must be nearly straight for cruise
    cruise_kappa_max: float = 0.8    # nearly straight: path curvature 1/m at or below this (R 1.25 m)
    cruise_goal_m: float = 0.8       # no cruise this close to the goal
    accel_mps2: float = 0.3          # forward speed above speed_mps rises at most this fast; it drops at once
    max_steer_deg: float = 28.0      # measured R 0.39 m here (Hiwonder clamps at 29)
    curvature_gain: float = 0.70     # real turn / commanded turn, M3 circle test at 28 deg
    steer_trim_deg: float = 0.0      # added to every steering command; +0.9 = servo centre sits 0.9 deg right (T1, 2 Nov)
    steer_table: str = '10:1.05,20:0.65,28:0.40'  # measured 2 Nov: commanded deg : real turning radius m; '' = use curvature_gain
    # planner (Hybrid A*)
    plan_radius_m: float = 0.45      # tightest turn the planner may use, above the real 0.39
    step_m: float = 0.15             # arc length of one move
    heading_bins: int = 72           # 5 deg
    soft_clear_m: float = 0.35       # path is pushed away from walls closer than this
    w_soft: float = 1.0              # extra cost per metre driven right at the inflation edge
    w_turn: float = 0.05             # +5% cost for a turning move
    w_switch: float = 0.02           # cost for each step of steering change
    heuristic_weight: float = 1.2
    dubins_every: int = 10           # try a Dubins curve to the goal every N moves
    dubins_max_m: float = 2.5        # only when the goal is this close
    goal_tol_m: float = 0.10
    goal_heading_tol_deg: float = 180.0  # 180 = any heading
    plan_time_limit_s: float = 3.0
    start_relax_m: float = 0.30      # first part of a replan may pass closer (robot already stopped near something)
    occupied_thresh: int = 65
    unknown_is_obstacle: bool = True
    # follower (pure pursuit)
    lookahead_m: float = 0.35
    goal_stop_m: float = 0.08
    off_path_m: float = 0.30         # this far from the path = ask for a new plan
    # lidar watch
    watch_map_tol_m: float = 0.10    # points this close to a saved wall are the wall
    watch_path_half_m: float = 0.18  # points this close to the path block it (the code uses watch_half_m below)
    watch_ahead_m: float = 1.20
    watch_min_points: int = 4
    watch_scans: int = 2
    range_min_m: float = 0.15        # ignore our own cables and mount
    range_max_m: float = 3.0
    mark_keep_s: float = 60.0
    rear_clear_m: float = 0.35       # space needed behind the body before reversing
    watch_slow_m: float = 0.80       # new points on the path closer than this (along it from the rear axle) = slow
    # depth camera
    cam_height_m: float = 0.113
    cam_pitch_deg: float = 0.0       # + = tilted down
    cam_half_width_m: float = 0.13   # the code uses cam_half_m below
    cam_h_min_m: float = 0.02        # ignore the floor
    cam_h_max_m: float = 0.30
    cam_stop_m: float = 0.25
    cam_release_m: float = 0.35
    cam_release_s: float = 1.0
    cam_min_pixels: int = 200        # full-resolution pixels
    cam_min_valid_frac: float = 0.10     # 2 Nov: a normal lab view gives only ~0.23 on the Aurora 930 (floor and far walls read 0)
    cam_image_timeout_s: float = 1.0     # 2 Nov: camera pauses up to 0.5 s at ~10 Hz. Package yaml 2.5 (16 Nov audit a)
    cam_slow_m: float = 0.60         # /vn/camera_near: something in the stop strip closer, or no clear view
    cam_retry_s: float = 5.0         # a camera stop that holds this long while driving: back up and plan again
    cam_retry_max: int = 3           # back ups per goal, then stop and report; 0 = wait where it stopped
    cam_mark_max_m: float = 0.60     # v2 only: since v3 the camera sends no marks (16 Nov audit d)
    cam_stride: int = 2              # use every 2nd row and column
    # recovery
    backup_m: float = 0.25
    backup_trigger_m: float = 0.40   # new obstacle this close ahead = reverse before replanning
    no_path_retry_s: float = 2.0
    no_path_wait_s: float = 10.0
    # start check when a goal is taken (only a warning, never a stop)
    loc_fit_min: float = 0.70        # share of LiDAR points within watch_map_tol_m of a map wall; less = warn. 0 = off
    # arbiter
    follow_timeout_s: float = 0.5
    rate_hz: float = 20.0
    near_timeout_s: float = 0.3      # a near flag older than this (or never sent) counts as near: speed_mps at most.
                                     # Well under the 1.0 s stops, so lost data slows cruise before it stops (REQ-04)
    # stale = stop
    pose_max_age_s: float = 0.5      # a place on the map older than this is not used (0 = no check)
    state_timeout_s: float = 1.0     # planner quiet for this long while driving = stop
    watch_timeout_s: float = 1.0     # LiDAR watch quiet for this long = stop, forward and back
    goal_hold_s: float = 5.0         # a goal this soon after the planner starts is dropped (an old goal still waiting)
    # low obstacle sensors (v3): three HC-SR04 on an Arduino Nano Every, node vn_low_sensors
    low_port: str = '/dev/vn_low'    # missing = the one Arduino Nano Every (USB vendor 2341). Nothing else is opened
    low_mode: str = 'off'            # off: the arbiter ignores the low flags. stop: stop only. full: stop, mark, replan
    low_x_m: float = 0.199           # sensor faces in base_footprint (plate X 137 mm, base_footprint at -62 mm)
    low_y_m: float = 0.050           # left +, centre 0, right -
    low_z_m: float = 0.045
    low_pitch_deg: float = 3.0       # tilted UP by this (the TF pitch is minus this)
    low_stop_m: float = 0.25         # low_confirm_n readings in a row under this = stop
    low_confirm_n: int = 2           # two in a row: one false echo does not stop
    low_hard_m: float = 0.12         # one reading under this = stop
    low_release_m: float = 0.35      # move again only when every counted sensor reads this or more ...
    low_release_s: float = 1.0       # ... for this long
    low_stale_s: float = 0.5         # no line, or -1 from a sensor, this long = stop
    low_slow_m: float = 0.60         # a reading under this sets /vn/low_near
    low_min_m: float = 0.02          # only low_min_m to low_max_m counts as a reading
    low_max_m: float = 2.0
    # low marks and replans (v3.2, only with low_mode full). Report M5 section 4.5
    low_mark_max_m: float = 0.50     # a reading under this that no mapped wall explains is a new obstacle
    low_wall_match_m: float = 0.05   # a wall cell inside the beam within this of the range explains the reading
    low_beam_deg: float = 15.0       # beam of one sensor, used for the wall check
    low_mark_width_m: float = 0.15   # one mark is 3 points across the beam axis, this wide in total
    low_backup_clear_m: float = 0.60 # after a low mark: reverse until the low sensors read this or more
    low_backup_max_m: float = 0.60   # ... but never further than this (the hard end of that reverse)
    low_retry_max: int = 3           # reverses after a low mark per goal; after that the robot plans from where it stands
    low_wall_hold_s: float = 2.0     # a stop on a wall reading that lasts this long is marked too
    low_forget_after_s: float = 10.0 # no path for this long (no_path_wait_s at most): the low marks are forgotten, once per goal
    # Phase 2 (v3.1): the waypoint, the approach, the dot and the passage. Settings in the plan v2 annex
    lidar_x_from_axle_m: float = -1.0    # LiDAR ahead of the rear axle; below 0 = from rear_axle_x_m (URDF lidar x -0.0096 minus rear_axle_x_m: 0.010 on the robot since 9 Nov)
    camera_x_from_axle_m: float = 0.170  # camera lens ahead of the rear axle (M3, 21 Oct)
    phase2_goal: str = 'WAYPOINT'    # after arriving at this goal the robot goes on by itself: APPROACH, FIND_DOT, PASSAGE. '' = never
    phase2_auto: bool = True         # false = hold at the passage entrance after "goal reached" until vn_phase2.sh release
    pre_entry_m: float = 1.00        # WAYPOINT is made this far before ENTRANCE when the goals line has no WAYPOINT (0.60 at least)
    pass_speed_mps: float = 0.10     # forward speed in APPROACH and PASSAGE (under the 0.15 cap)
    pass_kp: float = 6.0             # steering angle (rad) per metre of error, as in the M3 wall follower
    pass_ki: float = 1.0             # new: against the steady pull of the steering centre (0.9 deg)
    pass_kd: float = 0.5             # on the measurement, low passed (pass_d_tau_s)
    pass_i_limit_m_s: float = 0.05   # clamp on the integral (m s)
    pass_d_tau_s: float = 0.1
    pass_ahead_m: float = 0.25       # the error is the distance from the centre line this far ahead of the body centre
    pass_steer_max_deg: float = 25.0 # steering limit in the passage (M3 value, under the 28 of the planner)
    pass_width_min_m: float = 0.20   # the node measures the passage width itself, within this range
    pass_width_max_m: float = 0.40
    pass_width_nom_m: float = 0.25   # the width assumed while only one wall is seen, before the first fit of both (the brief's 0.25)
    pass_length_m: float = 0.60      # passage length (our test passage): the map's guess of where the walls end
    pass_map_speed_frac: float = 0.5 # in PASSAGE with no LiDAR fit (only the map's guess) drive at this part of pass_speed_mps
    pass_look_m: float = 2.5         # LiDAR points up to this far ahead of the rear axle are used for the wall lines
    pass_side_m: float = 0.70        # ... and this far to each side
    pass_range_min_m: float = 0.05   # the LiDAR watch drops points under range_min_m (0.15); the passage walls are closer
    pass_fit_tol_m: float = 0.03     # a point this close to a wall line belongs to it
    pass_min_points: int = 3         # points per wall for a fit
    pass_lost_s: float = 1.0         # no wall lines for this long = stop and say walls lost
    pass_stop_m: float = 0.25        # target reached: bumper to the surface with the dot (our own stop distance)
    pass_low_stop_m: float = 0.20    # the centre low sensor's own stop in APPROACH, FIND_DOT and PASSAGE: 5 cm inside pass_stop_m
    pass_low_sides: bool = False     # true = the side low sensors may stop the robot in Phase 2 too (false: only logged)
    pass_front_half_deg: float = 4.0 # LiDAR beams this close to straight ahead give the distance to the surface
    pass_cam_half_m: float = 0.095   # the camera stop strip in APPROACH, FIND_DOT and PASSAGE: the body half width, so the
                                     # passage walls (0.125 m out) do not stop the robot; today's strip is 0.13
    pass_retry_s: float = 5.0        # a stop that holds this long in APPROACH: back up and drive to the waypoint again
    pass_retry_max: int = 1          # ... at most this many times, then stop and report
    dot_frames: int = 5              # the dot must be seen in this many frames in a row
    dot_timeout_s: float = 3.0       # no dot within this time after FIND_DOT starts = "dot not found"
    dot_required: bool = True        # false = after dot_timeout_s drive in on the walls alone
    dot_diameter_m: float = 0.14     # the M3 disc until the professor answers
    dot_height_m: float = 0.12       # centre of the dot above the floor
    dot_height_tol_m: float = 0.08
    dot_round_min: float = 0.85      # roundness 4 pi area / perimeter^2: our disc 0.89, a square 0.79
    dot_size_tol: float = 2.0        # seen size over the size expected at that depth, within 1/tol .. tol
    dot_min_area_frac: float = 0.0005    # smaller red blobs are not looked at
    dot_hfov_deg: float = 73.8       # colour image field of view (M3)
    dot_image_width: int = 320       # the colour image is shrunk to this width before the search
    red_h_low_max: int = 10          # red in HSV: hue 0..red_h_low_max and red_h_high_min..180 (M3 values)
    red_h_high_min: int = 170
    red_s_min: int = 120
    red_v_min: int = 70

    @property
    def body_r(self):
        # two circles, each covering half the body
        half_len = (self.body_rear_m + self.body_front_m) / 4.0
        return (half_len ** 2 + self.body_half_width_m ** 2) ** 0.5

    @property
    def circle_x(self):
        # circle centres ahead of the rear axle
        q = (self.body_rear_m + self.body_front_m) / 4.0
        return (-self.body_rear_m + q, self.body_front_m - q)

    @property
    def inflate_m(self):
        return self.body_r + self.margin_m

    @property
    def watch_half_m(self):
        # the LiDAR strip follows the body: never less than the wall growth plus 1.5 cm
        return max(self.watch_path_half_m, self.inflate_m + 0.015)

    @property
    def cam_half_m(self):
        # the camera strip follows the body: never less than its half width plus 3.5 cm
        return max(self.cam_half_width_m, self.body_half_width_m + 0.035)
