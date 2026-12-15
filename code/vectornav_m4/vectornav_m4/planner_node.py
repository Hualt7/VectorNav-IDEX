"""vn_planner: our Hybrid A* and the mission steps.

Start a goal:  ros2 topic pub --once /vn/go std_msgs/msg/String "{data: FINISH}"
or click "2D Goal Pose" in RViz.
Phase 2 (v3.1): arriving at the goal named phase2_goal (WAYPOINT) starts APPROACH by itself; "PHASE2" on /vn/go
starts APPROACH from where the robot stands; "RELEASE" goes on from the hold at the entrance (phase2_auto false).
A goal is only taken when the map and the robot's place on it are ready (with low_mode stop or full: and the
low sensors passed their self test). Any other goal is dropped, not kept.
v3.2 (low_mode full): marks on /vn/obstacles with the source low are kept for the whole run, "low" on /vn/replan
makes the robot back up until the low sensors read low_backup_clear_m and plan again (report M5 section 4.5).
With low_mode off or stop both are dropped, so a low sensor tab left running in mode full changes nothing.
The low sensor tab says its own mode on /vn/low_mode: a goal is refused while it differs from ours.
"""
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from vectornav_m4 import arbiter, low, mission, watch
from vectornav_m4.geometry import base_to_axle
from vectornav_m4.gridmap import GridMap
from vectornav_m4.hybrid_astar import goal_tol_deg
from vectornav_m4.ros_io import (MARK_FORGET_LOW, MARK_LOW, CsvLog, TfPose, declare_all, map_qos, mark_source,
                                 marks_msg, param, parse_goals, points_to_array, quat_from_yaw, run, sensor_qos,
                                 yaw_from_quat)

CAM_QUIET_S = 1.0       # no /vn/camera_stop for this long counts as a stop, as in the arbiter
LOW_QUIET_S = 1.0       # no /vn/low_status for this long: the low sensor node is not running (it sends every 0.5 s)


class PlannerNode(Node):
    def __init__(self):
        super().__init__('vn_planner')
        self.p, self.topics = declare_all(self)
        self.goals = parse_goals(param(self, 'goals', 'FINISH:0.0,0.0,0'))
        self.made_waypoint = mission.waypoint_from_entrance(self.goals, self.p)
        self.gm = None
        self.ms = None
        self.rear_ok, self.rear_t = False, None     # behind is not clear until the LiDAR watch says so
        self.cam_stop, self.cam_t = True, None      # stopped until the camera guard says otherwise
        self.scan, self.scan_t = None, None         # the latest LiDAR scan, for the start check
        self.low_status, self.low_t = None, None    # /vn/low_status, only asked when low_mode is on
        self.low_stop, self.low_stop_t = True, None # /vn/low_stop, for the held stop in APPROACH (low_mode on)
        self.dot_seen, self.dot_t = False, None     # /vn/dot_seen from vn_dot
        self.low_mode = low.mode_of(self.p.low_mode)[0]
        self.low_full = self.low_mode == 'full'                         # v3.2: low marks and low replans
        self.node_mode, self.node_mode_t = None, None   # the mode the low sensor tab runs in (/vn/low_mode)
        self.mix_said = False                           # the line about a low tab in another mode is on the screen
        self.low_r, self.low_r_t = [None] * 3, [None] * 3   # the last real range of each low sensor and its time
        self.t0 = self.now()
        self.no_pose = 0                            # ticks in a row without a fresh pose
        self.tf = TfPose(self, self.p.pose_max_age_s)
        self.log = CsvLog(self.topics['log_dir'], 'planner', ['t', 'kind', 'a', 'b', 'c', 'd', 'e'],
                          self.p, self.topics)
        self.path_pub = self.create_publisher(Path, '/vn/path', map_qos())
        self.state_pub = self.create_publisher(String, '/vn/state', 10)
        self.view_pub = self.create_publisher(OccupancyGrid, '/vn/planner_map', map_qos())
        self.create_subscription(OccupancyGrid, self.topics['map_topic'], self.on_map, map_qos())
        self.create_subscription(Float32MultiArray, '/vn/obstacles', self.on_obstacles, 10)
        self.create_subscription(String, '/vn/replan', self.on_replan, 10)
        self.create_subscription(String, '/vn/follow_status', self.on_follow, 10)
        self.create_subscription(Bool, '/vn/rear_clear', self.on_rear, 10)
        self.create_subscription(Bool, '/vn/camera_stop', self.on_cam, 10)
        self.create_subscription(LaserScan, self.topics['scan_topic'], self.on_scan, sensor_qos())
        self.create_subscription(String, '/vn/low_status', self.on_low_status, 10)
        self.create_subscription(String, '/vn/low_mode', self.on_low_mode, 10)
        self.create_subscription(String, '/vn/go', self.on_go, 10)
        self.create_subscription(String, '/vn/passage_status', self.on_passage_status, 10)
        self.create_subscription(Bool, '/vn/dot_seen', self.on_dot_seen, 10)
        self.create_subscription(Bool, '/vn/low_stop', self.on_low_stop, 10)
        self.create_subscription(PoseStamped, self.topics['goal_topic'], self.on_goal_pose, 10)
        if self.low_full:
            # with low_mode off or stop none of these exist, so the planner is the v3.1 planner
            self.limit_pub = self.create_publisher(Float32, '/vn/backup_limit', 10)
            self.forget_pub = self.create_publisher(Float32MultiArray, '/vn/obstacles', 10)
            self.create_subscription(Range, '/vn/low/left', self.on_low_left, 10)
            self.create_subscription(Range, '/vn/low/centre', self.on_low_centre, 10)
            self.create_subscription(Range, '/vn/low/right', self.on_low_right, 10)
        self.create_timer(0.1, self.tick)
        self.create_timer(0.2, self.publish_state)      # also the planner's "I am alive" for the arbiter
        self.marks_seen = 0
        self.get_logger().info('vn_planner ready, goals: %s' % ', '.join(self.goals))
        if self.made_waypoint is not None:
            g = self.made_waypoint
            self.get_logger().info('%s made from ENTRANCE: (%.2f, %.2f) heading %.0f deg, %.2f m before it'
                                   % (str(self.p.phase2_goal).upper(), g[0], g[1], math.degrees(g[2]),
                                      max(0.60, self.p.pre_entry_m)))
        p2 = str(self.p.phase2_goal).strip().upper()
        if p2:
            self.get_logger().info('phase 2 after goal %s%s, phase2_auto %s' % (
                p2, '' if p2 in self.goals else ' (not in the goals line: teach ENTRANCE or WAYPOINT)',
                self.p.phase2_auto))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _log(self, *vals):
        self.log.row(round(self.now(), 2), *vals)
        self.log.flush()

    # inputs
    def on_map(self, msg):
        if self.gm is not None:
            return    # map_server latches the same map; ours keeps its marks
        i = msg.info
        self.gm = GridMap(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y, msg.data, self.p)
        self.ms = mission.Mission(self.gm, self.p, log=lambda *a: self._log(*a),
                                  say=lambda text: self.get_logger().warn(text))
        self.get_logger().info('map %d x %d cells at %.3f m, origin (%.2f, %.2f)'
                               % (i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y))
        self._log('map', i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y)
        self.publish_view()

    def on_obstacles(self, msg):
        if self.gm is None or (self.ms is not None and self.ms.state in mission.PHASE2_STATES):
            return      # Phase 2: the sensors only stop the robot, no marks and no replans
        src = mark_source(msg)
        if src == MARK_FORGET_LOW:
            return      # our own word to the other copies of the marks
        if src == MARK_LOW and not self.low_full:
            return self.low_dropped('a low mark')
        pts = points_to_array(msg)
        kept = len(self.gm.kept)
        if self.gm.add_marks(pts, self.now(), keep=src == MARK_LOW):
            self.publish_view()
        self.marks_seen += len(pts)
        if src == MARK_LOW and pts:
            # v3.2: low marks never fade. The mission only backs up for a mark that made a new cell
            new = len(self.gm.kept) - kept
            self.ms.low_marked(new > 0)
            if new > 0:
                x, y = pts[len(pts) // 2]
                self._log('low_mark', len(pts), round(x, 3), round(y, 3), new, len(self.gm.kept))
                self.get_logger().info('low mark at (%.2f, %.2f): %d new cells, kept for the whole run' % (x, y, new))

    def on_replan(self, msg):
        if self.ms is None:
            return
        parts = msg.data.split()
        reason = parts[0] if parts else 'unknown'
        nearest = float(parts[1]) if len(parts) > 1 else float('inf')
        if reason == 'low' and not self.low_full:
            return self.low_dropped('a low replan request')
        if reason == 'low' and self.low_full and self.ms.state == mission.DRIVING and not self.ms.low_new:
            # the low node repeats its request while its stop holds: without a new mark there is nothing to log
            self.ms.replan_request(reason, self.now(), nearest, self.rear_clear(), self.low_ranges())
            return
        self._log('replan_request', reason, nearest)
        self.ms.replan_request(reason, self.now(), nearest, self.rear_clear(), self.low_ranges())
        self.publish_state()

    def on_follow(self, msg):
        if self.ms is not None:
            self.ms.follower_status(msg.data, self.now())
            self.publish_state()

    def on_rear(self, msg):
        self.rear_ok, self.rear_t = bool(msg.data), self.now()

    def rear_clear(self):
        # only a fresh "clear" from the LiDAR watch counts
        return self.rear_ok and self.rear_t is not None and self.now() - self.rear_t < self.p.watch_timeout_s

    def on_cam(self, msg):
        self.cam_stop, self.cam_t = bool(msg.data), self.now()

    def camera_stopped(self):
        # a quiet camera guard counts as a stop, as in the arbiter
        return self.cam_stop or self.cam_t is None or self.now() - self.cam_t > CAM_QUIET_S

    def on_scan(self, msg):
        self.scan, self.scan_t = msg, self.now()

    def on_low_status(self, msg):
        self.low_status, self.low_t = msg.data, self.now()

    def on_low_stop(self, msg):
        self.low_stop, self.low_stop_t = bool(msg.data), self.now()

    def on_low_mode(self, msg):
        self.node_mode, self.node_mode_t = str(msg.data).strip().lower(), self.now()

    def low_dropped(self, what):
        """v3.2: our low_mode is off or stop, so marks and replan requests of the low sensors are not ours to take.
        They can only come from a low sensor tab that was started with low_mode full. Said once."""
        if not self.mix_said:
            self.mix_said = True
            self._log('low_mode_mix', what, self.low_mode)
            self.get_logger().warn('DROPPED %s: the low sensor tab runs in mode full but TAB 3 is on low_mode %s. '
                                   'Start the low sensor tab again (Ctrl+C there, then vn_low_start.sh).'
                                   % (what, self.low_mode))

    def low_mode_mix(self):
        """'' when the low sensor tab runs in our low_mode (or never said its mode), else what to do about it.
        The low sensor node reads low_mode once, when its tab starts; TAB 3 reads it at every start."""
        if self.node_mode_t is None or not 0.0 <= self.now() - self.node_mode_t <= LOW_QUIET_S:
            return ''
        if self.node_mode == self.low_mode:
            return ''
        return ('the low sensor tab runs in mode %s but TAB 3 is on low_mode %s: start the low sensor tab again '
                '(Ctrl+C there, then vn_low_start.sh)' % (self.node_mode, self.low_mode))

    def on_low_range(self, i, msg):
        r = float(msg.range)
        if r == r:      # a dead wire is sent as NaN: the last real reading stays and goes old by itself
            self.low_r[i], self.low_r_t[i] = r, self.now()

    def on_low_left(self, msg):
        self.on_low_range(0, msg)

    def on_low_centre(self, msg):
        self.on_low_range(1, msg)

    def on_low_right(self, msg):
        self.on_low_range(2, msg)

    def low_ranges(self):
        """v3.2: (left, centre, right) in m for the reverse after a low mark. inf = no echo, None = no real
        reading for low_stale_s (quiet or faulty). None when low_mode is not full."""
        if not self.low_full:
            return None
        now = self.now()
        return tuple(r if t is not None and 0.0 <= now - t <= self.p.low_stale_s else None
                     for r, t in zip(self.low_r, self.low_r_t))

    def low_stopped(self):
        """The low sensors hold a stop (or went quiet), only with low_mode on."""
        if not arbiter.low_on(self.p):
            return False
        return self.low_stop or self.low_stop_t is None or not 0.0 <= self.now() - self.low_stop_t <= self.p.low_stale_s

    def on_dot_seen(self, msg):
        self.dot_seen, self.dot_t = bool(msg.data), self.now()

    def dot_is_seen(self):
        return self.dot_seen and self.dot_t is not None and 0.0 <= self.now() - self.dot_t <= 0.5

    def on_passage_status(self, msg):
        if self.ms is None:
            return
        word = self.ms.passage_status(msg.data.strip(), self.now(), self.rear_clear())
        if word == 'goal reached':
            # the end of Phase 1: how far from the taught entrance the robot stopped (P1 goal accuracy)
            pose, e = self.axle_pose(), self.goals.get('ENTRANCE')
            if pose is not None and e is not None:
                err = math.hypot(pose[0] - e[0], pose[1] - e[1])
                herr = math.degrees((pose[2] - e[2] + math.pi) % (2 * math.pi) - math.pi)
                self._log('goal_reached', 'phase1', round(err, 3), round(herr, 1), 'ENTRANCE')
                self.get_logger().warn('GOAL REACHED (Phase 1): %.2f m and %.0f deg from ENTRANCE' % (err, herr))
            else:
                self._log('goal_reached', 'phase1', '', '', 'no ENTRANCE goal' if e is None else 'no pose')
                self.get_logger().warn('GOAL REACHED (Phase 1) at the passage entrance (%s)'
                                       % ('no ENTRANCE goal to compare with' if e is None else 'no pose'))
        elif word == 'target reached':
            self._log('target_reached', 'phase2', self.p.pass_stop_m)
            self.get_logger().warn('TARGET REACHED: stopped before the dot')
        elif word:
            self._log('passage', word)
        self.publish_state()

    def low_not_ready(self):
        """With low_mode stop or full: no goal before the low sensors passed their self test (and gave data)."""
        if not arbiter.low_on(self.p):
            return ''
        if self.low_t is None or not 0.0 <= self.now() - self.low_t <= LOW_QUIET_S:
            return 'the low sensors say nothing (low_mode %s: is vn_low_start.sh running?)' % self.p.low_mode
        return low.goal_block(self.low_status) or self.low_mode_mix()

    def on_go(self, msg):
        name = msg.data.strip().upper()
        if name == 'STOP':
            if self.ms is not None:
                self.ms._go(mission.WAIT, self.now(), 'stop asked')
                self.publish_state()
            return
        if name in ('PHASE2', 'RELEASE'):
            why = self.not_ready()
            if why:
                self.get_logger().warn('%s DROPPED: %s. Send it again.' % (name, why))
                self._log('goal_dropped', name, why)
                return
            if name == 'PHASE2':
                ok = self.ms.start_phase2(self.now())
                self._log('phase2', 'from here' if ok else 'refused: the robot is moving')
                if ok:
                    self.get_logger().info('PHASE 2 from here: APPROACH the passage entrance')
                else:
                    self.get_logger().warn('PHASE2 refused: the robot is moving (%s). Send STOP first.' % self.ms.state)
            else:
                ok = self.ms.release(self.now())
                self._log('release', 'ok' if ok else 'not holding')
                self.get_logger().info('released: looking for the dot' if ok else 'RELEASE ignored: not holding (%s)'
                                       % self.ms.state)
            self.publish_state()
            return
        if name not in self.goals:
            self.get_logger().warn('unknown goal %s, known: %s' % (name, ', '.join(self.goals)))
            return
        self.set_goal(name, self.goals[name])

    def on_goal_pose(self, msg):
        q = msg.pose.orientation
        self.set_goal('RVIZ', (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q)))

    def not_ready(self):
        """Why a goal cannot be taken right now, or '' when all is ready."""
        if self.now() - self.t0 < self.p.goal_hold_s:
            return 'the planner started less than %.0f s ago (an old goal that was still waiting?)' % self.p.goal_hold_s
        if self.ms is None:
            return 'no map yet'
        if self.axle_pose() is None:
            return "the robot's place on the map is %s" % self.tf.why()
        return self.low_not_ready()

    def set_goal(self, name, goal):
        why = self.not_ready()
        if why:
            # never keep a goal for later: the robot must not start by itself when the map or pose turns up
            self.get_logger().warn('goal %s DROPPED: %s. Send it again.' % (name, why))
            self._log('goal_dropped', name, why)
            return
        tol = goal_tol_deg(goal, self.p)
        self._log('goal', name, round(goal[0], 3), round(goal[1], 3), round(math.degrees(goal[2]), 1), tol)
        head = '' if tol >= 180.0 else ', heading %.0f deg within %.0f deg' % (math.degrees(goal[2]), tol)
        self.get_logger().info('goal %s: (%.2f, %.2f)%s' % (name, goal[0], goal[1], head))
        self.check_scan()
        if self.low_full and self.node_mode_t is None:
            # an older low sensor node (started before v3.2 was built) cannot mark. The goal is still taken
            self.get_logger().warn('the low sensor tab does not say its mode: was it started before v3.2 was built? '
                                   'It will stop the robot but not mark. Start the low sensor tab again.')
        if self.low_mode == 'off' and self.low_mode_mix():
            self.get_logger().warn('low_mode is off here: the robot does NOT stop for low obstacles. But %s.'
                                   % self.low_mode_mix())
        phase2 = bool(name == str(self.p.phase2_goal).strip().upper())
        if phase2:
            self.get_logger().info('phase 2 goal: after it the robot approaches the passage by itself')
        self.ms.set_goal(goal, self.now(), phase2=phase2)

    def check_scan(self):
        """Before go: does the LiDAR scan lie on the map walls? A loud warning only, never a stop (16 Nov audit c).
        The latest pose is used: 0.1 to 0.2 s of timing gave no false alarm in the audit."""
        p = self.p
        if p.loc_fit_min <= 0.0:
            return
        if self.scan is None or self.now() - self.scan_t > p.watch_timeout_s:
            self.get_logger().warn('could not check the start pose: no LiDAR scan in the last %.0f s'
                                   % p.watch_timeout_s)
            self._log('loc_check', 'no_scan')
            return
        laser = self.tf.get(self.topics['map_frame'], self.scan.header.frame_id)
        if laser is None:
            self.get_logger().warn('could not check the start pose: the place of %s on the map is %s'
                                   % (self.scan.header.frame_id, self.tf.why()))
            self._log('loc_check', 'no_pose')
            return
        pts = watch.scan_to_map(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment, laser, p)
        share = watch.wall_share(pts, self.gm, p.watch_map_tol_m)
        self._log('loc_check', round(share, 3), len(pts), p.watch_map_tol_m)
        if share < p.loc_fit_min:
            self.get_logger().warn('CHECK THE START POSE: only %.0f%% of the LiDAR points lie on the map walls '
                                   '(%.0f%% wanted, within %.2f m). The robot may not stand where the map says '
                                   '(tapes, heading, map name). The goal is still taken.'
                                   % (100 * share, 100 * p.loc_fit_min, p.watch_map_tol_m))
        else:
            self.get_logger().info('start check: %.0f%% of the LiDAR points lie on the map walls' % (100 * share))

    # main loop
    def axle_pose(self):
        b = self.tf.get(self.topics['map_frame'], self.topics['base_frame'])
        return None if b is None else base_to_axle(*b, self.p)

    def tick(self):
        if self.ms is None or (self.ms.goal is None and self.ms.state not in mission.PHASE2_STATES):
            return
        pose = self.axle_pose()
        if pose is None:
            # right after a long plan our own TF copy is a moment behind: only speak up when it lasts 1 s
            self.no_pose += 1
            if self.no_pose > 10:
                self.get_logger().warn('map -> %s: the place on the map is %s (is the map tab running?)'
                                       % (self.topics['base_frame'], self.tf.why()), throttle_duration_sec=5.0)
            return
        self.no_pose = 0
        before = self.ms.state
        marks_before = len(self.gm.marks)
        forgets = self.ms.low_forgets
        if self.ms.tick(pose, self.now(), self.rear_clear(), self.camera_stopped(), self.low_stopped(), self.dot_is_seen(),
                        self.low_ranges()):
            self.publish_path()
            r = self.ms.last_plan
            self.get_logger().info('path %d: %.2f m in %.2f s (%d moves tried)'
                                   % (self.ms.path_id, r.length_m, r.time_s, r.expanded))
        if self.ms.state != before:
            self.get_logger().info('%s -> %s (%s)' % (before, self.ms.state, self.ms.why))
            self.publish_state()
        if self.ms.low_forgets != forgets:
            # v3.2: the low marks were forgotten (once per goal). The LiDAR watch keeps a copy: tell it
            self.forget_pub.publish(marks_msg([], MARK_FORGET_LOW))
        if len(self.gm.marks) != marks_before:
            self.publish_view()

    # outputs
    def publish_state(self):
        if self.ms is not None:
            if self.ms.low_backing and self.ms.state == mission.BACKING_UP:
                # v3.2: this reverse may go further than backup_m. Sent before the state, and again with it
                self.limit_pub.publish(Float32(data=float(self.p.low_backup_max_m)))
            self.state_pub.publish(String(data=self.ms.state))

    def publish_path(self):
        # keep every path for the report figure (tools/plot_run.py)
        with open(self.log.path.replace('_planner.csv', '_path%d.csv' % self.ms.path_id), 'w') as f:
            f.write('x,y,yaw,kappa\n')
            for q in self.ms.path:
                f.write('%.3f,%.3f,%.4f,%.3f\n' % q)
        msg = Path()
        msg.header.frame_id = self.topics['map_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw, _ in self.ms.path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            qx, qy, qz, qw = quat_from_yaw(yaw)
            ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def publish_view(self):
        msg = OccupancyGrid()
        msg.header.frame_id = self.topics['map_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.gm.res
        msg.info.width, msg.info.height = self.gm.w, self.gm.h
        msg.info.origin.position.x, msg.info.origin.position.y = self.gm.ox, self.gm.oy
        msg.info.origin.orientation.w = 1.0
        msg.data = self.gm.occupancy_for_display()
        self.view_pub.publish(msg)

    def on_stop(self):
        self.log.close()


def main(args=None):
    run(PlannerNode, args)


if __name__ == '__main__':
    main()
