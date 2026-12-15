"""vn_passage (v3.1): drives in APPROACH and PASSAGE along the centre line of the passage.

The centre line comes from the LiDAR fit of the two walls. The map gives the first guess (the line through the
taught ENTRANCE goal, from the AMCL pose): the fit starts from it, must agree with it, and the guess alone steers
while there is no fit (in PASSAGE then at pass_map_speed_frac of the speed).

It sends its command on /vn/cmd_passage to the arbiter, never to the robot, and only in those two states.
It tells the planner on /vn/passage_status: approach_done (the body front is at the entrance line),
target_reached (pass_stop_m before the surface with the dot), walls_lost (no wall lines for pass_lost_s).
The distance to the surface is the smallest of: the centre low sensor (low_mode on), the LiDAR straight ahead,
the camera depth of the dot. Log run_*_passage.csv at 20 Hz while driving (1 Hz otherwise).
"""
import math

from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String

from vectornav_m4 import arbiter, passage
from vectornav_m4.geometry import base_to_axle
from vectornav_m4.ros_io import CsvLog, TfPose, declare_all, param, parse_goals, run, sensor_qos

DOT_FRESH_S = 0.5       # a dot line older than this is not used for the distance
FIT_STATES = ('APPROACH', 'HOLD', 'FIND_DOT', 'PASSAGE')   # the walls are fitted only here (from the waypoint on)


def entrance_goal(goals, p):
    """The taught ENTRANCE; without it, from the phase2_goal (WAYPOINT, taught as on the LAB 1 sheet: rear axle on
    mark W, pre_entry_m before the entrance line, facing in): the axle pose with the front on the entrance line.
    None when neither is there."""
    if 'ENTRANCE' in goals:
        return goals['ENTRANCE']
    w = goals.get(str(p.phase2_goal).strip().upper())
    if w is None:
        return None
    d = max(0.60, p.pre_entry_m) - p.body_front_m
    return (w[0] + d * math.cos(w[2]), w[1] + d * math.sin(w[2]), w[2])


class PassageNode(Node):
    def __init__(self):
        super().__init__('vn_passage')
        self.p, self.topics = declare_all(self)
        self.ctl = passage.Control(self.p)
        self.entrance = entrance_goal(parse_goals(param(self, 'goals', 'FINISH:0.0,0.0,0')), self.p)
        self.tf = TfPose(self, self.p.pose_max_age_s)
        self.state, self.state_t = 'WAIT', None
        self.pts, self.scan_t = None, None
        self.lidar_m = float('inf')             # bumper to the thing straight ahead, from the scan
        self.low_m, self.low_t = None, None     # centre low sensor, m
        self.cam_m, self.cam_t = None, None     # bumper to the dot from the camera depth
        self.dot_in_row = 0
        self.sent = set()                       # statuses sent in this state
        self.done = False                       # approach_done or target_reached sent: zeros until the state changes
        self.why = ''
        self.last_why = None
        self.ticks = 0
        self.lost_t0 = None
        self.log = CsvLog(self.topics['log_dir'], 'passage',
                          ['t', 'state', 'd_centre_m', 'd_bumper_m', 'heading_err_deg', 'steer_deg', 'v', 'width_m',
                           'n_left', 'n_right', 'x_in_m', 'src_walls', 'dot_in_row', 'surface_m', 'source', 'lidar_m', 'low_m',
                           'cam_m', 'why'], self.p, self.topics)
        self.cmd_pub = self.create_publisher(Twist, '/vn/cmd_passage', 10)
        self.status_pub = self.create_publisher(String, '/vn/passage_status', 10)
        self.create_subscription(LaserScan, self.topics['scan_topic'], self.on_scan, sensor_qos())
        self.create_subscription(String, '/vn/state', self.on_state, 10)
        self.create_subscription(Range, '/vn/low/centre', self.on_low, 10)
        self.create_subscription(String, '/vn/dot', self.on_dot, 10)
        self.create_timer(1.0 / self.p.rate_hz, self.tick)
        self.get_logger().info('vn_passage ready: PID kp %.1f ki %.1f kd %.1f, error %.2f m ahead of the body centre, '
                               '%.2f m/s, stop %.2f m before the surface, LiDAR %.3f m ahead of the axle, %s, log %s'
                               % (self.p.pass_kp, self.p.pass_ki, self.p.pass_kd, self.p.pass_ahead_m,
                                  self.p.pass_speed_mps, self.p.pass_stop_m, passage.lidar_x(self.p),
                                  'map guess from the taught goals' if self.entrance else 'NO ENTRANCE or WAYPOINT goal: LiDAR only',
                                  self.log.path))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        now = self.now()
        self.update_prior(now)
        self.pts = passage.scan_to_axle(msg.ranges, msg.angle_min, msg.angle_increment, self.p)
        self.lidar_m = passage.front_m(msg.ranges, msg.angle_min, msg.angle_increment, self.p)
        self.scan_t = now
        if self.state in FIT_STATES:
            self.ctl.update_walls(self.pts, now)

    def update_prior(self, now):
        """The map's guess of the passage from the AMCL pose (only in APPROACH and PASSAGE)."""
        if self.entrance is None or self.state not in FIT_STATES:
            return
        b = self.tf.get(self.topics['map_frame'], self.topics['base_frame'])
        if b is not None:
            self.ctl.set_prior(passage.map_prior(base_to_axle(*b, self.p), self.entrance, self.p), now)

    def on_state(self, msg):
        if msg.data != self.state:
            if msg.data in FIT_STATES and self.state not in FIT_STATES:
                self.ctl.forget()               # a new approach: no fit from the Phase 1 drive
            if msg.data in arbiter.PASSAGE_STATES:
                self.ctl.reset()
                self.lost_t0 = None
            self.sent = set()
            self.done = False
            self.get_logger().info('state %s' % msg.data)
        self.state, self.state_t = msg.data, self.now()

    def on_low(self, msg):
        r = float(msg.range)
        self.low_m, self.low_t = (r if math.isfinite(r) else None), self.now()

    def on_dot(self, msg):
        # "found,in_row,depth_m,cx,cy,why" from vn_dot
        parts = msg.data.split(',')
        try:
            found, in_row, depth = parts[0] == '1', int(parts[1]), float(parts[2])
        except (IndexError, ValueError):
            return
        self.dot_in_row = in_row
        self.cam_m = depth - (self.p.body_front_m - self.p.camera_x_from_axle_m) if found and math.isfinite(depth) \
            else None
        self.cam_t = self.now()

    def fresh(self, t, max_s):
        now = self.now()
        return t is not None and 0.0 <= now - t <= max_s

    def status(self, word):
        if word in self.sent:
            return
        self.sent.add(word)
        self.status_pub.publish(String(data=word))
        self.get_logger().info(word)
        self.log.flush()

    def surface(self):
        low = self.low_m if arbiter.low_on(self.p) and self.fresh(self.low_t, self.p.low_stale_s) else None
        cam = self.cam_m if self.fresh(self.cam_t, DOT_FRESH_S) else None
        lidar = self.lidar_m if self.fresh(self.scan_t, self.p.watch_timeout_s) else None
        return passage.surface(lidar, low, cam)

    def tick(self):
        now = self.now()
        p = self.p
        driving = self.state in arbiter.PASSAGE_STATES
        v, wz = 0.0, 0.0
        surf, src = self.surface()
        walls = self.ctl.active(now)
        if driving:
            if self.done:
                self.why = self.why or 'done'
            elif not self.fresh(self.scan_t, p.watch_timeout_s):
                self.why = 'no scan'
            elif walls is None:
                self.why = 'walls lost'
                if self.lost_t0 is None:
                    self.lost_t0 = now
                elif now - self.lost_t0 >= p.pass_lost_s:
                    self.status('walls_lost')
                    self.done = True
            else:
                self.lost_t0 = None
                slow = self.state == 'PASSAGE' and walls.source == 'map'
                v, wz = self.ctl.command(now, walls, p.pass_speed_mps * p.pass_map_speed_frac if slow else None)
                if self.state == 'APPROACH' and self.ctl.at_entrance(walls):
                    v, wz = 0.0, 0.0
                    self.why = 'at the entrance (walls start %.2f m ahead of the axle, %s)' % (walls.x_in, walls.source)
                    self.status('approach_done')
                    self.done = True
                elif surf <= p.pass_stop_m:
                    v, wz = 0.0, 0.0
                    if self.state == 'PASSAGE':
                        self.why = 'target reached: %s says %.2f m to the surface' % (src, surf)
                        self.status('target_reached')
                        self.done = True
                    else:
                        self.why = 'something %.2f m ahead (%s)' % (surf, src)
                else:
                    self.why = 'drive (%s)' % walls.source
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(v), float(wz)
            self.cmd_pub.publish(cmd)
            if self.why != self.last_why:
                self.get_logger().info(self.why)
                self.last_why = self.why
        else:
            self.why = ''
            self.last_why = None
        self.ticks += 1
        if driving or self.ticks % int(p.rate_hz) == 0:
            self.log_row(now, walls, v, surf, src)
        if self.ticks % 20 == 0:
            self.log.flush()

    def log_row(self, now, walls, v, surf, src):
        p = self.p
        if walls is not None:
            x_bc = 0.5 * (p.body_front_m - p.body_rear_m)
            geo = (round(walls.side_error(x_bc), 3), round(walls.side_error(p.body_front_m), 3),
                   round(-math.degrees(walls.theta), 1), round(math.degrees(self.ctl.steer), 1), round(v, 3),
                   round(walls.width, 3), walls.n_left, walls.n_right, round(walls.x_in, 2), walls.source)
        else:
            geo = ('', '', '', round(math.degrees(self.ctl.steer), 1), round(v, 3), '', '', '', '', '')
        f = lambda q: '' if q is None or not math.isfinite(q) else round(q, 3)   # noqa: E731
        self.log.row(round(now, 3), self.state, *geo, self.dot_in_row, f(surf), src, f(self.lidar_m), f(self.low_m),
                     f(self.cam_m), self.why)

    def on_stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
        self.log.close()


def main(args=None):
    run(PassageNode, args)


if __name__ == '__main__':
    main()
