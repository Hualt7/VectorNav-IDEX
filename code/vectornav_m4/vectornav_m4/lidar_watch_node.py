"""vn_lidar_watch: spots obstacles that are not on the saved map and block the path ahead.

It also tells the arbiter on /vn/watch_ok, with every scan it could check. No "true" for watch_timeout_s = no driving.
And on /vn/watch_near: true when something new is on the path closer than watch_slow_m, or when it cannot tell
(no scan, no pose, no path). Near = no cruise, the arbiter keeps the robot at speed_mps.
"""
import math

from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32MultiArray, String

from vectornav_m4 import low, mission, watch
from vectornav_m4.geometry import base_to_axle
from vectornav_m4.gridmap import GridMap
from vectornav_m4.ros_io import (MARK_FORGET_LOW, MARK_LOW, CsvLog, TfPose, declare_all, map_qos, mark_source,
                                 points_to_array, run, sensor_qos, yaw_from_quat)


MIN_BEAMS = 20      # a working LiDAR in a room gives hundreds of ranges; fewer than this = it sees nothing


class LidarWatchNode(Node):
    def __init__(self):
        super().__init__('vn_lidar_watch')
        self.p, self.topics = declare_all(self)
        self.low_full = low.mode_of(self.p.low_mode)[0] == 'full'      # v3.2: low marks are kept
        self.gm = None
        self.path = []
        self.state = 'WAIT'
        self.det = watch.BlockDetector(self.p)
        self.tf = TfPose(self, self.p.pose_max_age_s)
        self.log = CsvLog(self.topics['log_dir'], 'lidar_watch', ['t', 'event', 'n_points', 'nearest_m', 'x', 'y'])
        self.obs_pub = self.create_publisher(Float32MultiArray, '/vn/obstacles', 10)
        self.replan_pub = self.create_publisher(String, '/vn/replan', 10)
        self.rear_pub = self.create_publisher(Bool, '/vn/rear_clear', 10)
        self.ok_pub = self.create_publisher(Bool, '/vn/watch_ok', 10)
        self.near_pub = self.create_publisher(Bool, '/vn/watch_near', 10)
        self.checking = False
        self.t0 = self.last_scan_t = self.last_ok_t = self.now()
        self.why_not = 'no scans yet'
        self.create_subscription(OccupancyGrid, self.topics['map_topic'], self.on_map, map_qos())
        self.create_subscription(Path, '/vn/path', self.on_path, map_qos())
        self.create_subscription(String, '/vn/state', self.on_state, 10)
        self.create_subscription(Float32MultiArray, '/vn/obstacles', self.on_obstacles, 10)
        self.create_subscription(LaserScan, self.topics['scan_topic'], self.on_scan, sensor_qos())
        self.create_timer(0.2, self.watchdog)
        self.idx = 0

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        if self.gm is None:
            i = msg.info
            self.gm = GridMap(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y,
                              msg.data, self.p)

    def on_path(self, msg):
        self.path = [(ps.pose.position.x, ps.pose.position.y, yaw_from_quat(ps.pose.orientation), 0.0)
                     for ps in msg.poses]
        self.idx = 0
        self.det.reset()

    def on_state(self, msg):
        self.state = msg.data

    def on_obstacles(self, msg):
        # keep our map copy the same as the planner's, camera marks included
        if self.gm is None:
            return
        # v3.2 (low_mode full): low marks never fade here either, until the planner says it forgot them
        src = mark_source(msg)
        if src in (MARK_LOW, MARK_FORGET_LOW) and not self.low_full:
            return      # low_mode off or stop: marks of a low sensor tab left in mode full are not taken, as in the planner
        if src == MARK_FORGET_LOW:
            self.gm.forget_kept()
            return
        self.gm.add_marks(points_to_array(msg), self.now(), keep=src == MARK_LOW)

    def _closest_idx(self, pose):
        best, best_d = self.idx, float('inf')
        for i in range(self.idx, min(len(self.path), self.idx + 60)):
            d = (self.path[i][0] - pose[0]) ** 2 + (self.path[i][1] - pose[1]) ** 2
            if d < best_d:
                best, best_d = i, d
        self.idx = best
        return best

    def cannot_check(self, why):
        """Remember why this scan was not checked, and send nothing on watch_ok and rear_clear. One late pose must
        not end a reverse for good. The arbiter stops by itself when no "true" came for watch_timeout_s, and the
        watchdog then says "false". Near is said at once: not knowing = near (it only slows, it never stops)."""
        self.why_not = why
        self.near_pub.publish(Bool(data=True))

    def watchdog(self):
        now = self.now()
        if now - self.last_ok_t <= self.p.watch_timeout_s:
            return
        # no scan could be checked for watch_timeout_s: say so. Behind is then not clear either.
        if now - self.last_scan_t > self.p.watch_timeout_s:
            self.why_not = 'no scans on %s' % self.topics['scan_topic']
        self.ok_pub.publish(Bool(data=False))
        self.rear_pub.publish(Bool(data=False))
        self.near_pub.publish(Bool(data=True))
        self.checking = False
        if now - self.t0 > 3.0:             # the first seconds after start are normal
            self.get_logger().warn('LiDAR watch cannot check: %s. The robot will not drive.' % self.why_not,
                                   throttle_duration_sec=5.0)

    def on_scan(self, msg):
        now = self.last_scan_t = self.now()
        if self.gm is None:
            return self.cannot_check('no map yet')
        laser = self.tf.get(self.topics['map_frame'], msg.header.frame_id)
        if laser is None:
            return self.cannot_check('the place of %s on the map is %s' % (msg.header.frame_id, self.tf.why()))
        base = self.tf.get(self.topics['map_frame'], self.topics['base_frame'])
        if base is None:
            return self.cannot_check("the robot's place on the map is %s" % self.tf.why())
        # scans that arrive but hold no ranges (covered lens, stalled motor) must not count as "all clear"
        seen = sum(1 for r in msg.ranges if 0.02 < r < float('inf'))        # nan fails both tests
        if seen < MIN_BEAMS:
            return self.cannot_check('the LiDAR sees nothing (%d of %d beams gave a range)' % (seen, len(msg.ranges)))
        self.last_ok_t = now
        self.gm.expire_marks(now, self.p.mark_keep_s)
        axle = base_to_axle(*base, self.p)
        pts = watch.scan_to_map(msg.ranges, msg.angle_min, msg.angle_increment, laser, self.p)
        self.rear_pub.publish(Bool(data=bool(watch.rear_clear(pts, axle, self.p))))
        self.ok_pub.publish(Bool(data=True))
        if not self.checking:
            self.checking = True
            self.get_logger().info('LiDAR watch is checking (%.2f m each side of the path)' % self.p.watch_half_m,
                                   throttle_duration_sec=5.0)
        if self.state == 'DRIVING' and self.path:
            idx = self._closest_idx(axle)
            self.near_pub.publish(Bool(data=bool(watch.is_near(pts, self.gm, self.path, idx, self.p))))
            bp = watch.blocking_points(pts, self.gm, self.path, idx, self.p)
            if self.det.update(len(bp)):
                self.det.reset()
                self.send(bp, now)
                near = min(math.hypot(x - axle[0], y - axle[1]) for x, y in bp)
                self.replan_pub.publish(String(data='lidar %.3f' % near))
                self.log.row(round(now, 2), 'blocked', len(bp), round(near, 3), round(float(bp[0][0]), 3),
                             round(float(bp[0][1]), 3))
                self.log.flush()
                self.get_logger().info('path blocked %.2f m ahead (%d points), asking for a new route'
                                       % (near, len(bp)))
        else:
            self.near_pub.publish(Bool(data=True))     # no path to check along
            self.det.reset()
            if self.state in (mission.REPLANNING, mission.NO_PATH_RETRY, mission.BACKING_UP):
                # keep marks of real obstacles fresh while waiting
                seen = watch.nearby_off_map(pts, self.gm, axle, 1.5, self.p)
                if len(seen):
                    self.send(seen, now)

    def send(self, pts, now):
        self.gm.add_marks([(float(x), float(y)) for x, y in pts], now)
        msg = Float32MultiArray()
        msg.data = [float(v) for q in pts for v in q[:2]]
        self.obs_pub.publish(msg)

    def on_stop(self):
        self.log.close()


def main(args=None):
    run(LidarWatchNode, args)


if __name__ == '__main__':
    main()
