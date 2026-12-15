"""vn_follower: pure pursuit along /vn/path. Sends its command to the arbiter, never to the robot."""
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Float32, String

from vectornav_m4 import follower
from vectornav_m4.geometry import base_to_axle
from vectornav_m4.ros_io import TfPose, declare_all, map_qos, run, yaw_from_quat


class FollowerNode(Node):
    def __init__(self):
        super().__init__('vn_follower')
        self.p, self.topics = declare_all(self)
        self.pp = follower.PurePursuit(self.p)
        self.state = 'WAIT'
        self.last_status = None
        self.back_limit, self.back_limit_t = None, None     # v3.2: how far the planner lets this reverse go
        self.tf = TfPose(self, self.p.pose_max_age_s)
        self.cmd_pub = self.create_publisher(Twist, '/vn/cmd_follow', 10)
        self.status_pub = self.create_publisher(String, '/vn/follow_status', 10)
        self.create_subscription(Path, '/vn/path', self.on_path, map_qos())
        self.create_subscription(String, '/vn/state', self.on_state, 10)
        self.create_subscription(Float32, '/vn/backup_limit', self.on_backup_limit, 10)
        self.create_timer(1.0 / self.p.rate_hz, self.tick)

    def on_path(self, msg):
        path = [(ps.pose.position.x, ps.pose.position.y, yaw_from_quat(ps.pose.orientation), 0.0)
                for ps in msg.poses]
        self.pp.set_path(path)
        self.last_status = None
        self.get_logger().info('new path, %d points' % len(path))

    def on_state(self, msg):
        if msg.data != self.state:
            if msg.data == 'BACKING_UP':
                self.pp.reset_backup()
            self.last_status = None
        self.state = msg.data

    def on_backup_limit(self, msg):
        self.back_limit, self.back_limit_t = float(msg.data), self.get_clock().now().nanoseconds * 1e-9

    def backup_limit(self, now):
        """backup_m, or what the planner said in the last follow_timeout_s (after a low mark: low_backup_max_m).
        Never more than the larger of these two settings, whatever came on the topic."""
        p = self.p
        if (self.back_limit_t is None or not 0.0 <= now - self.back_limit_t <= p.follow_timeout_s
                or not math.isfinite(self.back_limit) or self.back_limit <= 0.0):
            return p.backup_m
        # cut, not refused: 0.60 comes back from a Float32 as 0.6000000238
        return min(self.back_limit, max(p.backup_m, p.low_backup_max_m))

    def tick(self):
        if self.state not in ('DRIVING', 'BACKING_UP'):
            return
        b = self.tf.get(self.topics['map_frame'], self.topics['base_frame'])
        if b is None:
            # no pose, or an old one: send nothing, the arbiter stops the robot
            self.get_logger().warn('no command sent: the place on the map is %s' % self.tf.why(),
                                   throttle_duration_sec=5.0)
            return
        pose = base_to_axle(*b, self.p)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.state == 'DRIVING':
            v, wz, status, _ = self.pp.step(pose, now)      # time for cruise
        else:
            v, wz, status = self.pp.backup_step(pose, self.backup_limit(now))
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(wz)
        self.cmd_pub.publish(cmd)
        if status != self.last_status and status in (follower.ARRIVED, follower.OFF_PATH, follower.BACKED_UP):
            self.status_pub.publish(String(data=status))
            self.get_logger().info(status)
        self.last_status = status


def main(args=None):
    run(FollowerNode, args)


if __name__ == '__main__':
    main()
