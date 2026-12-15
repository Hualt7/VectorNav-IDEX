"""Test T1: how good is the odometry? Drives a set pattern and compares /odom_raw, /odom and the IMU.

    ros2 run vectornav_m4 odom_check --ros-args -p mode:=straight     # 2.0 m straight, then tape-measure
    ros2 run vectornav_m4 odom_check --ros-args -p mode:=turns        # four 90 deg left turns by the IMU
"""
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from vectornav_m4.geometry import steer_to_wz
from vectornav_m4.ros_io import CsvLog, param, run, sensor_qos, yaw_from_quat


class OdomCheck(Node):
    def __init__(self):
        super().__init__('vn_odom_check')
        self.mode = param(self, 'mode', 'straight')
        self.v = param(self, 'speed_mps', 0.15)
        self.dist = param(self, 'distance_m', 2.0)
        self.real = param(self, 'real_speed_mps', 0.137)     # M3: 0.137 m/s when 0.15 is sent
        self.turns = param(self, 'turns', 4)
        self.steer = math.radians(param(self, 'steer_deg', 28.0))
        self.L = param(self, 'wheelbase_cmd_m', 0.145)
        self.trim = math.radians(param(self, 'steer_trim_deg', 0.0))
        self.pub = self.create_publisher(Twist, param(self, 'cmd_topic', '/controller/cmd_vel'), 10)
        self.first = {}
        self.last = {}
        self.turned = {}     # yaw added up without wrapping, per odometry topic
        self.imu_yaw, self.imu_t = 0.0, None
        for name in ('/odom_raw', '/odom'):
            self.create_subscription(Odometry, name, lambda m, n=name: self.on_odom(n, m), sensor_qos())
        self.create_subscription(Imu, param(self, 'imu_topic', '/imu'), self.on_imu, sensor_qos())
        self.log = CsvLog(param(self, 'log_dir', '~/m4_logs'), 'odom_check_' + self.mode,
                          ['t', 'imu_yaw_deg', 'raw_x', 'raw_y', 'raw_yaw_deg', 'odom_x', 'odom_y', 'odom_yaw_deg'])
        self.t0 = time.time() + 2.0      # 2 s to collect the starting values
        self.turn_start = None
        self.done_turns = 0
        self.finished = False
        self.create_timer(0.05, self.step)
        self.get_logger().info('mode %s: starting in 2 s, keep clear' % self.mode)

    def on_odom(self, name, m):
        p = m.pose.pose
        val = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        if name in self.last:
            d = val[2] - self.last[name][2]
            self.turned[name] = self.turned.get(name, 0.0) + math.atan2(math.sin(d), math.cos(d))
        self.first.setdefault(name, val)
        self.last[name] = val

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_t is not None and 0 < t - self.imu_t < 0.5:
            self.imu_yaw += m.angular_velocity.z * (t - self.imu_t)
        self.imu_t = t

    def step(self):
        if self.finished:
            return
        now = time.time()
        cmd = Twist()
        if now >= self.t0:
            if self.mode == 'straight':
                if now - self.t0 < self.dist / self.real:
                    cmd.linear.x = self.v
                    cmd.angular.z = steer_to_wz(self.v, self.trim, self.L)
                else:
                    return self.finish()
            else:
                if self.turn_start is None:
                    self.turn_start = self.imu_yaw
                if self.imu_yaw - self.turn_start >= math.radians(90.0) - math.radians(6.0):
                    self.done_turns += 1
                    self.turn_start = None
                    if self.done_turns >= self.turns:
                        return self.finish()
                cmd.linear.x = self.v
                cmd.angular.z = steer_to_wz(self.v, self.steer + self.trim, self.L)
        self.pub.publish(cmd)
        r = self.last.get('/odom_raw', ('', '', ''))
        o = self.last.get('/odom', ('', '', ''))
        self.log.row(round(now, 3), round(math.degrees(self.imu_yaw), 2), *r[:2],
                     math.degrees(r[2]) if r[2] != '' else '', *o[:2], math.degrees(o[2]) if o[2] != '' else '')

    def finish(self):
        for _ in range(5):
            self.pub.publish(Twist())
            time.sleep(0.02)
        self.finished = True
        self.log.close()
        lines = ['IMU turned %.1f deg' % math.degrees(self.imu_yaw)]
        for name in ('/odom_raw', '/odom'):
            if name in self.first:
                a, b = self.first[name], self.last[name]
                lines.append('%s: moved %.3f m (start to end), turned %.1f deg' % (
                    name, math.hypot(b[0] - a[0], b[1] - a[1]), math.degrees(self.turned.get(name, 0.0))))
            else:
                lines.append('%s: no messages' % name)
        lines.append('now tape-measure how far the rear axle moved. log: %s' % self.log.path)
        for ln in lines:
            self.get_logger().info(ln)

    def on_stop(self):
        if not self.finished:
            self.finish()


def main(args=None):
    run(OdomCheck, args)


if __name__ == '__main__':
    main()
