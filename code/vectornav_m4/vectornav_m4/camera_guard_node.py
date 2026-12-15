"""vn_camera_guard: the last line of defence. Stops the robot when anything is too close in front.

It only stops (16 Nov audit d): no marks and no new route of its own. When a stop holds cam_retry_s
the planner backs up and plans again. /vn/camera_near tells the arbiter to keep the slow speed.
v3.1: in APPROACH, FIND_DOT, PASSAGE (and the hold) the stop strip is pass_cam_half_m wide each side, the body
half width, so the passage walls 0.125 m out do not stop the robot."""
import math

from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

from vectornav_m4 import camera, mission
from vectornav_m4.ros_io import CsvLog, declare_all, run, sensor_qos, to_depth_m


class CameraGuardNode(Node):
    def __init__(self):
        super().__init__('vn_camera_guard')
        self.p, self.topics = declare_all(self)
        self.guard = camera.Guard(self.p)
        self.K = None
        self.last_img_t = None
        self.state = 'WAIT'
        self.log = CsvLog(self.topics['log_dir'], 'camera',
                          ['t', 'stop', 'n_close', 'n_near', 'valid_frac', 'nearest_m', 'near'])
        self.stop_pub = self.create_publisher(Bool, '/vn/camera_stop', 10)
        self.near_pub = self.create_publisher(Bool, '/vn/camera_near', 10)
        self.create_subscription(CameraInfo, self.topics['depth_info_topic'], self.on_info, sensor_qos())
        self.create_subscription(Image, self.topics['depth_topic'], self.on_depth, sensor_qos())
        self.create_subscription(String, '/vn/state', self.on_state, 10)
        self.create_timer(0.1, self.watchdog)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        if msg.data != self.state and (msg.data in mission.PHASE2_STATES) != (self.state in mission.PHASE2_STATES):
            self.get_logger().info('stop strip %.3f m each side (%s)' % (self.half(msg.data), msg.data))
        self.state = msg.data

    def half(self, state=None):
        state = self.state if state is None else state
        return self.p.pass_cam_half_m if state in mission.PHASE2_STATES else self.p.cam_half_m

    def on_info(self, msg):
        if self.K is None:
            k = msg.k
            self.K = (k[0], k[4], k[2], k[5])
            self.get_logger().info('depth camera fx %.1f fy %.1f cx %.1f cy %.1f, %d x %d'
                                   % (k[0], k[4], k[2], k[5], msg.width, msg.height))

    def on_depth(self, msg):
        if self.K is None:
            # no camera_info yet: guess from 57 deg wide, as measured in M3
            fx = (msg.width / 2.0) / math.tan(math.radians(28.5))
            self.K = (fx, fx, msg.width / 2.0, msg.height / 2.0)
            self.get_logger().warn('no camera_info, using fx %.0f from a 57 deg field of view' % fx)
        depth = to_depth_m(msg)
        if depth is None:
            self.get_logger().error('depth encoding %s not handled' % msg.encoding, throttle_duration_sec=5.0)
            return
        now = self.now()
        self.last_img_t = now
        a = camera.analyse(depth, *self.K, self.p, self.half())
        was_close = self.guard.stop and self.guard.reason == 'close'
        was = self.guard.stop
        stop = self.guard.update(a, now)
        near = self.guard.near(a)
        self.stop_pub.publish(Bool(data=bool(stop)))
        self.near_pub.publish(Bool(data=near))
        self.log.row(round(now, 2), int(stop), a['n_close'], a['n_near'], round(a['valid_frac'], 2),
                     round(a['nearest_m'], 3) if math.isfinite(a['nearest_m']) else '', int(near))
        if stop and self.guard.reason == 'close' and not was_close:
            self.get_logger().info('STOP: something %.2f m in front' % a['nearest_m'])
            self.log.flush()
        elif was and not stop:
            self.get_logger().info('clear again')

    def watchdog(self):
        # no pictures for cam_image_timeout_s = treat the view as blocked
        if self.last_img_t is None or self.now() - self.last_img_t > self.p.cam_image_timeout_s:
            self.guard.no_image(self.now(), self.last_img_t)
            self.stop_pub.publish(Bool(data=True))
            self.near_pub.publish(Bool(data=True))
            self.get_logger().warn('no depth images, holding the stop', throttle_duration_sec=5.0)

    def on_stop(self):
        self.log.close()


def main(args=None):
    run(CameraGuardNode, args)


if __name__ == '__main__':
    main()
