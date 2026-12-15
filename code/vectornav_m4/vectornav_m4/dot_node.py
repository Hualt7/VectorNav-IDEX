"""vn_dot (v3.1): looks for the red dot in the colour image, checks it with the depth image, counts the frames.

/vn/dot_seen (Bool): the dot in dot_frames frames in a row. /vn/dot (String): found,in_row,depth_m,cx,cy,why
with every colour frame, for the passage node (the depth gives the distance to the surface) and the screen.
Log run_*_dot.csv, one row per colour frame (DOT-01 counts them). It never drives.
"""
import math

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from vectornav_m4 import dot
from vectornav_m4.ros_io import CsvLog, declare_all, run, sensor_qos, to_bgr, to_depth_m

DEPTH_FRESH_S = 0.5


class DotNode(Node):
    def __init__(self):
        super().__init__('vn_dot')
        self.p, self.topics = declare_all(self)
        self.counter = dot.Counter(self.p)
        self.depth, self.depth_t = None, None
        self.last_img_t = None
        self.frames = 0
        self.was_seen = False
        self.enc_said = set()
        self.log = CsvLog(self.topics['log_dir'], 'dot',
                          ['t', 'found', 'in_row', 'cx', 'cy', 'area', 'circ', 'depth_m', 'size', 'height_m', 'why'])
        self.seen_pub = self.create_publisher(Bool, '/vn/dot_seen', 10)
        self.dot_pub = self.create_publisher(String, '/vn/dot', 10)
        self.create_subscription(Image, self.topics['rgb_topic'], self.on_rgb, sensor_qos())
        self.create_subscription(Image, self.topics['depth_topic'], self.on_depth, sensor_qos())
        self.create_timer(0.5, self.watchdog)
        self.get_logger().info('vn_dot ready: a red disc %.2f m wide, centre %.2f m up, roundness %.2f or more, '
                               '%d frames in a row, log %s' % (self.p.dot_diameter_m, self.p.dot_height_m,
                                                               self.p.dot_round_min, self.p.dot_frames, self.log.path))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_depth(self, msg):
        d = to_depth_m(msg)
        if d is None:
            if 'depth' not in self.enc_said:
                self.enc_said.add('depth')
                self.get_logger().error('depth encoding %s not handled' % msg.encoding)
            return
        self.depth, self.depth_t = d, self.now()

    def on_rgb(self, msg):
        now = self.now()
        bgr = to_bgr(msg)
        if bgr is None:
            if 'rgb' not in self.enc_said:
                self.enc_said.add('rgb')
                self.get_logger().error('colour encoding %s not handled' % msg.encoding)
            return
        self.last_img_t = now
        depth = self.depth if self.depth_t is not None and 0.0 <= now - self.depth_t <= DEPTH_FRESH_S else None
        found, b = dot.find_dot(bgr, depth, self.p)
        seen = self.counter.update(found)
        self.publish(found, b)
        f = lambda q: '' if q is None else round(q, 3)      # noqa: E731
        self.log.row(round(now, 3), int(found), self.counter.in_row, f(b['cx']), f(b['cy']), f(b['area']),
                     f(b['circ']), f(b['depth']), f(b['size']), f(b['height']), b['why'])
        self.frames += 1
        if seen and not self.was_seen:
            self.get_logger().info('DOT SEEN: %d frames in a row, %s m away (%s)'
                                   % (self.counter.in_row, f(b['depth']), b['why']))
        elif self.was_seen and not seen:
            self.get_logger().info('dot lost (%s)' % b['why'])
        self.was_seen = seen
        if self.frames % 20 == 0:
            self.log.flush()

    def publish(self, found, b):
        self.seen_pub.publish(Bool(data=bool(self.counter.seen)))
        depth = b['depth'] if b['depth'] is not None else float('nan')
        self.dot_pub.publish(String(data='%d,%d,%.3f,%.3f,%.3f,%s'
                                    % (int(found), self.counter.in_row, depth, b['cx'], b['cy'], b['why'])))

    def watchdog(self):
        # no colour images for cam_image_timeout_s: the dot is not seen
        if self.last_img_t is None or self.now() - self.last_img_t > self.p.cam_image_timeout_s:
            self.counter.reset()
            self.was_seen = False
            self.seen_pub.publish(Bool(data=False))
            self.get_logger().warn('no colour images', throttle_duration_sec=5.0)

    def on_stop(self):
        self.log.close()


def main(args=None):
    run(DotNode, args)


if __name__ == '__main__':
    main()
