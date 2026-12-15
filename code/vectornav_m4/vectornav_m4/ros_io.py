"""Small helpers shared by our nodes: params, QoS, TF pose, images, logs."""
import csv
import dataclasses
import json
import math
import os
import time

import numpy as np

from vectornav_m4.params import Params

TOPICS = {
    'map_topic': '/map',
    'scan_topic': '/scan_raw',
    'depth_topic': '/ascamera/camera_publisher/depth0/image_raw',
    'depth_info_topic': '/ascamera/camera_publisher/depth0/camera_info',
    'rgb_topic': '/ascamera/camera_publisher/rgb0/image',
    'cmd_topic': '/controller/cmd_vel',
    'goal_topic': '/goal_pose',
    'map_frame': 'map',
    'base_frame': 'base_footprint',
    'log_dir': '~/m4_logs',
}


def param(node, name, default):
    # dynamic typing so "kd: 1" in the yaml does not crash a float param
    from rcl_interfaces.msg import ParameterDescriptor
    val = node.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value
    if isinstance(default, bool):
        return val if isinstance(val, bool) else str(val).lower() in ('1', 'true', 'yes')
    return type(default)(val)


def declare_all(node):
    """Declare every setting as a ROS parameter and read them back."""
    p = Params()
    for f in dataclasses.fields(Params):
        setattr(p, f.name, param(node, f.name, getattr(p, f.name)))
    topics = {k: param(node, k, v) for k, v in TOPICS.items()}
    return p, topics


def map_qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def sensor_qos():
    from rclpy.qos import qos_profile_sensor_data
    return qos_profile_sensor_data


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


FUTURE_S = 5.0      # a stamp this far ahead of the clock is refused too (AMCL is 1.0 s ahead, mapping 0.2 s)


class TfPose:
    """Latest pose of one frame in another, from TF. None until TF has it, and None when it is too old."""

    def __init__(self, node, max_age_s):
        from tf2_ros import Buffer, TransformListener
        self.node = node
        self.max_age_s = float(max_age_s)   # pose_max_age_s; 0 = no age check
        self.age = None                     # age in s of the last transform get() looked at
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, node)

    def get(self, target, source):
        from rclpy.time import Time
        self.age = None
        try:
            t = self.buf.lookup_transform(target, source, Time())
        except Exception:   # not there yet, or a frame is missing
            return None
        if self.max_age_s > 0.0:
            # the stamp is the newest time the whole chain has: a dead AMCL or odometry makes it stand still
            st = t.header.stamp
            self.age = self.node.get_clock().now().nanoseconds * 1e-9 - (st.sec + st.nanosec * 1e-9)
            # far in the future is as bad as old: after a clock jump a frozen pose would look new for ever
            if self.age > self.max_age_s or self.age < -FUTURE_S:
                return None
        tr, q = t.transform.translation, t.transform.rotation
        return tr.x, tr.y, yaw_from_quat(q)

    def why(self):
        """Why the last get() gave None, as the end of the sentence 'the place on the map is ...'."""
        if self.age is None:
            return 'not known yet'
        if self.age > 100.0:
            return 'stamped far off (were the drivers started without sim:=false?)'
        if self.age < -FUTURE_S:
            return 'stamped %.0f s ahead of the clock (did the clock jump?)' % -self.age
        return '%.1f s old' % self.age


def to_depth_m(msg):
    """Depth image -> float metres. 16UC1 is mm, 32FC1 is m."""
    h, w, enc = msg.height, msg.width, msg.encoding.lower()
    if enc in ('16uc1', 'mono16'):
        dt = np.dtype('>u2' if msg.is_bigendian else '<u2')
        d = np.frombuffer(msg.data, dtype=dt).reshape(h, msg.step // 2)[:, :w]
        return d.astype(np.float32) / 1000.0
    if enc == '32fc1':
        dt = np.dtype('>f4' if msg.is_bigendian else '<f4')
        return np.frombuffer(msg.data, dtype=dt).reshape(h, msg.step // 4)[:, :w].astype(np.float32)
    return None


def to_bgr(msg):
    """Colour sensor_msgs/Image -> (H, W, 3) BGR uint8 array, None if the encoding is not handled (M3 decoder)."""
    h, w, enc = msg.height, msg.width, msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('rgb8', 'bgr8'):
        img = buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        return img[:, :, ::-1] if enc == 'rgb8' else img
    if enc in ('rgba8', 'bgra8'):
        img = buf.reshape(h, msg.step)[:, :w * 4].reshape(h, w, 4)
        return img[:, :, [2, 1, 0]] if enc == 'rgba8' else img[:, :, :3]
    if enc in ('yuv422', 'uyvy', 'yuyv', 'yuv422_yuy2'):
        import cv2
        code = cv2.COLOR_YUV2BGR_UYVY if enc in ('yuv422', 'uyvy') else cv2.COLOR_YUV2BGR_YUYV
        return cv2.cvtColor(buf.reshape(h, msg.step)[:, :w * 2].reshape(h, w, 2), code)
    return None


def parse_goals(text):
    """'FINISH:3.2,1.5,90; MID:1,2,0' -> {'FINISH': (3.2, 1.5, rad(90)), ...}. Heading in degrees.

    An optional 4th number is that goal's own heading tolerance in degrees: 'ENTRANCE:1,2,45,10' ->
    (1.0, 2.0, rad(45), 10.0). Without it the goal stays 3 numbers and the planner uses goal_heading_tol_deg.
    """
    out = {}
    for part in text.split(';'):
        if ':' not in part:
            continue
        name, nums = part.split(':', 1)
        vals = [float(v) for v in nums.split(',')]
        yaw = math.radians(vals[2]) if len(vals) > 2 else 0.0
        goal = (vals[0], vals[1], yaw)
        if len(vals) > 3:
            goal += (vals[3],)
        out[name.strip().upper()] = goal
    return out


def points_to_array(msg):
    """Float32MultiArray [x0, y0, x1, y1, ...] -> list of (x, y)."""
    d = list(msg.data)
    return [(d[i], d[i + 1]) for i in range(0, len(d) - 1, 2)]


# /vn/obstacles (v3.2): the data is still x0, y0, x1, y1, ... The label of the first layout dimension says who
# sent the marks. The LiDAR watch leaves the layout empty, as it always did, and that reads as ''.
MARK_LOW = 'low'                # marks of the low sensors: kept for the whole run
MARK_FORGET_LOW = 'forget_low'  # no points: the planner dropped its low marks, every copy of the marks does the same


def marks_msg(points, source=''):
    """[(x, y), ...] -> the Float32MultiArray for /vn/obstacles, with the source in the layout label."""
    from std_msgs.msg import Float32MultiArray, MultiArrayDimension
    msg = Float32MultiArray()
    msg.data = [float(v) for q in points for v in q[:2]]
    if source:
        dim = MultiArrayDimension()
        dim.label, dim.size, dim.stride = str(source), len(points), 2
        msg.layout.dim = [dim]
    return msg


def mark_source(msg):
    """Who sent this /vn/obstacles message: 'low', 'forget_low', or '' (the LiDAR watch, or any older sender)."""
    try:
        dim = msg.layout.dim
        return str(dim[0].label) if len(dim) else ''
    except (AttributeError, IndexError, TypeError):
        return ''


class CsvLog:
    """One CSV per node per run in log_dir, plus the settings used, like M3."""

    def __init__(self, log_dir, name, header, p=None, topics=None):
        d = os.path.expanduser(log_dir)
        os.makedirs(d, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.path = os.path.join(d, 'run_%s_%s.csv' % (stamp, name))
        self.f = open(self.path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(header)
        if p is not None:
            # worked out from the body size, not set in the yaml
            derived = {k: round(getattr(p, k), 4) for k in ('inflate_m', 'watch_half_m', 'cam_half_m')}
            with open(self.path.replace('.csv', '_params.json'), 'w') as jf:
                json.dump({'params': dataclasses.asdict(p), 'topics': topics or {}, 'derived': derived}, jf, indent=1)

    def row(self, *vals):
        self.w.writerow(vals)

    def flush(self):
        self.f.flush()

    def close(self):
        self.f.close()


_stop_signals = []      # the signals that asked this node to stop, in the order they came


def init_ros(args):
    import signal
    import rclpy
    # keep our own Ctrl-C so the arbiter can still send a stop command
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)
    del _stop_signals[:]

    # Ctrl+C, kill, pkill and a closed terminal all go through the stop in run().
    # Only the FIRST signal counts. ros2 launch passes a Ctrl+C on a second time, and people press it twice:
    # a second signal must never cut the stop commands short.
    def _stop_sig(signum, frame):
        _stop_signals.append(signum)
        if len(_stop_signals) == 1:
            raise KeyboardInterrupt
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _stop_sig)


def run(node_cls, args=None):
    import rclpy
    init_ros(args)
    node = node_cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        _stop_signals.append(0)         # from here on no signal can interrupt the stop
        if hasattr(node, 'on_stop'):
            node.on_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
