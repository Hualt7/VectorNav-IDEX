"""vn_low_sensors: the three low obstacle sensors on the Arduino. Publishes their ranges, the stop and near
flags, a status line and the sensor frames, and logs every line.

Started once in its own tab (vn_low_start.sh), not by m4.launch.py, and left running for the whole session.
It only reads the port, never writes to it, and opens nothing but an Arduino (USB vendor 2341).
The flags are sent in every low_mode. With low_mode off the arbiter ignores them.

v3.2, low_mode full (report M5 section 4.5): with the saved map and the robot's place on it, each reading is
judged: a mapped wall, or a new obstacle (under low_mark_max_m and no wall cell of the saved map inside the beam
within low_wall_match_m of the range). While an obstacle stop holds and the planner is DRIVING, a new obstacle
goes out as 3 points on /vn/obstacles with the source low, with "low" on /vn/replan. A stop on a wall reading
that lasts low_wall_hold_s is marked too. No map or no fresh pose: no marks, the stop works as in mode stop.
With low_mode off or stop the node never sends on these two topics.
The node reads low_mode once, when it starts. It says that mode on /vn/low_mode with every status line, so the
planner can refuse a goal when TAB 3 was started with another low_mode.
"""
import glob
import math
import os
import re
import select
import termios

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32MultiArray, String

from vectornav_m4 import low
from vectornav_m4.ros_io import MARK_LOW, CsvLog, TfPose, declare_all, map_qos, marks_msg, run

ARDUINO_VID = '2341'        # Arduino. The LiDAR adapter is 1a86:7523, the motor controller 1a86:55d4
NANO_EVERY = re.compile(r'arduino.*nano.?every', re.I)
TOPICS = ('/vn/low/left', '/vn/low/centre', '/vn/low/right')
FOV_RAD = 0.26              # beam about 15 deg
RATE_HZ = 20.0              # stop and near flags
STATUS_S = 0.5              # the status line is sent on a change and at least this often
REOPEN_S = 1.0              # look for the port again this often while it is missing


def usb_vendor(dev, sys_root='/sys'):
    """USB vendor id of a serial device such as /dev/ttyACM0 ('2341'), or None when /sys does not tell."""
    name = os.path.basename(os.path.realpath(dev))
    top = os.path.realpath(sys_root)
    d = os.path.realpath(os.path.join(sys_root, 'class', 'tty', name, 'device'))
    for _ in range(4):      # the interface first, then the USB device above it holds idVendor
        if not d.startswith(top + os.sep):
            break
        try:
            with open(os.path.join(d, 'idVendor')) as f:
                return f.read().strip().lower()
        except OSError:
            d = os.path.dirname(d)
    return None


def is_arduino(dev, dev_root='/dev', sys_root='/sys'):
    """(True, how) for a USB vendor 2341 device. When /sys does not tell: only if its by-id name says Nano Every."""
    vid = usb_vendor(dev, sys_root)
    if vid is not None:
        return vid == ARDUINO_VID, 'USB vendor %s' % vid
    real = os.path.realpath(dev)
    for n in sorted(glob.glob(os.path.join(dev_root, 'serial', 'by-id', '*'))):
        if os.path.realpath(n) == real and NANO_EVERY.search(os.path.basename(n)):
            return True, 'by-id name %s' % os.path.basename(n)
    return False, 'USB vendor not known'


def pick_port(want, dev_root='/dev', sys_root='/sys'):
    """(path, note) of the port to open, or (None, why not). Never anything but an Arduino."""
    if want and os.path.exists(want):
        ok, how = is_arduino(want, dev_root, sys_root)
        if not ok:
            return None, '%s (%s) is not an Arduino, %s: not opened' % (want, os.path.realpath(want), how)
        return want, '%s = %s, %s' % (want, os.path.realpath(want), how)
    found = {}
    for c in (sorted(glob.glob(os.path.join(dev_root, 'serial', 'by-id', '*')))
              + sorted(glob.glob(os.path.join(dev_root, 'ttyACM*')))):
        ok, how = is_arduino(c, dev_root, sys_root)
        if ok:
            found.setdefault(os.path.realpath(c), (c, how))
    if len(found) == 1:
        path, how = list(found.values())[0]
        return path, '%s is missing, found %s = %s, %s' % (want, path, os.path.realpath(path), how)
    if not found:
        return None, '%s is missing and no Arduino Nano Every is plugged in' % want
    return None, '%s is missing and %d Arduinos are plugged in (%s): set low_port' % (
        want, len(found), ', '.join(c for c, _ in found.values()))


def open_port(path):
    """Read only, 115200 8N1, raw. Echo off: the line rules of a tty would otherwise write back to the Arduino."""
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        a = termios.tcgetattr(fd)
        a[0] = 0                                                # iflag: no CR, break or flow control rules
        a[1] = 0                                                # oflag
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL      # 8N1, no modem lines
        a[3] = 0                                                # lflag: raw, no echo
        a[4] = a[5] = termios.B115200
        a[6][termios.VMIN] = 0
        a[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, a)
        termios.tcflush(fd, termios.TCIFLUSH)
    except (termios.error, OSError):
        os.close(fd)
        raise
    return fd


class LowPort:
    """Lines from the Arduino. Opens the port when it is there, and again after a cable pull."""

    def __init__(self, want, logger, dev_root='/dev', sys_root='/sys'):
        self.want, self.logger = want, logger
        self.dev_root, self.sys_root = dev_root, sys_root
        self.fd = None
        self.buf = b''
        self.synced = False         # the first piece after an open is part of a line: dropped
        self.next_try = 0.0
        self.why = ''

    def poll(self, now):
        """Complete lines read since the last call, and True when the port was just lost."""
        if self.fd is None:
            if now >= self.next_try:
                self.next_try = now + REOPEN_S
                self.open()
            if self.fd is None:
                return [], False
        lost = ''
        try:
            for _ in range(16):
                if not select.select([self.fd], [], [], 0)[0]:
                    break
                chunk = os.read(self.fd, 4096)
                if not chunk:
                    lost = 'the port closed'
                    break
                self.buf += chunk
        except OSError as e:
            lost = str(e)
        *lines, self.buf = self.buf.split(b'\n')
        if not self.synced and lines:
            lines = lines[1:]
            self.synced = True
        if len(self.buf) > low.MAX_LINE:
            self.buf = b''          # no line end for a long time: garbage
        if lost:
            self.close()
            self.logger.error('LOW SENSOR PORT LOST (%s). Cable pulled? Looking for it again every %.0f s.'
                              % (lost, REOPEN_S))
        return lines, bool(lost)

    def open(self):
        path, note = pick_port(self.want, self.dev_root, self.sys_root)
        if path is None:
            if note != self.why:
                self.logger.error('LOW SENSORS: no port. %s' % note)
            self.why = note
            return
        try:
            self.fd = open_port(path)
        except (OSError, termios.error) as e:
            note = 'cannot open %s (%s)' % (path, e)
            if note != self.why:
                self.logger.error('LOW SENSORS: %s' % note)
            self.why = note
            return
        self.buf, self.synced, self.why = b'', False, ''
        self.logger.info('LOW SENSORS: opened %s, read only, 115200 baud' % note)

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
        self.fd = None
        self.buf, self.synced = b'', False


class LowSensorNode(Node):
    def __init__(self):
        super().__init__('vn_low_sensors')
        self.p, self.topics = declare_all(self)
        self.mode, warn = low.mode_of(self.p.low_mode)
        if warn:
            self.get_logger().warn(warn)
        self.filter = low.LowFilter(self.p)
        self.state, self.state_t = '', None
        self.last_status, self.status_t = None, -1e9
        self.said = None                # (stop, why without the distance) last printed
        self.broken = 0
        self.rows = 0
        self.port = LowPort(self.p.low_port, self.get_logger())
        self.log = CsvLog(self.topics['log_dir'], 'low',
                          ['t', 'left_mm', 'centre_mm', 'right_mm', 'left_class', 'centre_class', 'right_class',
                           'stop', 'near', 'why', 'mark_x', 'mark_y', 'state'], self.p, self.topics)
        self.range_pubs = [self.create_publisher(Range, t, 10) for t in TOPICS]
        self.stop_pub = self.create_publisher(Bool, '/vn/low_stop', 10)
        self.near_pub = self.create_publisher(Bool, '/vn/low_near', 10)
        self.status_pub = self.create_publisher(String, '/vn/low_status', 10)
        self.mode_pub = self.create_publisher(String, '/vn/low_mode', 10)      # v3.2: the mode this tab runs in
        self.create_subscription(String, '/vn/state', self.on_state, 10)
        # v3.2 marks: only with low_mode full. In off and stop the node has no way to send a mark or a replan
        self.marker = low.Marker(self.p)
        self.tf = None
        self.no_mark_said = None        # why the last stop got no mark, already on the screen
        self.mark_error = ''
        if self.marker.on:
            self.tf = TfPose(self, self.p.pose_max_age_s)
            self.obs_pub = self.create_publisher(Float32MultiArray, '/vn/obstacles', 10)
            self.replan_pub = self.create_publisher(String, '/vn/replan', 10)
            self.create_subscription(OccupancyGrid, self.topics['map_topic'], self.on_map, map_qos())
        self.send_frames()
        self.create_timer(0.01, self.read)
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info('LOW MODE: %s (%s). Port setting %s, log %s'
                               % (self.mode, {'off': 'the arbiter ignores the low sensors, they still log',
                                              'stop': 'low sensors stop the robot',
                                              'full': 'low sensors stop the robot, mark new obstacles and ask '
                                                      'for a new route'}[self.mode],
                                  self.p.low_port, self.log.path))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        self.state, self.state_t = msg.data, self.now()

    def on_map(self, msg):
        """This tab outlives the map tab, so every /map message is looked at: a map that differs from the one in
        use (size, cell size, origin or walls) takes its place. The node holds no marks, so nothing is lost."""
        i = msg.info
        old = self.marker.wm
        try:
            wm = low.WallMap(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y,
                             msg.data, self.p)
        except Exception as e:      # a map we cannot read only costs the marks, never the stop
            if old is None:
                self.get_logger().error('LOW MARKS OFF: the saved map could not be read (%s). The stop still '
                                        'works.' % e)
            else:
                self.get_logger().error('a new map could not be read (%s): the wall check keeps the map it has'
                                        % e, throttle_duration_sec=5.0)
            return
        if old is not None and wm.same(old):
            return          # map_server latches the same map
        self.marker.set_map(wm)
        if old is None:
            self.get_logger().info('saved map %d x %d cells at %.3f m: low readings are checked against its walls'
                                   % (i.width, i.height, i.resolution))
        else:
            self.get_logger().warn('NEW MAP %d x %d cells at %.3f m: the wall check of the low readings now uses '
                                   'this map' % (i.width, i.height, i.resolution))

    def base_pose(self):
        """base_footprint on the map for the marks. None without the map or a fresh pose: then no marks."""
        if self.tf is None or self.marker.wm is None:
            return None
        try:
            b = self.tf.get(self.topics['map_frame'], self.topics['base_frame'])
            return b if b is not None and all(math.isfinite(v) for v in b) else None
        except Exception:       # whatever TF does, the line still goes to the stop filter
            return None

    def mission_state(self, now):
        # an old state (or one ahead of the clock) is not trusted: then all three sensors count
        if self.state_t is None or not 0.0 <= now - self.state_t <= self.p.state_timeout_s:
            return ''
        return self.state

    def send_frames(self):
        from tf2_ros import StaticTransformBroadcaster
        self.tf_pub = StaticTransformBroadcaster(self)
        stamp = self.get_clock().now().to_msg()
        out = []
        for frame, x, y, z, q in low.sensor_poses(self.p):
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.topics['base_frame']
            t.child_frame_id = frame
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = q
            out.append(t)
        self.tf_pub.sendTransform(out)

    def read(self):
        now = self.now()
        lines, lost = self.port.poll(now)
        for raw in lines:
            mm = low.parse_line(raw)
            if mm is None:
                text = raw.decode('ascii', 'replace').strip()
                if text.startswith('#'):
                    if not text.startswith('# raw '):
                        self.get_logger().info('Arduino: %s' % text)
                elif text:
                    self.broken += 1
                    self.get_logger().warn('broken line from the Arduino (%d so far): %r' % (self.broken, text[:40]),
                                           throttle_duration_sec=5.0)
                continue
            state = self.mission_state(now)
            base = self.base_pose()
            self.filter.update(now, mm, state, self.marker.judge(base))
            stamp = self.get_clock().now().to_msg()
            for i, pub in enumerate(self.range_pubs):
                pub.publish(self.range_msg(i, self.filter.r[i], stamp))
            self.row(now, mm, self.filter.cls)
            self.say(now)
            if self.marker.on:
                self.send_marks(now, state, base)
        if lost:
            self.filter.lost()
            self.tick()

    def send_marks(self, now, state, base):
        """v3.2: after the stop was decided and sent on, the marks of this line, if any. An error in here
        only switches the marks off for this line and says so, it never reaches the stop."""
        f = self.filter
        try:
            batch = self.marker.step(now, f, state, base)
            err = f.judge_error
        except Exception as e:
            batch, err = [], '%s: %s' % (type(e).__name__, e)
        if err and err != self.mark_error:
            self.get_logger().error('LOW MARKS: the wall check failed (%s). No mark from this reading, the stop '
                                    'still works.' % err)
        self.mark_error, f.judge_error = err, ''
        held = bool(f.stop and f.trigger) and state == low.MARK_STATE
        if not held:
            self.no_mark_said = None
        elif base is None:
            why = 'no saved map yet' if self.marker.wm is None else 'the place on the map is %s' % self.tf.why()
            if why != self.no_mark_said:
                self.get_logger().warn('LOW STOP WITHOUT A MARK: %s. The stop holds, no mark and no new route.' % why)
            self.no_mark_said = why
        if not batch:
            return
        # the stop flag first (a mark only comes from a held stop), so no one hears of the mark before the stop
        self.stop_pub.publish(Bool(data=True))
        self.obs_pub.publish(marks_msg([q for b in batch for q in b[3]], MARK_LOW))
        # the distance is from the rear axle, as in the LiDAR watch's request
        near = min(b[1] for b in batch) + self.p.low_x_m - self.p.rear_axle_x_m
        self.replan_pub.publish(String(data='low %.3f' % near))
        for i, r, kind, pts, first in batch:
            if not first:
                continue        # the same mark sent again while the stop holds: once in the log is enough
            x, y = pts[1]
            what = 'new obstacle' if kind == 'new' else 'a stop of %.1f s on a mapped wall' % self.p.low_wall_hold_s
            self.log.row(round(now, 3), '', '', '', '', '', '', int(f.stop), int(f.near(now)),
                         'mark %s %.2f m %s' % (low.NAMES[i], r, kind), round(x, 3), round(y, 3), state)
            self.get_logger().warn('LOW MARK: %s %.2f m, %s, marked at (%.2f, %.2f) on the map, asking for a new route'
                                   % (low.NAMES[i], r, what, x, y))
        self.log.flush()

    def range_msg(self, i, r, stamp):
        m = Range()
        m.header.stamp = stamp
        m.header.frame_id = low.FRAMES[i]
        m.radiation_type = Range.ULTRASOUND
        m.field_of_view = FOV_RAD
        m.min_range = float(self.p.low_min_m)
        m.max_range = float(self.p.low_max_m)
        m.range = float(r)
        return m

    def tick(self):
        now = self.now()
        f = self.filter
        stop = f.tick(now, self.mission_state(now))
        self.stop_pub.publish(Bool(data=bool(stop)))
        self.near_pub.publish(Bool(data=bool(f.near(now))))
        status = f.status(now)
        if status != self.last_status or now - self.status_t >= STATUS_S - 1e-9:
            self.status_pub.publish(String(data=status))
            self.mode_pub.publish(String(data=self.mode))
            self.last_status, self.status_t = status, now
        if self.say(now):
            self.row(now, ('', '', ''), ('', '', ''))

    def say(self, now):
        """One clear line when the stop flag changes or the reason does. True when it said something."""
        f = self.filter
        key = (f.stop, re.sub(r'\s*[0-9.]+ m$', '', f.why))
        if key == self.said:
            return False
        was = self.said
        self.said = key
        if f.stop:
            self.get_logger().warn('LOW STOP: %s' % f.why)
        elif was is not None:
            self.get_logger().info('LOW CLEAR: every counted sensor clear for %.1f s' % self.p.low_release_s)
        return True

    def row(self, now, mm, cls):
        f = self.filter
        self.log.row(round(now, 3), *mm, *cls, int(f.stop), int(f.near(now)), f.why, '', '',
                     self.mission_state(now))
        self.rows += 1
        if self.rows % 20 == 0:
            self.log.flush()            # about every 2 s: a killed container loses little of the evidence

    def on_stop(self):
        self.port.close()
        self.log.close()
        self.get_logger().info('stopped. log: %s' % self.log.path)


def main(args=None):
    run(LowSensorNode, args)


if __name__ == '__main__':
    main()
