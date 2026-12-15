"""vn_check.py: checks and settings for the new chassis. It never moves the robot.
  python3 ~/vn_check.py scan     what the LiDAR sees, by side of the robot
  python3 ~/vn_check.py turn     turn the robot by hand, it shows the turn
  python3 ~/vn_check.py ruler    type the ruler numbers, it works out our settings
  python3 ~/vn_check.py pose     where the robot is on the map
  python3 ~/vn_check.py finish   make the spot under the rear wheels the FINISH goal
"""
import math
import os
import re
import sys
import time

YAML = os.path.expanduser('~/ros2_ws/src/vectornav_m4/config/m4_params.yaml')
SIDES = ('FRONT', 'FRONT-LEFT', 'LEFT', 'BACK-LEFT', 'BACK', 'BACK-RIGHT', 'RIGHT', 'FRONT-RIGHT')
DEFAULTS = {'body_rear_m': 0.045, 'body_front_m': 0.195, 'cam_half_width_m': 0.13}    # not in the yaml yet


def get(name):
    m = re.search(r'^[ \t]*%s:[ \t]*([-+0-9.eE]+)' % re.escape(name), open(YAML).read(), re.M)
    return float(m.group(1)) if m else DEFAULTS.get(name)


def put(name, value):
    text = open(YAML).read()
    line = '    %s: %s' % (name, value)
    pat = re.compile(r'^[ \t]*%s:.*$' % re.escape(name), re.M)
    m = pat.search(text)
    new = pat.sub(lambda _: line, text, count=1) if m else text.rstrip('\n') + '\n' + line + '\n'
    if not os.path.exists(YAML + '.orig'):
        open(YAML + '.orig', 'w').write(text)      # the file as it was before the first change
    open(YAML, 'w').write(new)
    print('  saved  %s   (was: %s)' % (line.strip(), m.group(0).strip() if m else 'not in the file'))


def goals_with(entry):
    """The goals value with entry put in: a goal of the same name is replaced where it is (a new one goes
    first), every other goal (taught with vn_teach_goal.sh) is kept."""
    m = re.search(r'^[ \t]*goals:[ \t]*["\']?([^"\'\n#]*)', open(YAML).read(), re.M)
    parts = [g.strip() for g in (m.group(1) if m else '').split(';') if ':' in g]
    name = entry.split(':', 1)[0].upper()
    names = [g.split(':', 1)[0].strip().upper() for g in parts]
    if name in names:
        parts[names.index(name)] = entry
    else:
        parts.insert(0, entry)
    return '"%s"' % '; '.join(parts)


def start_pose():
    """START as x, y (m) and heading (rad) of the robot: where mapping began, or the spot kept by vn_start_here.sh."""
    path = os.path.join(os.path.expanduser(os.environ.get('VN_LOGS', '~/m4_logs')), 'vn_start_pose.txt')
    try:
        v = open(path).read().split()
        return float(v[0]), float(v[1]), math.radians(float(v[2]))
    except (OSError, ValueError, IndexError):
        return 0.0, 0.0, 0.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def sides(ranges, angle_min, inc, yaw):
    """Per side: [beams, no reading, closer than 0.30 m, nearest thing beyond 0.30 m]."""
    rows = [[0, 0, 0, float('inf')] for _ in SIDES]
    for i, r in enumerate(ranges):
        row = rows[int(((math.degrees(angle_min + i * inc + yaw) + 22.5) % 360.0) // 45.0) % 8]
        row[0] += 1
        if not math.isfinite(r) or r <= 0.02:
            row[1] += 1
        elif r < 0.30:
            row[2] += 1
        else:
            row[3] = min(row[3], r)
    return rows


class Ros:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from tf2_ros import Buffer, TransformListener
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node('vn_check')
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self.node)

    def spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)

    def tf(self, target, source, secs=8.0):
        """(x, y, yaw) of frame source seen from frame target, or None after secs."""
        from rclpy.time import Time
        end = time.time() + secs
        while True:
            self.spin(0.2)
            try:
                t = self.buf.lookup_transform(target, source, Time()).transform
                return t.translation.x, t.translation.y, yaw_of(t.rotation)
            except Exception:
                if time.time() > end:
                    return None

    def lidar(self):
        """One /scan_raw message and where the software believes the LiDAR sits."""
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        got = []
        self.node.create_subscription(LaserScan, '/scan_raw', got.append, qos_profile_sensor_data)
        end = time.time() + 8.0
        while not got and time.time() < end:
            self.spin(0.1)
        if not got:
            print('No /scan_raw message in 8 s. The drivers are not running.')
            return None, None
        return got[-1], self.tf('base_footprint', got[-1].header.frame_id)


def scan(ros):
    m, tf = ros.lidar()
    if m is None:
        return
    inc, step = m.angle_increment, abs(math.degrees(m.angle_increment))
    print('LiDAR frame %s: %d beams, %.2f deg apart (angle_increment %.5f rad).'
          % (m.header.frame_id, len(m.ranges), step, inc))
    if tf is None:
        print('NO transform base_footprint -> %s. The sides below are the LiDAR\'s own.' % m.header.frame_id)
    else:
        print('The software believes the LiDAR sits at x %+.3f m, y %+.3f m, turned %+.1f deg.'
              % (tf[0], tf[1], math.degrees(tf[2])))
    print('%-12s %6s %11s %15s %14s' % ('side', 'beams', 'no reading', 'under 0.30 m', 'nearest thing'))
    for name, (n, none, close, near) in zip(SIDES, sides(m.ranges, m.angle_min, inc, tf[2] if tf else 0.0)):
        print('%-12s %6d %11d %6d (%3.0f deg) %14s'
              % (name, n, none, close, close * step, '%.2f m' % near if near < 1e9 else 'nothing'))


def turn(ros):
    a = ros.tf('odom', 'base_footprint')
    if a is None:
        print('No odom -> base_footprint transform. The drivers are not running.')
        return
    print('Turn the robot a quarter turn to ITS LEFT by hand now. You have 10 seconds.')
    total, last = 0.0, a[2]
    for _ in range(10):
        ros.spin(0.8)
        b = ros.tf('odom', 'base_footprint', 0.2)
        if b is not None:
            total += math.atan2(math.sin(b[2] - last), math.cos(b[2] - last))
            last = b[2]
        print('  yaw %+6.1f deg' % math.degrees(total))
    deg = math.degrees(total)
    if deg > 30.0:
        print('GOOD: a left turn counts up (%+.0f deg).' % deg)
    elif deg < -30.0:
        print('WRONG WAY: a left turn counted down (%+.0f deg). Do not map. Send this.' % deg)
    else:
        print('No clear turn seen (%+.0f deg). Run it again and turn a full quarter turn.' % deg)


def ruler(ros):
    m, tf = ros.lidar()
    if tf is None:
        print('No LiDAR transform, so the rear axle number cannot be worked out. Send this.')
        return

    def ask(text, lo, hi):
        while True:
            try:
                v = float(input('  %s: ' % text))
            except ValueError:
                v = None
            if v is not None and lo <= v <= hi:
                return v / 100.0
            print('    that should be a number from %g to %g (cm). Try again.' % (lo, hi))
    print('Type each ruler number in cm, then Enter.')
    b = ask('B  rear wheel centres to the LiDAR centre (minus if the LiDAR is behind them)', -15, 30)
    new = [('rear_axle_x_m', tf[0] - b),
           ('camera_x_from_axle_m', ask('C  rear wheel centres to the front of the camera', 5, 40)),
           ('cam_height_m', ask('D  floor to the middle of the camera lens', 3, 30)),
           ('body_half_width_m', ask('E  widest point of the robot, side to side', 12, 40) / 2.0),
           ('body_rear_m', ask('F  rear wheel centres to the very back of the robot', 0, 25)),
           ('body_front_m', ask('G  rear wheel centres to the very front of the robot', 10, 45))]
    half, front = new[3][1], new[5][1]
    grow = math.hypot((new[4][1] + front) / 4.0, half) + (get('margin_m') or 0.05)
    # two settings that must follow the body size: the LiDAR watch strip and the camera strip
    new += [('watch_path_half_m', max(0.18, round(grow + 0.02, 3))),
            ('cam_half_width_m', max(0.13, round(half + 0.035, 3)))]
    print('LiDAR x in the robot model: %+.4f m. Old number -> new number:' % tf[0])
    for name, v in new:
        print('  %-22s %7.3f -> %7.3f' % (name, get(name), v))
    print('Walls are grown by %.3f m. The planner needs gaps wider than about %.2f m.' % (grow, 2.0 * grow))
    if half > 0.11:
        print('NOTE: wider than 22 cm. The camera cannot see past the corners of the robot.')
    if front - new[1][1] > 0.08:
        print('NOTE: the robot sticks out more than 8 cm in front of the camera.')
    if input('Write these 8 numbers into m4_params.yaml (y or n): ').strip().lower() == 'y':
        for name, v in new:
            put(name, '%.3f' % v)
        print('Done. They are used the next time the mission tab starts.')
    else:
        print('Nothing was changed.')


def pose(ros, set_finish):
    b = ros.tf('map', 'base_footprint')
    if b is None:
        print('No map -> base_footprint transform. The map tab is not running, or it has no pose yet.')
        return
    r = get('rear_axle_x_m')
    ax, ay = b[0] + r * math.cos(b[2]), b[1] + r * math.sin(b[2])
    print('Robot on the map: x %+.3f m, y %+.3f m, heading %+.1f deg.' % (b[0], b[1], math.degrees(b[2])))
    sx, sy, sh = start_pose()       # the rear wheels stood r behind this point when the robot was on START
    far = math.hypot(ax - (sx + r * math.cos(sh)), ay - (sy + r * math.sin(sh)))
    print('Rear wheels: x %+.2f, y %+.2f. That is %.2f m from the START mark in a straight line.' % (ax, ay, far))
    if set_finish and far < 0.30:
        print('The robot is still at START, so FINISH was NOT changed. Drive to FINISH first.')
    elif set_finish:
        put('goals', goals_with('FINISH:%.2f,%.2f,0' % (ax, ay)))
        print('FINISH is now the spot under the rear wheels. It is used the next time the mission tab starts.')
    elif far >= 0.30:
        print('Only when this spot is a NEW START:  bash ~/vn_scripts/vn_start_here.sh')


def main():
    modes = {'scan': scan, 'turn': turn, 'ruler': ruler,
             'pose': lambda r: pose(r, False), 'finish': lambda r: pose(r, True)}
    if len(sys.argv) < 2 or sys.argv[1] not in modes:
        print(__doc__)
        return
    ros = Ros()
    try:
        modes[sys.argv[1]](ros)
    except KeyboardInterrupt:
        print('\nstopped')
    finally:
        try:
            ros.rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
