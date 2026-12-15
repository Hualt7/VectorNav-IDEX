"""Small maths shared by the planner, follower and guards."""
import math

HIWONDER_MAX_STEER = math.radians(29.0)   # their clamp turns anything larger into a 29 deg LEFT turn
MIN_WZ = 1e-6                             # their controller skips the servo when angular.z is exactly 0


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def steer_to_wz(v, delta, wheelbase):
    """Same as M3: the angular.z that makes Hiwonder's controller set steering angle delta."""
    delta = max(-HIWONDER_MAX_STEER, min(HIWONDER_MAX_STEER, delta))
    wz = v * math.tan(delta) / wheelbase
    if v != 0.0 and abs(wz) < MIN_WZ:
        wz = math.copysign(MIN_WZ, wz)
    return wz


_TABLE_CACHE = {}


def steer_table(text):
    """'10:1.05,20:0.65,28:0.40' -> [(real curvature 1/m, commanded angle rad)], sorted, starting at (0, 0)."""
    text = str(text or '').strip()
    if text in _TABLE_CACHE:
        return _TABLE_CACHE[text]
    pts = [(0.0, 0.0)]
    for item in text.split(','):
        item = item.strip()
        if not item:
            continue
        deg, radius = item.split(':')
        pts.append((1.0 / float(radius), math.radians(float(deg))))
    pts.sort()
    _TABLE_CACHE[text] = pts
    return pts


def _interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + t * (ys[i] - ys[i - 1])
    # beyond the last point: continue the last slope
    t = (x - xs[-2]) / (xs[-1] - xs[-2])
    return ys[-2] + t * (ys[-1] - ys[-2])


def curvature_to_cmd(v, kappa, p):
    """Wanted path curvature -> (v, angular.z), corrected for how the real robot turns.

    2 Nov circle tests: 10 deg -> R 1.05 m, 20 deg -> 0.65 m, 28 deg -> 0.40 m (bicycle model says
    0.82 / 0.40 / 0.27), so the commanded angle comes from that table (steer_table, interpolated).
    With an empty table the old single gain is used (M3: curvature_gain 0.70 at 28 deg).
    """
    k_max = math.tan(math.radians(p.max_steer_deg)) / p.wheelbase_cmd_m
    table = steer_table(p.steer_table)
    if len(table) > 1:
        ks = [t[0] for t in table]
        ds = [t[1] for t in table]
        delta = math.copysign(_interp(abs(kappa), ks, ds), kappa)
        delta = max(-math.radians(p.max_steer_deg), min(math.radians(p.max_steer_deg), delta))
    else:
        k_cmd = kappa / p.curvature_gain
        k_cmd = max(-k_max, min(k_max, k_cmd))
        delta = math.atan(p.wheelbase_cmd_m * k_cmd)
    delta += math.radians(p.steer_trim_deg)
    return v, steer_to_wz(v, delta, p.wheelbase_cmd_m)


def cmd_to_real_curvature(v, wz, p):
    """What the real robot does with a command (for the simulators): the inverse of the table."""
    if abs(v) < 1e-6:
        return 0.0
    delta = math.atan(wz * p.wheelbase_cmd_m / v) - math.radians(p.steer_trim_deg)
    table = steer_table(p.steer_table)
    if len(table) > 1:
        ks = [t[0] for t in table]
        ds = [t[1] for t in table]
        return math.copysign(_interp(abs(delta), ds, ks), delta)
    return (wz / v) * p.curvature_gain


def base_to_axle(x, y, yaw, p):
    """Pose of base_footprint -> pose of the rear axle centre."""
    return x + p.rear_axle_x_m * math.cos(yaw), y + p.rear_axle_x_m * math.sin(yaw), yaw


def to_robot(px, py, pose):
    """Map point -> robot frame (x ahead, y left) of pose (x, y, yaw)."""
    dx, dy = px - pose[0], py - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy
