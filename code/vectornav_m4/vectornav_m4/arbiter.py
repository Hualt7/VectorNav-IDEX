"""Who gets to drive. Only the arbiter node writes /controller/cmd_vel, and it applies these rules."""
import math

from vectornav_m4.geometry import MIN_WZ

MOVING_STATES = ('DRIVING', 'BACKING_UP', 'APPROACH', 'PASSAGE')
PASSAGE_STATES = ('APPROACH', 'PASSAGE')      # v3.1: in these two the command comes from vn_passage on /vn/cmd_passage
# low_mode words that mean off. An unquoted off in a ROS yaml arrives as the bool false, so 'false' is off too.
LOW_OFF = ('off', 'false')


def low_on(p):
    """True when the low sensors may stop the robot (low_mode stop or full). Anything but off counts as on."""
    return str(p.low_mode).strip().lower() not in LOW_OFF


def arbitrate(now, p, estop=False, cam_stop=False, state='WAIT', cmd=None, cmd_t=None, rear_ok=True,
              watch_ok=False, state_ok=False, pose_ok=False, twin=False, low_stop=True):
    """cmd = (v, wz) from the follower, or from the passage node in APPROACH and PASSAGE (the node picks the one that
    goes with the state). Returns (v, wz, reason). First rule that applies wins.

    state_ok, pose_ok, watch_ok: the planner, the place on the map and the LiDAR watch are alive and fresh.
    They start as False, so a caller that leaves one out gets a stop.
    twin: a second set of our nodes is alive (an old TAB 3 that lost its tab). Then nobody drives.
    low_stop: /vn/low_stop is true, old or never came. Only used when low_mode is not off. Starts as True too.
    A command that is NaN or inf counts as no command, and so does one stamped ahead of the clock (clock set back).
    """
    stale = (cmd is None or cmd_t is None or not 0.0 <= now - cmd_t <= p.follow_timeout_s
             or not all(math.isfinite(c) for c in cmd))
    if estop:
        return 0.0, 0.0, 'estop'
    if twin:
        return 0.0, 0.0, 'twin'             # two planners or followers would both steer this robot
    if cam_stop and (stale or cmd[0] > 0.0):
        return 0.0, 0.0, 'camera'           # forward is blocked, reversing may still pass
    if low_stop and low_on(p) and (stale or cmd[0] > 0.0):
        return 0.0, 0.0, 'low'              # the same for the low sensors: a dead cable is a stop too
    if state not in MOVING_STATES:
        return 0.0, 0.0, 'state'
    if not state_ok:
        return 0.0, 0.0, 'planner'          # the planner went quiet while its last word was "drive"
    if not pose_ok:
        return 0.0, 0.0, 'pose'             # no fresh place on the map (the LiDAR watch cannot check then either)
    if not watch_ok:
        return 0.0, 0.0, 'lidar'            # no live LiDAR watch = no motion, forward or back
    if stale:
        return 0.0, 0.0, 'timeout'
    v, wz = cmd
    if v < 0.0 and not rear_ok:
        return 0.0, 0.0, 'rear'
    if state == 'BACKING_UP' and v > 0.0:
        return 0.0, 0.0, 'state'
    if state in PASSAGE_STATES and v < 0.0:
        return 0.0, 0.0, 'state'            # nobody reverses in the passage
    return v, wz, 'follow'


def slow_clamp(v, wz, near, p, v_last=None, dt=0.0):
    """Forward speed above speed_mps: back to speed_mps while near (a near flag is up, old or never came),
    and after that it climbs at most accel_mps2 from v_last, the speed sent the step before.
    wz is scaled by the same factor, so the steering angle and the curvature stay the same.
    It only ever lowers speed. Returns (v, wz, clamped)."""
    if v <= p.speed_mps:
        return v, wz, False
    cap = p.speed_mps
    if not near and v_last is not None:
        cap = max(p.speed_mps, v_last + p.accel_mps2 * max(0.0, dt))
    elif not near:
        cap = v
    if v <= cap:
        return v, wz, False
    wz2 = wz * cap / v
    if wz != 0.0 and abs(wz2) < MIN_WZ:
        wz2 = math.copysign(MIN_WZ, wz2)    # never an exact 0 while moving: Hiwonder would skip the servo
    return cap, wz2, True
