"""v3 fixes from the saved-map audit of 16 Nov. One test per finding, built from the audit's own case.

(a) a camera hold after an image gap, (b) a failed plan says why on the screen, (c) the start check before go,
(d) the camera only stops; then the camera near flag and the new settings.
"""
import math
import os

import numpy as np
import yaml

from fake_world import DT, P, World, fake_ros, sim_nav
from vectornav_m4 import camera, camera_guard_node, mission, planner_node
from vectornav_m4.gridmap import GridMap
from vectornav_m4.hybrid_astar import PlanResult
from vectornav_m4.params import Params

from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, String

HERE = os.path.dirname(os.path.abspath(__file__))
GO_T = P.goal_hold_s + 0.5      # a goal sent sooner than goal_hold_s is dropped
DEPTH = '/ascamera/camera_publisher/depth0/image_raw'
INFO = '/ascamera/camera_publisher/depth0/camera_info'
CAM_W, CAM_H = 160, 120
FX = (CAM_W / 2) / math.tan(math.radians(28.5))


def package_yaml():
    with open(os.path.join(HERE, '..', 'config', 'm4_params.yaml')) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def lines(node, level=None):
    return [ln for lv, ln in node.logger.lines if level is None or lv == level]


# the start of the 16 Nov course as the audit read it: a wall right behind START in map column 1
# (x -0.21 to -0.16), a hall 0.9 m wide ahead (0.3 to 0.5 m each side), unknown cells outside the hall

RES = 0.05
OX, OY = -0.26, -1.0
MW, MH = 100, 40            # 5 m x 2 m


def _fill(g, x0, y0, x1, y1, v):
    i0, i1 = int(round((x0 - OX) / RES)), int(round((x1 - OX) / RES))
    j0, j1 = int(round((y0 - OY) / RES)), int(round((y1 - OY) / RES))
    g[j0:max(j1, j0 + 1), i0:max(i1, i0 + 1)] = v


def start_map():
    g = np.full((MH, MW), -1, dtype=np.int16)
    _fill(g, -0.16, -0.45, 4.95, 0.45, 0)       # the hall
    _fill(g, -0.21, -0.50, -0.16, 0.50, 100)    # the wall behind START
    _fill(g, -0.21, 0.45, 4.95, 0.50, 100)      # left wall
    _fill(g, -0.21, -0.50, 4.95, -0.45, 100)    # right wall
    _fill(g, 4.95, -0.50, 5.00, 0.50, 100)      # end of the hall
    return g


def raycast(g, x, y, yaw, n=450, max_r=3.0, step=0.01):
    """Scan of the map's walls from the true laser pose, like the MS200: n beams, angle 0 = forward."""
    a = -math.pi + 2 * math.pi / n * np.arange(n)
    r = np.arange(step, max_r, step)
    ix = np.clip(((x + np.cos(a + yaw)[:, None] * r - OX) / RES).astype(int), 0, MW - 1)
    iy = np.clip(((y + np.sin(a + yaw)[:, None] * r - OY) / RES).astype(int), 0, MH - 1)
    hit = g[iy, ix] >= 100
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
    return np.where(first >= 0, r[np.maximum(first, 0)], np.inf), -math.pi, 2 * math.pi / n


def laser_of(base):
    # the LiDAR sits 0.075 m ahead of the rear axle, as in fake_world
    k = P.rear_axle_x_m + 0.075
    return base[0] + k * math.cos(base[2]), base[1] + k * math.sin(base[2]), base[2]


class StartWorld:
    """Our real planner alone on the audit's start map. AMCL says base_footprint is at `believed`;
    the LiDAR sees the walls from `true` (where the robot really stands)."""

    def __init__(self, tmp_path, believed, true=None, **over):
        fake_ros.Bus.reset()
        fake_ros.Bus.overrides = dict({'log_dir': str(tmp_path), 'goals': 'FINISH:4.0,0.0,0;WALL:2.0,0.47,0'}, **over)
        self.g = start_map()
        self.true = true or believed
        fake_ros.Tf.frames = {'base_footprint': believed, 'laser_frame': laser_of(believed)}
        self.node = planner_node.PlannerNode()
        grid = OccupancyGrid()
        grid.info.width, grid.info.height, grid.info.resolution = MW, MH, RES
        grid.info.origin.position.x, grid.info.origin.position.y = OX, OY
        grid.data = self.g.ravel().tolist()
        fake_ros.Bus.publish('/map', grid)
        self.next_scan = 0.0

    def run(self, seconds):
        for _ in range(int(round(seconds / DT))):
            fake_ros.Clock.t += DT
            if fake_ros.Clock.t >= self.next_scan:
                self.next_scan += 0.1
                ranges, amin, ainc = raycast(self.g, *laser_of(self.true))
                scan = LaserScan(ranges=ranges.tolist(), angle_min=amin, angle_increment=ainc)
                scan.header.frame_id = 'laser_frame'
                fake_ros.Bus.publish('/scan_raw', scan)
            fake_ros.Bus.publish('/vn/camera_stop', Bool(data=False))
            self.node.run_timers()

    def go(self, name='FINISH'):
        self.run(max(0.0, GO_T - fake_ros.Clock.t))
        fake_ros.Bus.publish('/vn/go', String(data=name))

    def rows(self, kind):
        self.node.log.flush()
        with open(self.node.log.path) as f:
            return [ln.strip().split(',') for ln in f if ln.split(',')[1:2] == [kind]]


# camera guard on its own, fed with depth pictures

def depth_msg(z):
    mm = np.round(np.asarray(z) * 1000).astype('<u2')
    return Image(height=z.shape[0], width=z.shape[1], encoding='16UC1', is_bigendian=0, step=z.shape[1] * 2,
                 data=mm.tobytes())


def open_view():
    """An open stretch: floor and far walls read 0 (2 Nov lab), only a wall 4 m ahead gives a reading."""
    z = np.zeros((CAM_H, CAM_W))
    z[57:63, :] = 4.0               # 6 of 120 rows valid: valid share 0.05, under cam_min_valid_frac 0.10
    return z


def wall_view(dist):
    """Floor that reads (valid share about 0.5) and a wall dist ahead, as in fake_world."""
    cy = CAM_H / 2
    v = np.arange(CAM_H)[:, None] + np.zeros((1, CAM_W))
    z = np.zeros((CAM_H, CAM_W))
    below = v > cy + 1
    z[below] = 0.113 * FX / (v[below] - cy)
    return np.where((z == 0) | (z > dist), dist, z)


class CameraAlone:
    def __init__(self, tmp_path, **over):
        fake_ros.Bus.reset()
        fake_ros.Bus.overrides = dict({'log_dir': str(tmp_path)}, **over)
        self.node = camera_guard_node.CameraGuardNode()
        self.stop, self.near = [], []
        fake_ros.Bus.subs.setdefault('/vn/camera_stop', []).append(lambda m: self.stop.append(m.data))
        fake_ros.Bus.subs.setdefault('/vn/camera_near', []).append(lambda m: self.near.append(m.data))
        fake_ros.Bus.publish(INFO, CameraInfo(k=[FX, 0, CAM_W / 2, 0, FX, CAM_H / 2, 0, 0, 1], width=CAM_W,
                                              height=CAM_H))

    def run(self, seconds, z=None):
        """About 10 pictures a second; z None = the camera sends nothing."""
        for _ in range(int(round(seconds / 0.1))):
            fake_ros.Clock.t += 0.1
            if z is not None:
                fake_ros.Bus.publish(DEPTH, depth_msg(z))
            self.node.run_timers()


# (a) audit finding 9: a camera hold may never release where the view ahead is open

OPEN = {'n_close': 0, 'n_near': 0, 'valid_frac': 0.05, 'nearest_m': 4.0}
BOARD = {'n_close': 5000, 'n_near': 5000, 'valid_frac': 0.5, 'nearest_m': 0.20}


def test_a_hold_after_an_image_gap_ends_when_images_are_back_and_nothing_is_near():
    p = Params()
    p.cam_image_timeout_s = 2.5
    g = camera.Guard(p)
    assert not g.update(OPEN, 0.0)
    assert not g.no_image(2.0, 0.0)                     # a 2 s pause: no hold with 2.5 s
    assert g.no_image(2.6, 0.0) and g.reason == 'no_image'
    assert g.update(OPEN, 2.7)                          # images back, nothing near, only 0.05 valid
    assert not g.update(OPEN, 2.7 + p.cam_release_s)    # before: held for ever (it wanted 0.10 valid)
    near = dict(OPEN, n_near=500, nearest_m=0.30)
    assert g.no_image(9.0, 6.0) and g.update(near, 9.1) and g.update(near, 12.0)    # something near: held
    # a close stop still needs a real view to let go: a board right at the lens can read 0
    g2 = camera.Guard(p)
    assert g2.update(BOARD, 0.0) and g2.update(OPEN, 0.5) and g2.update(OPEN, 5.0) and g2.reason == 'close'


def test_a_open_stretch_camera_pause_on_the_node(tmp_path):
    # the audit's case on the real node: 'no depth images, holding the stop', then 'clear again' must come
    cam = CameraAlone(tmp_path, cam_image_timeout_s=package_yaml()['cam_image_timeout_s'])
    cam.run(3.0, open_view())
    assert not any(cam.stop)
    cam.run(2.0)                                        # a 2 s pause: covered by the 2.5 s of the yaml
    cam.run(0.5, open_view())
    assert not any(cam.stop)
    cam.run(3.0)                                        # a 3 s pause: the stop holds
    assert cam.stop[-1] is True and 'no depth images, holding the stop' in lines(cam.node, 'warn')
    n = len(cam.stop)
    cam.run(P.cam_release_s + 0.3, open_view())
    assert cam.stop[-1] is False and 'clear again' in lines(cam.node, 'info')
    assert cam.stop[n:].count(True) <= int(P.cam_release_s / 0.1) + 1
    cam.node.on_stop()


# (b) audit finding 3: the first goal ends in NO_PATH and the terminal does not say why

def test_b_a_failed_plan_says_why_on_the_screen(tmp_path):
    # robot at exactly (0, 0, 0), the wall behind START in map column 1: start_blocked, and behind is not clear
    w = StartWorld(tmp_path, (0.0, 0.0, 0.0))
    w.go()
    w.run(P.no_path_wait_s + 3.0)
    assert w.node.ms.state == mission.NO_PATH
    said = [ln for ln in lines(w.node, 'warn') if ln.startswith('plan failed')]
    assert said == ["plan failed: start_blocked: the robot's own spot on the map is too close to a wall "
                    "(is the start pose right?)"]                   # once, not every retry
    assert len([r for r in w.rows('plan') if r[3] == 'start_blocked']) >= 4
    assert 'PLANNING -> NO_PATH_RETRY (start_blocked)' in lines(w.node, 'info')
    assert 'NO_PATH_RETRY -> NO_PATH (no path after waiting)' in lines(w.node, 'info')
    assert not [ln for ln in lines(w.node) if ln.startswith('path 1')]
    w.node.on_stop()
    # the audit's fix, the robot 15 cm ahead of the tapes: path 1, nothing failed
    w = StartWorld(tmp_path, (0.15, 0.0, 0.0))
    w.go()
    w.run(1.0)
    assert w.node.ms.state == mission.DRIVING and any(ln.startswith('path 1') for ln in lines(w.node))
    assert not [ln for ln in lines(w.node) if ln.startswith('plan failed')]
    # a goal in a wall says so too
    fake_ros.Bus.publish('/vn/go', String(data='WALL'))
    w.run(0.5)
    assert [ln for ln in lines(w.node, 'warn') if ln.startswith('plan failed')] == [
        'plan failed: goal_blocked: the goal is inside or right next to a wall (check the goals line and the map name)']
    assert 'PLANNING -> NO_PATH (goal is inside a wall)' in lines(w.node, 'info')
    w.node.on_stop()


# (c) audit finding 4 (and 10): "AT START: yes" does not prove the robot stands on the mark

def test_c_scan_off_the_map_walls_warns_at_go_but_never_stops(tmp_path):
    believed = (0.15, 0.0, 0.0)             # what was typed into vn_localize.sh (the run sheet's 15 cm)
    # on the mark: quiet
    w = StartWorld(tmp_path / 'ok', believed)
    w.go()
    w.run(1.0)
    rows = w.rows('loc_check')
    assert len(rows) == 1 and float(rows[0][2]) >= 0.95
    assert not [ln for ln in lines(w.node, 'warn') if 'START POSE' in ln]
    w.node.on_stop()
    # 0.2 s between scan and pose at 0.137 m/s is 0.027 m: no false alarm (the timed lookup was dropped)
    w = StartWorld(tmp_path / 'late', believed, (0.177, 0.0, 0.0))
    w.go()
    w.run(1.0)
    assert not [ln for ln in lines(w.node, 'warn') if 'START POSE' in ln]
    w.node.on_stop()
    # the audit's case: the robot 20 cm off the mark, or turned, while AMCL says it is on START
    for name, true in (('side', (0.15, 0.20, 0.0)), ('turned', (0.15, 0.0, math.radians(30.0)))):
        w = StartWorld(tmp_path / name, believed, true)
        w.go()
        w.run(1.0)
        warn = [ln for ln in lines(w.node, 'warn') if ln.startswith('CHECK THE START POSE')]
        assert len(warn) == 1 and 'The goal is still taken' in warn[0], name
        assert float(w.rows('loc_check')[0][2]) < P.loc_fit_min
        # only a warning: the goal is taken and the robot is on its way
        assert w.node.ms.state == mission.DRIVING and any(ln.startswith('path 1') for ln in lines(w.node))
        w.node.on_stop()
    # switched off
    w = StartWorld(tmp_path / 'off', believed, (0.15, 0.20, 0.0), loc_fit_min=0.0)
    w.go()
    w.run(1.0)
    assert w.rows('loc_check') == [] and not [ln for ln in lines(w.node, 'warn') if 'START POSE' in ln]
    w.node.on_stop()


def test_c_no_scan_is_said_and_does_not_block(tmp_path):
    w = StartWorld(tmp_path, (0.15, 0.0, 0.0))
    w.next_scan = 1e9                       # the LiDAR sends nothing
    w.go()
    w.run(1.0)
    assert any(ln.startswith('could not check the start pose: no LiDAR scan') for ln in lines(w.node, 'warn'))
    assert w.node.ms.state == mission.DRIVING
    w.node.on_stop()


# (d) audit finding 11: a camera stop for a wall that is on the map ends in a permanent hold

def watch_world(w):
    """Times of every camera stop flag and every planner state, and every replan request."""
    seen = {'cam': [], 'state': [], 'replan': [], 'obstacles': []}
    fake_ros.Bus.subs.setdefault('/vn/camera_stop', []).append(lambda m: seen['cam'].append((w.t, m.data)))
    fake_ros.Bus.subs.setdefault('/vn/state', []).append(lambda m: seen['state'].append((w.t, m.data)))
    fake_ros.Bus.subs.setdefault('/vn/replan', []).append(lambda m: seen['replan'].append(m.data))
    fake_ros.Bus.subs.setdefault('/vn/obstacles', []).append(lambda m: seen['obstacles'].append(list(m.data)))
    return seen


def held_since(cam, t):
    """When the camera stop flag last went true before time t."""
    since = None
    for tc, v in cam:
        if tc > t + 1e-9:
            break
        since = (since if since is not None else tc) if v else None
    return since


def test_d_camera_stop_at_a_mapped_wall_backs_up_plans_again_then_reports(tmp_path):
    # A legal goal 0.25 m from the room's end wall, facing it: the camera's stop box reaches past what the
    # planner keeps clear. cam_stop_m 0.30: the lens stop raised by the lens to front distance, as with the mount.
    wall = (7.975, 5.0, 0.05, 1.2)          # the mapped end wall, as the depth camera sees it
    w = World(tmp_path, hidden_low=[wall], goals='FINISH:7.00,5.00,0;WALL:7.70,5.00,0', cam_stop_m=0.30)
    seen = watch_world(w)
    w.run_to(GO_T)
    w.go('WALL')
    assert w.run(200.0, until=lambda: w.state() in ('ARRIVED', 'NO_PATH'))
    ms = w.planner.ms
    assert ms.state == mission.NO_PATH and w.touches == 0, w.logs()
    assert ms.why == 'camera stop held 5 s after %d back ups' % P.cam_retry_max
    assert any(ln.startswith('STOPPED: the camera stop held') for ln in lines(w.planner, 'warn'))
    # the camera only stops: no marks and no replan request of its own
    assert '/vn/obstacles' not in w.camera.pub_topics and '/vn/replan' not in w.camera.pub_topics
    assert not seen['obstacles'] and not [r for r in seen['replan'] if r.startswith('camera')] and not ms.gm.marks
    # each back up comes after the stop held cam_retry_s, at most cam_retry_max of them
    starts = [t for (t, s), (_, b) in zip(seen['state'][1:], seen['state']) if s == 'BACKING_UP' and b != s]
    assert len(starts) == ms.cam_tries == P.cam_retry_max
    for t in starts:
        assert t - held_since(seen['cam'], t) >= P.cam_retry_s - 0.2
    assert sum(1 for ln in lines(w.camera) if ln.startswith('STOP:')) == P.cam_retry_max + 1
    # sending the goal again starts a fresh count (the robot is not stuck for good)
    w.go('WALL')
    w.run(1.0)
    assert ms.cam_tries == 0 and ms.state in (mission.DRIVING, mission.PLANNING)
    w.close()


def test_d_cam_retry_max_0_stays_where_it_stopped_and_drives_on_when_lifted(tmp_path):
    # OBS-03: a board under the LiDAR beam across the route, no back up, drive on within 3 s once it is lifted
    w = World(tmp_path, cam_retry_max=0, **sim_nav.SCENARIOS['C_low_block'])
    seen = watch_world(w)
    w.run_to(GO_T)
    w.go()
    assert w.run(120.0, until=lambda: w.camera.guard.reason == 'close')
    w.run(1.0)
    at, n_sent = list(w.pose), len(w.sent)
    w.run(20.0)
    assert math.hypot(w.pose[0] - at[0], w.pose[1] - at[1]) < 0.01 and not w.moving()
    assert all(v == 0.0 for _, v in w.sent[n_sent:])                   # no reverse either
    assert w.state() == mission.DRIVING and w.last_reason() == 'camera'
    assert [ln for ln in lines(w.planner, 'warn') if 'waiting where it stopped' in ln] == \
        ['camera stop held 5 s: waiting where it stopped (cam_retry_max 0)']
    assert not seen['obstacles'] and not seen['replan'] and not w.planner.ms.gm.marks
    # lift the board
    w.hidden = []
    w.touch_dist = sim_nav.gridmap.distance_transform(w.truth) * 0.05 - 0.025
    t0 = w.t
    assert w.run(3.0, until=w.moving), 'still standing %.1f s after the board was lifted' % (w.t - t0)
    assert w.run(150.0, until=lambda: w.state() == 'ARRIVED') and w.touches == 0
    w.close()


class _Planner:
    def plan(self, start, goal):
        return PlanResult(True, 'ok', [(0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)], 0.01, 1, 1.0)


def test_d_camera_back_ups_leave_the_rest_of_the_mission_as_it_was():
    p = Params()
    gm = GridMap(20, 20, 0.05, 0.0, 0.0, [0] * 400, p)
    ms = mission.Mission(gm, p, planner=_Planner())
    ms.set_goal((1.0, 0.0, 0.0), 0.0)
    assert ms.tick((0, 0, 0), 0.1) and ms.state == mission.DRIVING
    t = 0.1
    while ms.state == mission.DRIVING and t < 20.0:
        t += 0.1
        ms.tick((0, 0, 0), t, rear_ok=True, cam_stop=True)
    assert ms.state == mission.BACKING_UP and t >= 0.2 + p.cam_retry_s - 1e-6
    ms.follower_status('backed_up', t)
    assert ms.state == mission.REPLANNING and ms.backed_up is False
    assert ms.tick((0, 0, 0), t + 0.1) and ms.state == mission.DRIVING
    # the LiDAR's one reverse per goal is still there after a camera back up
    ms.replan_request('lidar', t + 0.2, 0.30, rear_ok=True)
    assert ms.state == mission.BACKING_UP
    ms.follower_status('backed_up', t + 2.0)
    assert ms.backed_up is True
    # a short camera stop (under cam_retry_s) does nothing
    ms.tick((0, 0, 0), t + 2.1)
    for k in range(int(p.cam_retry_s / 0.1) - 2):
        ms.tick((0, 0, 0), t + 2.2 + 0.1 * k, cam_stop=True)
    ms.tick((0, 0, 0), t + 8.0, cam_stop=False)
    assert ms.state == mission.DRIVING and ms.cam_tries == 1


# camera near flag: /vn/camera_near

def test_camera_near_flag(tmp_path):
    p = Params()
    g = camera.Guard(p)
    good = {'n_close': 0, 'n_near': 0, 'valid_frac': 0.5}
    assert g.near(dict(good, nearest_m=0.50)) and not g.near(dict(good, nearest_m=1.0))
    assert not g.near(dict(good, nearest_m=float('inf')))
    assert g.near(dict(good, valid_frac=0.05, nearest_m=4.0))           # too few valid pixels: unsure
    g.stop = True
    assert g.near(dict(good, nearest_m=1.0))
    # on the node, every picture and every second without one
    cam = CameraAlone(tmp_path)
    cam.run(2.0, wall_view(1.5))
    assert cam.near[-1] is False and cam.stop[-1] is False
    cam.run(0.5, wall_view(0.50))                                        # inside cam_slow_m, outside the stop
    assert cam.near[-1] is True and cam.stop[-1] is False
    cam.run(2.0, wall_view(3.5))
    assert cam.near[-1] is False
    cam.run(0.5, open_view())
    assert cam.near[-1] is True and cam.stop[-1] is False
    cam.run(2.0, wall_view(3.5))
    n = len(cam.near)
    cam.run(P.cam_image_timeout_s + 0.5)                                 # no pictures
    assert cam.near[n:] and cam.near[-1] is True and cam.stop[-1] is True
    cam.node.on_stop()
    with open(cam.node.log.path) as f:
        head = f.readline().strip().split(',')
    assert head == ['t', 'stop', 'n_close', 'n_near', 'valid_frac', 'nearest_m', 'near']      # new column last
    assert '/vn/camera_near' in cam.node.pub_topics


# the new settings

def test_v3_audit_settings():
    p = Params()
    assert (p.cam_slow_m, p.cam_retry_s, p.cam_retry_max, p.loc_fit_min) == (0.60, 5.0, 3, 0.70)
    assert p.cam_image_timeout_s == 1.0      # a robot yaml without the key keeps the shorter, safer timeout
    y = package_yaml()
    assert (y['cam_image_timeout_s'], y['cam_slow_m'], y['cam_retry_s'], y['cam_retry_max'], y['loc_fit_min']) == \
        (2.5, 0.60, 5.0, 3, 0.70)
    with open(os.path.join(HERE, '..', 'config', 'm4_params.yaml')) as f:
        text = {ln.split(':')[0].strip(): ln for ln in f if ':' in ln}
    assert 'LENS' in text['cam_stop_m'] and 'lens to front distance' in text['cam_stop_m']
    assert 'measured tilt' in text['cam_pitch_deg']
