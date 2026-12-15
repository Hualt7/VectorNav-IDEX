"""Our seven real nodes and a fake robot at a passage (no ROS needed), for the Phase 2 tests.

The lab of fake_world with a passage added: two thin walls and the board with the red dot. The LiDAR sees the
lab grid and the passage lines (exact rays, noise 0.01 m), the camera sees the board, the floor and the dot,
the three low sensors read along their rays. A test can leave the dot out, or put a red square beside it.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))

import fake_ros  # noqa: E402
fake_ros.install()

import sim_nav  # noqa: E402
import sim_passage  # noqa: E402
from fake_world import DT, P, World  # noqa: E402
from vectornav_m4 import dot_node, low, passage, passage_node  # noqa: E402
from vectornav_m4.geometry import cmd_to_real_curvature  # noqa: E402

from sensor_msgs.msg import CameraInfo, Image, LaserScan, Range  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

CAM_W, CAM_H = 160, 120
HFOV_DEG = 57.0         # the fake camera, depth and colour alike (fake_world's camera info says the same)
FX = (CAM_W / 2) / math.tan(math.radians(HFOV_DEG / 2.0))
BOARD_H = 0.60          # the board with the dot is this tall
DOT_R = 0.07
# the passage in the lab map: entrance centre, direction 45 deg, in free space
ENTRANCE = (4.30, 4.60)
PSI = math.radians(45.0)


def make_passage(width=0.25, length=0.60):
    return sim_passage.Passage(entrance=ENTRANCE, psi=PSI, width=width, length=length)


class PassageWorld(World):
    def __init__(self, tmp_path, psg=None, start=None, dot=True, square=False, noise=0.01, seed=0, goals=None,
                 **overrides):
        """start: rear axle pose (x, y, yaw); default the START of the lab. dot: the red dot is on the board.
        square: a red square 0.20 m left of the dot's place. goals: the goals line; default WAYPOINT 1.00 m before
        the entrance and ENTRANCE (the axle pose when the body front is at the entrance line), both 10 deg."""
        self.psg = psg or make_passage()
        self.rng = np.random.default_rng(seed)
        self.noise = noise
        self.dot, self.square = dot, square
        if goals is None:
            w = self.psg.waypoint(1.00)
            e = self.psg.waypoint(P.body_front_m)
            goals = 'WAYPOINT:%.3f,%.3f,%.1f,10; ENTRANCE:%.3f,%.3f,%.1f,10' % (
                w[0], w[1], math.degrees(w[2]), e[0], e[1], math.degrees(e[2]))
        overrides.setdefault('dot_hfov_deg', HFOV_DEG)
        super().__init__(tmp_path, send_map=False, goals=goals, **overrides)
        self.passage = passage_node.PassageNode()
        self.dotnode = dot_node.DotNode()
        self.nodes += [self.passage, self.dotnode]
        # the planner's map has the passage walls too (a map built that day)
        grid = sim_nav.make_lab()
        for (x0, y0), (x1, y1) in self.psg.segments:
            n = int(math.hypot(x1 - x0, y1 - y0) / 0.01) + 2
            for t in np.linspace(0.0, 1.0, n):
                sim_nav._fill(grid, x0 + t * (x1 - x0), y0 + t * (y1 - y0), x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        self.grid.data = sim_nav.to_occupancy(grid)
        self.send_map()
        if start is not None:
            self.pose = list(start)
            self.set_tf()
        self.filter = low.LowFilter(P)
        self.filter.seen = [True] * 3           # the self test passed before the run
        self.low_on = str(overrides.get('low_mode', 'off')).lower() not in ('off', 'false')
        self.low_state = 'WAIT'
        fake_ros.Bus.subs.setdefault('/vn/state', []).append(self._on_state_low)
        self.statuses = []
        fake_ros.Bus.subs.setdefault('/vn/passage_status', []).append(lambda m: self.statuses.append((self.t, m.data)))
        self.next_low = 0.0
        self.entered = None                     # (pose, t) when approach_done came
        self.worst = {'centre': 0.0, 'bumper': 0.0, 'tail': 0.0}
        self.widths = []

    def _on_state_low(self, m):
        self.low_state = m.data

    def go_phase2(self):
        fake_ros.Bus.publish('/vn/go', String(data='PHASE2'))

    def release(self):
        fake_ros.Bus.publish('/vn/go', String(data='RELEASE'))

    # sensors
    def lidar(self):
        pose = self.pose
        c, s = math.cos(pose[2]), math.sin(pose[2])
        lx, ly = pose[0] + passage.lidar_x(P) * c, pose[1] + passage.lidar_x(P) * s
        r1, amin, ainc = sim_nav.raycast(self.truth, lx, ly, pose[2])
        r2, _, _ = sim_passage.raycast(self.psg.segments, lx, ly, pose[2], noise=self.noise, rng=self.rng)
        r = np.minimum(r1, r2)
        scan = LaserScan(ranges=r.tolist(), angle_min=amin, angle_increment=ainc)
        scan.header.frame_id = 'laser_frame'
        return scan

    def images(self):
        """Depth (16UC1 mm) and colour (rgb8) images from the lens: the floor, the walls, the board and the dot."""
        pose = self.pose
        c, s = math.cos(pose[2]), math.sin(pose[2])
        lx, ly = pose[0] + P.camera_x_from_axle_m * c, pose[1] + P.camera_x_from_axle_m * s
        u = np.arange(CAM_W)[None, :] + np.zeros((CAM_H, 1))
        v = np.arange(CAM_H)[:, None] + np.zeros((1, CAM_W))
        xr = (u - CAM_W / 2) / FX               # X / Z, right
        yd = (v - CAM_H / 2) / FX               # Y / Z, down
        dx, dy = c + s * xr, s - c * xr         # map direction of the ray per unit Z (left = -X)
        z = np.full((CAM_H, CAM_W), np.inf)
        red = np.zeros((CAM_H, CAM_W), dtype=bool)
        for seg, top in ((self.psg.left, self.psg.wall_h), (self.psg.right, self.psg.wall_h),
                         (self.psg.board, BOARD_H)):
            (x0, y0), (x1, y1) = seg
            ex, ey = x1 - x0, y1 - y0
            den = dx * ey - dy * ex
            ok = np.abs(den) > 1e-12
            t = np.where(ok, ((x0 - lx) * ey - (y0 - ly) * ex) / np.where(ok, den, 1.0), np.inf)
            w = np.where(ok, ((x0 - lx) * dy - (y0 - ly) * dx) / np.where(ok, den, 1.0), -1.0)
            h = P.cam_height_m - t * yd
            hit = ok & (t > 0.05) & (w >= 0.0) & (w <= 1.0) & (h >= 0.0) & (h <= top) & (t < z)
            z = np.where(hit, t, z)
            if seg is self.psg.board:
                along = (w - 0.5) * math.hypot(ex, ey)      # along the board from the dot's place
                if self.dot:
                    red |= hit & (np.hypot(along, h - self.psg.dot_h) <= DOT_R)
                if self.square:
                    red |= hit & (np.abs(along - 0.20) <= DOT_R) & (np.abs(h - self.psg.dot_h) <= DOT_R)
        floor = (yd > 0.0) & ~np.isfinite(z)
        z = np.where(floor, P.cam_height_m / np.where(floor, yd, 1.0), z)
        z = np.where(np.isfinite(z) & (z < 6.0), z, 0.0)
        mm = np.round(z * 1000).astype('<u2')
        depth = Image(height=CAM_H, width=CAM_W, encoding='16UC1', is_bigendian=0, step=CAM_W * 2, data=mm.tobytes())
        rgb = np.full((CAM_H, CAM_W, 3), 120, dtype=np.uint8)
        rgb[red] = (220, 20, 20)
        colour = Image(height=CAM_H, width=CAM_W, encoding='rgb8', is_bigendian=0, step=CAM_W * 3, data=rgb.tobytes())
        return depth, colour

    def low_sensors(self):
        rs = sim_passage.low_readings(self.pose, P, self.psg.segments)
        mm = [0 if not math.isfinite(r) else int(round(r * 1000)) for r in rs]
        stop = self.filter.update(self.t, mm, self.low_state)
        for topic, r in zip(('/vn/low/left', '/vn/low/centre', '/vn/low/right'), rs):
            m = Range()
            m.range = float(r)
            fake_ros.Bus.publish(topic, m)
        if self.low_on:
            fake_ros.Bus.publish('/vn/low_stop', Bool(data=bool(stop)))
            fake_ros.Bus.publish('/vn/low_near', Bool(data=bool(self.filter.near(self.t))))
            fake_ros.Bus.publish('/vn/low_status', String(data=self.filter.status(self.t)))

    def step(self):
        fake_ros.Clock.t += DT
        t = self.t
        pose = self.pose
        if self.tf_on:
            self.set_tf()
        if t >= self.next_scan:
            self.next_scan += 0.1
            if self.scans_on:
                fake_ros.Bus.publish('/scan_raw', self.lidar())
        if t >= self.next_cam:
            self.next_cam += 1 / 12.4
            if self.camera_on:
                depth, colour = self.images()
                fake_ros.Bus.publish('/ascamera/camera_publisher/depth0/image_raw', depth)
                fake_ros.Bus.publish('/ascamera/camera_publisher/rgb0/image', colour)
        if t >= self.next_low:
            self.next_low += 1 / 11.0
            self.low_sensors()
        for n in self.nodes:
            n.run_timers()
        v = self.cmd['v'] * sim_nav.REAL_SPEED
        k = cmd_to_real_curvature(self.cmd['v'], self.cmd['wz'], P)
        pose[0] += v * math.cos(pose[2]) * DT
        pose[1] += v * math.sin(pose[2]) * DT
        pose[2] += v * k * DT
        cl = min(self.touch_dist[min(sim_nav.H - 1, int(by / 0.05)), min(sim_nav.W - 1, int(bx / 0.05))]
                 for bx, by in sim_nav.body_points(pose, P))
        self.touches += (cl <= 0.0) or sim_passage.touches(pose, P, self.psg.segments)
        # how far the body is from the passage centre line, once the bumper is past the entrance
        pts = sim_passage.body_points(pose, P)
        if self.psg.along(*pts['bumper']) > 0.0:
            for k_, q in pts.items():
                if self.psg.along(*q) > 0.0:
                    self.worst[k_] = max(self.worst[k_], abs(self.psg.centre_error(*q)))
        if self.entered is None and any(s_ == 'approach_done' for _, s_ in self.statuses):
            self.entered = (list(pose), t)
        if self.passage.ctl.walls is not None and self.state() == 'PASSAGE':
            self.widths.append(self.passage.ctl.walls.width)

    # results
    def entrance_error(self):
        """(m off the centre line at the body centre, deg off the passage direction) when approach_done came."""
        if self.entered is None:
            return None
        pose = self.entered[0]
        bc = sim_passage.body_points(pose, P)['centre']
        return abs(self.psg.centre_error(*bc)), abs(math.degrees((pose[2] - self.psg.psi + math.pi) % (2 * math.pi)
                                                                   - math.pi))

    def bumper_to_board(self):
        bx, by = sim_passage.body_points(self.pose, P)['bumper']
        return self.psg.length - self.psg.along(bx, by)

    def bumper_along(self):
        bx, by = sim_passage.body_points(self.pose, P)['bumper']
        return self.psg.along(bx, by)
