"""Our five real ROS nodes and a fake robot in the made-up lab (no ROS needed).

A test can break one part while it runs: stop the scans, stop the camera, freeze TF, kill a node.
v3.2: with low_sensors=True the real low sensor node runs too, on a made-up Arduino that reads the world
(walls, tall blocks, low blocks, and low_only boxes that neither the LiDAR nor the camera sees).
"""
import dataclasses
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
from vectornav_m4 import (arbiter_node, camera_guard_node, follower_node, lidar_watch_node, low_node,  # noqa: E402
                          planner_node)
from vectornav_m4.geometry import cmd_to_real_curvature  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402

from nav_msgs.msg import OccupancyGrid  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402

P = Params()
CAM_W, CAM_H = 160, 120
FX = (CAM_W / 2) / math.tan(math.radians(28.5))
DT = 0.05


def depth_image(nearest):
    cx, cy = CAM_W / 2, CAM_H / 2
    v = np.arange(CAM_H)[:, None] + np.zeros((1, CAM_W))
    z = np.zeros((CAM_H, CAM_W))
    below = v > cy + 1
    z[below] = 0.113 * FX / (v[below] - cy)
    if nearest < 3.0:
        z = np.where((z == 0) | (z > nearest), nearest, z)
    mm = np.round(z * 1000).astype('<u2')
    return Image(height=CAM_H, width=CAM_W, encoding='16UC1', is_bigendian=0, step=CAM_W * 2, data=mm.tobytes())


class LowWire:
    """The made-up Arduino of the world: a line "mmL,mmC,mmR" every 90 ms. Stands in for low_node.LowPort.
    on False = the cable is out (no lines). tamper: a function (mmL, mmC, mmR) -> the three numbers to send."""

    def __init__(self, world):
        self.world, self.fd = world, None
        self.next, self.on, self.tamper = 0.0, True, None
        self.sent = []                  # (t, (mmL, mmC, mmR)) of every line

    def poll(self, now):
        out = []
        while self.next <= now + 1e-9:
            self.next += 0.09
            if self.on:
                mm = self.world.low_mm()
                if self.tamper is not None:
                    mm = tuple(self.tamper(mm))
                self.sent.append((now, mm))
                out.append(('%d,%d,%d' % mm).encode())
        return out, False

    def close(self):
        pass


class World:
    def __init__(self, tmp_path, hidden_tall=(), hidden_low=(), send_map=True, low_only=(), low_sensors=False,
                 start=None, low_tab_mode=None, **overrides):
        """overrides: node settings. The world is armed (drive True); drive=None leaves it at the node's default.
        low_only: boxes (cx, cy, sx, sy) under the LiDAR plane and under the camera's view: only the low sensors
        see them, and the body can hit them. low_sensors: also run the real low sensor node (self.low), fed by
        LowWire. start: rear axle pose (x, y, yaw) instead of the START of the lab. low_tab_mode: the low_mode the
        low sensor node was started with, when it is not the one of the other nodes (a tab left running)."""
        fake_ros.Bus.reset()
        fake_ros.Bus.overrides = {'log_dir': str(tmp_path), 'goals': 'FINISH:%.2f,%.2f,0' % sim_nav.FINISH[:2],
                                  'drive': True}
        fake_ros.Bus.overrides.update(overrides)
        fake_ros.Bus.overrides = {k: v for k, v in fake_ros.Bus.overrides.items() if v is not None}
        self.planner = planner_node.PlannerNode()
        self.follower = follower_node.FollowerNode()
        self.watch = lidar_watch_node.LidarWatchNode()
        self.camera = camera_guard_node.CameraGuardNode()
        self.arbiter = arbiter_node.ArbiterNode()
        self.nodes = [self.planner, self.follower, self.watch, self.camera, self.arbiter]
        self.low = self.wire = None
        self.touch_p = P                        # the body of the touch check
        if low_sensors:
            ours = dict(fake_ros.Bus.overrides)
            if low_tab_mode is not None:
                fake_ros.Bus.overrides['low_mode'] = low_tab_mode
            self.low = low_node.LowSensorNode()
            fake_ros.Bus.overrides = ours
            self.low.port = self.wire = LowWire(self)       # before the first poll: no real port is looked for
            self.nodes.append(self.low)
            # with the mount on, the sensor faces are the front of the robot (v3.2): the touch check goes that far
            self.touch_p = dataclasses.replace(P, body_front_m=max(P.body_front_m, self.face_m))
        self.hidden = list(hidden_low) + list(hidden_tall)
        lab = sim_nav.make_lab()
        self.truth = lab.copy()                 # what the LiDAR sees
        for r in hidden_tall:
            sim_nav._block(self.truth, *r)
        self.low_occ = self.truth.copy()        # what stands on the floor and the camera can see too
        for r in hidden_low:
            sim_nav._block(self.low_occ, *r)
        self.set_low_only(low_only)
        self.cmd = {'v': 0.0, 'wz': 0.0}
        self.states = []
        self.sent = []                          # (t, v) of every command the arbiter wrote
        fake_ros.Bus.subs.setdefault('/controller/cmd_vel', []).append(self._on_cmd)
        fake_ros.Bus.subs.setdefault('/vn/state', []).append(lambda m: self.states.append(m.data))
        self.grid = OccupancyGrid()
        self.grid.info.width, self.grid.info.height, self.grid.info.resolution = sim_nav.W, sim_nav.H, sim_nav.RES
        self.grid.data = sim_nav.to_occupancy(lab)
        self.pose = list(sim_nav.START if start is None else start)
        self.touches = 0
        self.next_scan = self.next_cam = 0.0
        # switches a test can flip while the world runs
        self.scans_on = self.camera_on = self.tf_on = True
        self.set_tf()
        if send_map:
            self.send_map()
        info = CameraInfo(k=[FX, 0, CAM_W / 2, 0, FX, CAM_H / 2, 0, 0, 1], width=CAM_W, height=CAM_H)
        fake_ros.Bus.publish('/ascamera/camera_publisher/depth0/camera_info', info)

    @property
    def t(self):
        return fake_ros.Clock.t

    face_m = P.low_x_m - P.rear_axle_x_m       # the low sensor faces ahead of the rear axle

    def face_gap(self, box, pose=None):
        """Metres from the centre low sensor face to the nearest side of a box (cx, cy, sx, sy).
        pose: a rear axle pose (x, y, yaw) of before, else where the robot is now."""
        x, y, yaw = self.pose if pose is None else pose
        fx, fy = x + self.face_m * math.cos(yaw), y + self.face_m * math.sin(yaw)
        return math.hypot(max(abs(fx - box[0]) - box[2] / 2.0, 0.0), max(abs(fy - box[1]) - box[3] / 2.0, 0.0))

    def set_low_only(self, rects):
        """Put the low_only boxes in the world, or take them out again with ()."""
        self.low_only = list(rects)
        touch = self.low_occ.copy()             # what the body can hit
        for r in self.low_only:
            sim_nav._block(touch, *r)
        self.touch_dist = sim_nav.gridmap.distance_transform(touch) * 0.05 - 0.025

    def low_mm(self):
        """The line of the made-up Arduino for this moment: mm, 0 = no echo."""
        rs = sim_nav.low_ranges(self.low_occ, self.pose, P, self.low_only)
        return tuple(0 if not math.isfinite(r) else int(round(r * 1000)) for r in rs)

    def _on_cmd(self, m):
        self.cmd['v'], self.cmd['wz'] = m.linear.x, m.angular.z
        self.sent.append((self.t, m.linear.x))

    def set_tf(self):
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        fake_ros.Tf.frames = {
            'base_footprint': (self.pose[0] - P.rear_axle_x_m * c, self.pose[1] - P.rear_axle_x_m * s, self.pose[2]),
            'laser_frame': (self.pose[0] + 0.075 * c, self.pose[1] + 0.075 * s, self.pose[2])}

    def send_map(self):
        fake_ros.Bus.publish('/map', self.grid)

    def go(self, name='FINISH'):
        fake_ros.Bus.publish('/vn/go', String(data=name))

    def freeze_tf(self):
        """AMCL or the odometry died: TF keeps its last pose and its last time stamp."""
        self.tf_on = False
        fake_ros.Tf.stamp = self.t

    def kill(self, node):
        """The node's process died: no more timers, no more messages in, gone from the node list."""
        node.timers = []
        for cbs in fake_ros.Bus.subs.values():
            cbs[:] = [cb for cb in cbs if getattr(cb, '__self__', None) is not node]
        if node in fake_ros.Bus.nodes:
            fake_ros.Bus.nodes.remove(node)

    def step(self):
        fake_ros.Clock.t += DT
        t = self.t
        pose = self.pose
        if self.tf_on:
            self.set_tf()
        if t >= self.next_scan:
            self.next_scan += 0.1
            if self.scans_on:
                c, s = math.cos(pose[2]), math.sin(pose[2])
                ranges, amin, ainc = sim_nav.raycast(self.truth, pose[0] + 0.075 * c, pose[1] + 0.075 * s, pose[2])
                scan = LaserScan(ranges=ranges.tolist(), angle_min=amin, angle_increment=ainc)
                scan.header.frame_id = 'laser_frame'
                fake_ros.Bus.publish('/scan_raw', scan)
        if t >= self.next_cam:
            self.next_cam += 1 / 12.4
            if self.camera_on:
                a, _ = sim_nav.camera_view(pose, self.hidden, P)
                fake_ros.Bus.publish('/ascamera/camera_publisher/depth0/image_raw', depth_image(a['nearest_m']))
        for n in self.nodes:
            n.run_timers()
        v = self.cmd['v'] * sim_nav.REAL_SPEED
        k = cmd_to_real_curvature(self.cmd['v'], self.cmd['wz'], P)
        pose[0] += v * math.cos(pose[2]) * DT
        pose[1] += v * math.sin(pose[2]) * DT
        pose[2] += v * k * DT
        cl = min(self.touch_dist[min(sim_nav.H - 1, int(by / 0.05)), min(sim_nav.W - 1, int(bx / 0.05))]
                 for bx, by in sim_nav.body_points(pose, self.touch_p))
        self.touches += cl <= 0.0

    def run(self, seconds=None, until=None):
        """Step for some seconds, or until until() is true (give up after seconds)."""
        end = self.t + (seconds if seconds is not None else 1e9)
        while self.t < end - 1e-9:
            self.step()
            if until is not None and until():
                return True
        return until is None

    def run_to(self, t):
        self.run(max(0.0, t - self.t))

    def state(self):
        return self.planner.ms.state if self.planner.ms is not None else None

    def moving(self):
        return abs(self.cmd['v']) > 1e-9

    def last_reason(self):
        return self.arbiter.last_reason

    def logs(self):
        return {n.name: n.logger.lines for n in self.nodes}

    def lines(self, node):
        return [ln[1] for ln in node.logger.lines]

    def close(self):
        for n in self.nodes:
            if hasattr(n, 'on_stop'):
                n.on_stop()

    def goal_error(self):
        return math.hypot(self.pose[0] - sim_nav.FINISH[0], self.pose[1] - sim_nav.FINISH[1])
