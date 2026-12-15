"""vn_arbiter: the only node that writes the drive command. Logs every step of the run.

It only lets the robot move when it was started with drive:=true and the camera guard, the LiDAR
watch, the planner and the place on the map are all alive and fresh. Anything stale = stop.
With low_mode stop or full the low sensors must be alive too (forward only, like the camera).
Forward speed above speed_mps (cruise) is cut back to speed_mps while any near flag is up, old or never came.
v3.1: in APPROACH and PASSAGE the command is read from /vn/cmd_passage (vn_passage), else from /vn/cmd_follow.

Emergency stop from a second terminal:
    ros2 topic pub --once /vn/estop std_msgs/msg/Bool "{data: true}"
"""
import time

from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from vectornav_m4 import arbiter
from vectornav_m4.geometry import base_to_axle
from vectornav_m4.ros_io import CsvLog, TfPose, declare_all, param, run

# a few words for the stop reasons that need them
QUIET = {'planner': 'the planner went quiet', 'lidar': 'no live LiDAR watch', 'pose': 'no fresh place on the map',
         'twin': 'another TAB 3 is still alive', 'start': 'this arbiter has only just started',
         'low': 'a low obstacle close in front'}
LOW_QUIET = 'the low sensors went quiet, a dead cable is a stop too'    # the other cause of a low stop
START_HOLD_S = 3.0      # no motion this soon after the start: time to see a second set of our nodes
# only our own nodes send on these: more than one sender = a second set of our nodes is alive
TWIN_TOPICS = (('/vn/state', 'planners'), ('/vn/cmd_follow', 'followers'), ('/vn/cmd_passage', 'passage nodes'))
LOW_TWIN = ('/vn/low_stop', 'low sensor nodes')     # counted with low_mode on: two would share one port


class ArbiterNode(Node):
    def __init__(self):
        super().__init__('vn_arbiter')
        self.p, self.topics = declare_all(self)
        self.drive = param(self, 'drive', False)       # false = log only, robot never moves
        self.twin_check = param(self, 'twin_check', True)   # false = do not look for a second set of our nodes
        self.twin = ''                                 # what shows that a second set is alive, '' = nothing
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.estop = False
        self.cam_stop, self.cam_t = True, None         # stopped until the camera says otherwise
        self.rear_ok, self.rear_t = False, None
        self.watch_ok, self.watch_t = False, None      # stopped until the LiDAR watch says it is checking
        self.state, self.state_t = 'WAIT', None
        self.cmd, self.cmd_t = None, None              # from the follower
        self.cmd_pass, self.cmd_pass_t = None, None    # from the passage node (v3.1)
        self.low_stop, self.low_t = True, None         # stopped until the low sensors say otherwise (if low_mode is on)
        self.near = {name: (True, None) for name in ('low', 'camera', 'watch')}   # (flag, time): near until told
        self.v_last, self.t_last = 0.0, None           # the speed of the step before, for the climb after a slow down
        self.last_reason = None
        self.last_said = None
        self.ticks = 0
        self.tf = TfPose(self, self.p.pose_max_age_s)
        self.log = CsvLog(self.topics['log_dir'], 'arbiter',
                          ['t', 'x', 'y', 'yaw', 'state', 'v_in', 'wz_in', 'v_out', 'wz_out', 'why',
                           'cam_stop', 'rear_ok', 'watch_ok', 'state_ok', 'pose_age_s',
                           'low_stop', 'low_ok', 'slow'], self.p, self.topics)
        self.pub = self.create_publisher(Twist, self.topics['cmd_topic'], 10)
        self.create_subscription(Twist, '/vn/cmd_follow', self.on_cmd, 10)
        self.create_subscription(Twist, '/vn/cmd_passage', self.on_cmd_pass, 10)
        self.create_subscription(Bool, '/vn/camera_stop', self.on_cam, 10)
        self.create_subscription(Bool, '/vn/rear_clear', self.on_rear, 10)
        self.create_subscription(Bool, '/vn/watch_ok', self.on_watch, 10)
        self.create_subscription(String, '/vn/state', self.on_state, 10)
        self.create_subscription(Bool, '/vn/estop', self.on_estop, 10)
        self.create_subscription(Bool, '/vn/low_stop', self.on_low, 10)
        self.create_subscription(Bool, '/vn/low_near', self.on_low_near, 10)
        self.create_subscription(Bool, '/vn/camera_near', self.on_camera_near, 10)
        self.create_subscription(Bool, '/vn/watch_near', self.on_watch_near, 10)
        self.create_timer(1.0 / self.p.rate_hz, self.tick)
        self.create_timer(0.5, self.look_for_twins)
        self.get_logger().info('vn_arbiter ready, drive=%s, log %s' % (self.drive, self.log.path))
        if self.drive:
            self.get_logger().warn('ARMED: a goal makes the robot drive')
        else:
            self.get_logger().info('dry run: the robot will not move (start with drive:=true to arm)')
        if self.p.pose_max_age_s <= 0.0:
            self.get_logger().warn('pose_max_age_s is 0: old poses are NOT refused')
        if arbiter.low_on(self.p):
            self.get_logger().info('low_mode %s: no forward driving without a fresh "clear" on /vn/low_stop'
                                   % self.p.low_mode)
        if self.p.cruise_mps > self.p.speed_mps:
            self.get_logger().info('cruise %.2f m/s, back to %.2f m/s while a near flag is up or quiet'
                                   % (self.p.cruise_mps, self.p.speed_mps))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        self.cmd, self.cmd_t = (msg.linear.x, msg.angular.z), self.now()

    def on_cmd_pass(self, msg):
        self.cmd_pass, self.cmd_pass_t = (msg.linear.x, msg.angular.z), self.now()

    def on_cam(self, msg):
        self.cam_stop, self.cam_t = bool(msg.data), self.now()

    def on_rear(self, msg):
        self.rear_ok, self.rear_t = bool(msg.data), self.now()

    def on_watch(self, msg):
        self.watch_ok, self.watch_t = bool(msg.data), self.now()

    def on_state(self, msg):
        self.state, self.state_t = msg.data, self.now()

    def on_low(self, msg):
        self.low_stop, self.low_t = bool(msg.data), self.now()

    def on_low_near(self, msg):
        self.near['low'] = (bool(msg.data), self.now())

    def on_camera_near(self, msg):
        self.near['camera'] = (bool(msg.data), self.now())

    def on_watch_near(self, msg):
        self.near['watch'] = (bool(msg.data), self.now())

    def is_near(self, now):
        """True when any near flag is up, old or never came. The low one only counts when low_mode is on."""
        for name, (flag, t) in self.near.items():
            if name == 'low' and not arbiter.low_on(self.p):
                continue
            if flag or t is None or not 0.0 <= now - t <= self.p.near_timeout_s:
                return True
        return False

    def on_estop(self, msg):
        if msg.data and not self.estop:
            self.get_logger().warn('EMERGENCY STOP (restart the launch to clear it)')
        self.estop = self.estop or bool(msg.data)

    def look_for_twins(self):
        """An old TAB 3 that lost its tab keeps running. Its planner and follower would steer this robot too,
        so while a second set is seen, this arbiter holds the robot (and so does the old one)."""
        if not self.twin_check:
            return
        topics = TWIN_TOPICS + ((LOW_TWIN,) if arbiter.low_on(self.p) else ())
        try:
            seen = ['%d %s' % (n, what) for n, what in
                    ((self.count_publishers(topic), what) for topic, what in topics) if n > 1]
            arbiters = list(self.get_node_names()).count(self.get_name())
        except Exception:       # the node list could not be read: never stop a run for that alone
            return
        if arbiters > 1:
            seen.append('%d arbiters' % arbiters)
        self.twin = ', '.join(seen)
        if self.twin:
            low = ' Two low sensor nodes: stop every low sensor tab, then start one.' if LOW_TWIN[1] in self.twin \
                else ''
            self.get_logger().error('ANOTHER TAB 3 IS STILL ALIVE (%s). The robot is held. Stop every TAB 3 '
                                    '(the kill box in the run sheet), then start one again.%s' % (self.twin, low),
                                    throttle_duration_sec=5.0)

    def tick(self):
        now = self.now()
        p = self.p
        # a guard that went quiet counts as a stop. A time ahead of the clock (the clock was set back) is not fresh
        cam_stop = self.cam_stop or self.cam_t is None or not 0.0 <= now - self.cam_t <= 1.0
        rear_ok = self.rear_ok and self.rear_t is not None and 0.0 <= now - self.rear_t < 1.0
        watch_ok = self.watch_ok and self.watch_t is not None and 0.0 <= now - self.watch_t < p.watch_timeout_s
        state_ok = self.state_t is not None and 0.0 <= now - self.state_t < p.state_timeout_s
        low_ok = self.low_t is not None and 0.0 <= now - self.low_t <= p.low_stale_s
        low_stop = self.low_stop or not low_ok
        b = self.tf.get(self.topics['map_frame'], self.topics['base_frame'])    # None when missing or too old
        # the command that goes with the state: the passage node drives in APPROACH and PASSAGE, the follower elsewhere
        cmd, cmd_t = (self.cmd_pass, self.cmd_pass_t) if self.state in arbiter.PASSAGE_STATES else (self.cmd, self.cmd_t)
        v, wz, why = arbiter.arbitrate(now, p, self.estop, cam_stop, self.state, cmd, cmd_t, rear_ok,
                                       watch_ok=watch_ok, state_ok=state_ok, pose_ok=b is not None,
                                       twin=bool(self.twin), low_stop=low_stop)
        if why == 'follow' and now - self.t0 < START_HOLD_S:
            # a fresh planner drops every goal for its first 5 s, so a drive command this early is not ours
            v, wz, why = 0.0, 0.0, 'start'
        # cruise: back to speed_mps near anything, then a slow climb. Only ever lowers the speed.
        near = self.is_near(now)
        dt = now - self.t_last if self.t_last is not None else 0.0
        v, wz, clamped = arbiter.slow_clamp(v, wz, near, p, self.v_last, dt)
        self.v_last, self.t_last = v, now
        if not self.drive:
            v, wz = 0.0, 0.0
        out = Twist()
        out.linear.x, out.angular.z = float(v), float(wz)
        self.pub.publish(out)
        said = LOW_QUIET if why == 'low' and not low_ok else QUIET.get(why)
        if why != self.last_reason or said != self.last_said:
            self.get_logger().info('drive: %s' % why + (' (%s)' % said if said else ''))
            self.last_reason, self.last_said = why, said
        x, y, yaw = base_to_axle(*b, p) if b else ('', '', '')
        vin, wzin = cmd if cmd else ('', '')
        self.log.row(round(now, 3), *(round(q, 3) if q != '' else q for q in (x, y, yaw)), self.state,
                     *(round(q, 4) if q != '' else q for q in (vin, wzin)), round(v, 4), round(wz, 4), why,
                     int(cam_stop), int(rear_ok), int(watch_ok), int(state_ok),
                     round(self.tf.age, 3) if self.tf.age is not None else '',
                     int(self.low_stop), int(low_ok), int(clamped or near))
        self.ticks += 1
        if self.ticks % 20 == 0:
            self.log.flush()

    def on_stop(self):
        for _ in range(5):
            self.pub.publish(Twist())
            time.sleep(0.02)
        self.log.close()
        self.get_logger().info('stopped. log: %s' % self.log.path)


def main(args=None):
    run(ArbiterNode, args)


if __name__ == '__main__':
    main()
