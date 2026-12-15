"""Safety rules of the first real runs, on our five real nodes in the made-up lab.

Each test breaks one thing (no map, no LiDAR, frozen pose, dead planner, old goal) and checks: the robot
does not move, the log says why, and it carries on when the thing is back.
"""
import json
import os

import numpy as np
import pytest

from fake_world import DT, P, World, fake_ros, sim_nav
from vectornav_m4 import camera, gridmap, lidar_watch_node, planner_node, watch
from vectornav_m4.params import Params
from vectornav_m4.ros_io import TfPose

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

GO_T = P.goal_hold_s + 0.5      # a goal sent sooner than goal_hold_s is dropped


def driving(tmp_path, seconds=3.0, **kw):
    """A world where the robot is on its way and has been moving for some seconds."""
    w = World(tmp_path, **kw)
    w.run_to(GO_T)
    w.go()
    assert w.run(20.0, until=w.moving), w.logs()
    w.run(seconds)
    assert w.moving() and w.state() == 'DRIVING' and w.last_reason() == 'follow'
    return w


def stops_within(w, seconds):
    """Steps the world until the arbiter writes zero. Returns how long that took."""
    t0 = w.t
    assert w.run(seconds + 2.0, until=lambda: not w.moving()), 'still driving after %.1f s' % (seconds + 2.0)
    took = w.t - t0
    assert took <= seconds + 1e-6, 'stopped after %.2f s, allowed %.2f s' % (took, seconds)
    return took


def never_moved(w):
    return all(v == 0.0 for _, v in w.sent)


def warned(node, text):
    return any(level == 'warn' and text in line for level, line in node.logger.lines)


# (2) goals

def test_goal_before_the_map_is_dropped_and_not_kept(tmp_path):
    w = World(tmp_path, send_map=False)
    w.run_to(GO_T)
    w.go()
    assert warned(w.planner, 'goal FINISH DROPPED: no map yet')
    w.send_map()                        # the map turns up later: the old goal must not start the robot
    w.run(15.0)
    assert w.state() == 'WAIT' and w.planner.ms.goal is None and never_moved(w)
    assert not any(f.endswith('_path1.csv') for f in os.listdir(tmp_path))
    w.go()                              # sent again with everything ready: now it drives
    assert w.run(20.0, until=w.moving)
    w.close()


def test_goal_before_the_pose_is_dropped_and_not_kept(tmp_path):
    w = World(tmp_path)
    w.tf_on, fake_ros.Tf.frames = False, {}     # the map is there, AMCL is not
    w.run_to(GO_T)
    w.go()
    assert warned(w.planner, "goal FINISH DROPPED: the robot's place on the map is not known yet")
    w.tf_on = True
    w.run(15.0)
    assert w.state() == 'WAIT' and never_moved(w)
    w.close()


def test_goal_on_an_old_pose_is_dropped(tmp_path):
    w = World(tmp_path)
    w.run_to(GO_T)
    w.freeze_tf()
    w.run(1.0)
    w.go()
    assert warned(w.planner, 'goal FINISH DROPPED') and warned(w.planner, 's old')
    w.run(5.0)
    assert w.state() == 'WAIT' and never_moved(w)
    w.close()


def test_old_goal_that_was_waiting_for_the_launch_is_dropped(tmp_path):
    # "ros2 topic pub --once /vn/go" left waiting in a tab sends its goal the moment the planner is up.
    # Map and pose are ready at once here, so only the hold time after start can catch it.
    w = World(tmp_path)
    w.run(0.3)
    w.go()
    assert warned(w.planner, 'goal FINISH DROPPED: the planner started less than 5 s ago')
    w.run(15.0)
    assert w.state() == 'WAIT' and never_moved(w)
    rows = open([os.path.join(tmp_path, f) for f in os.listdir(tmp_path) if f.endswith('_planner.csv')][0]).read()
    assert 'goal_dropped,FINISH' in rows
    w.go()
    assert w.run(20.0, until=w.moving)
    w.close()


def test_stop_word_is_always_taken(tmp_path):
    w = driving(tmp_path)
    w.go('STOP')
    stops_within(w, 2 * DT)
    assert w.state() == 'WAIT' and w.last_reason() == 'state'
    w.close()


def test_drive_is_off_unless_asked_for(tmp_path):
    w = World(tmp_path, drive=None)             # nobody says drive: the arbiter's own default
    assert w.arbiter.drive is False
    w.run_to(GO_T)
    w.go()
    w.run(10.0)
    assert w.state() == 'DRIVING' and w.last_reason() == 'follow'    # the dry run shows what it would do
    assert never_moved(w)
    w.close()


# (3) no live LiDAR watch = no motion

def test_no_scans_at_all_means_no_motion(tmp_path):
    w = World(tmp_path)
    w.scans_on = False
    w.run_to(GO_T)
    w.go()
    w.run(10.0)
    assert w.state() == 'DRIVING'               # a path was made and the follower wants to go
    assert never_moved(w) and w.last_reason() == 'lidar'
    assert any('drive: lidar (no live LiDAR watch)' in ln for ln in w.lines(w.arbiter))
    assert warned(w.watch, 'LiDAR watch cannot check: no scans on /scan_raw. The robot will not drive.')
    assert w.planner.rear_clear() is False      # and the planner does not think behind is clear
    w.scans_on = True                           # the LiDAR comes back: it drives
    assert w.run(3.0, until=w.moving)
    assert any('LiDAR watch is checking' in ln for ln in w.lines(w.watch))
    w.close()


def test_scans_stop_in_a_run_and_the_robot_stops(tmp_path):
    w = driving(tmp_path)
    w.scans_on = False
    took = stops_within(w, P.watch_timeout_s + 2 * DT)
    assert took > 0.5 and w.last_reason() == 'lidar'
    w.run(5.0)
    assert not w.moving() and w.state() == 'DRIVING'
    w.scans_on = True
    assert w.run(2.0, until=w.moving)           # scans are back: it goes on to the goal
    assert w.run(200.0, until=lambda: w.state() == 'ARRIVED') and w.touches == 0
    w.close()


def test_lidar_watch_node_dies_and_the_robot_stops(tmp_path):
    w = driving(tmp_path)
    w.kill(w.watch)
    stops_within(w, P.watch_timeout_s + 2 * DT)
    assert w.last_reason() == 'lidar'
    w.run(5.0)
    assert not w.moving()
    w.close()


def watch_alone(tmp_path):
    """A LiDAR watch node on its own, and what it says on its two topics."""
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path)}
    node = lidar_watch_node.LidarWatchNode()
    ok, rear = [], []
    fake_ros.Bus.subs.setdefault('/vn/watch_ok', []).append(lambda m: ok.append(m.data))
    fake_ros.Bus.subs.setdefault('/vn/rear_clear', []).append(lambda m: rear.append(m.data))
    return node, ok, rear


def a_scan(r=1.0):
    scan = LaserScan(ranges=[r] * 450, angle_min=-3.14159, angle_increment=2 * 3.14159 / 450)
    scan.header.frame_id = 'laser_frame'
    return scan


def test_watch_says_so_when_it_cannot_check(tmp_path):
    node, ok, rear = watch_alone(tmp_path)
    scan = a_scan()
    fake_ros.Bus.publish('/scan_raw', scan)     # no map, no TF: nothing can be checked
    assert ok == [] and rear == []              # never a "true"; the "false" comes when it has lasted
    fake_ros.Clock.t = 0.9
    node.run_timers()
    assert ok == []                             # a gap shorter than watch_timeout_s is not spoken about
    fake_ros.Clock.t = 1.2
    fake_ros.Bus.publish('/scan_raw', scan)
    node.run_timers()
    assert ok and set(ok) == {False} and set(rear) == {False}   # 1 s with no checked scan: it says so, behind too
    assert not node.logger.lines                # the first 3 s after start are quiet
    fake_ros.Clock.t = 4.0
    fake_ros.Bus.publish('/scan_raw', scan)
    node.run_timers()
    assert set(ok) == {False} and warned(node, 'cannot check: no map yet')
    w = World(tmp_path)                         # a world with a map, to borrow its map message
    node, ok, rear = watch_alone(tmp_path)
    fake_ros.Bus.publish('/map', w.grid)
    fake_ros.Clock.t = 4.0
    fake_ros.Bus.publish('/scan_raw', scan)     # map but no TF
    node.run_timers()
    assert ok[-1] is False and warned(node, 'the place of laser_frame on the map is not known yet')
    fake_ros.Tf.frames = {'laser_frame': (2.0, 2.0, 0.0), 'base_footprint': (2.0, 2.0, 0.0)}
    n = len(ok)
    fake_ros.Bus.publish('/scan_raw', scan)     # all there: it checks and says so
    assert ok[n:] == [True] and rear[-1] in (True, False)
    assert any('LiDAR watch is checking' in ln[1] for ln in node.logger.lines)
    fake_ros.Tf.stamp = 4.0
    fake_ros.Clock.t = 4.8
    n = len(ok)
    fake_ros.Bus.publish('/scan_raw', scan)     # TF went stale, 0.8 s ago
    node.run_timers()
    assert ok[n:] == []                         # still inside the gap: silent, the arbiter has its own pose stop
    fake_ros.Clock.t = 5.3
    fake_ros.Bus.publish('/scan_raw', scan)
    node.run_timers()
    assert ok[-1] is False and rear[-1] is False and warned(node, 'the place of laser_frame on the map is 1.3 s old')
    fake_ros.Clock.t = 7.0                      # and then no scans at all: the watchdog names that
    node.run_timers()
    assert ok[-1] is False and node.why_not == 'no scans on /scan_raw'


def test_one_scan_that_cannot_be_checked_says_nothing(tmp_path):
    # before, one late pose sent "behind is not clear" at once, and that ended a reverse for good
    w = World(tmp_path)
    node, ok, rear = watch_alone(tmp_path)
    fake_ros.Bus.publish('/map', w.grid)
    fake_ros.Tf.frames = {'laser_frame': (2.0, 2.0, 0.0), 'base_footprint': (2.0, 2.0, 0.0)}
    for i in range(30):                         # 3 s of scans at 10 Hz. For scans 10 to 14 the pose is too old
        fake_ros.Clock.t = 0.1 * (i + 1)
        fake_ros.Tf.stamp = 0.5 if 10 <= i <= 14 else None
        fake_ros.Bus.publish('/scan_raw', a_scan())
        node.run_timers()
    assert False not in ok and False not in rear
    assert len(ok) == 25 and len(rear) == 25    # the five scans in the gap gave no message at all
    assert not [ln for ln in node.logger.lines if ln[0] == 'warn']


def test_a_blind_lidar_is_not_all_clear(tmp_path):
    # scans keep coming but hold no ranges (lens covered, motor stalled): before, that was "path clear, behind clear"
    for dead in (0.0, float('inf'), float('nan')):
        w = World(tmp_path)
        node, ok, rear = watch_alone(tmp_path)
        fake_ros.Bus.publish('/map', w.grid)
        fake_ros.Tf.frames = {'laser_frame': (2.0, 2.0, 0.0), 'base_footprint': (2.0, 2.0, 0.0)}
        for i in range(50):
            fake_ros.Clock.t = 0.1 * (i + 1)
            fake_ros.Bus.publish('/scan_raw', a_scan(dead))
            node.run_timers()
        assert True not in ok and ok[-1] is False and rear[-1] is False
        assert warned(node, 'LiDAR watch cannot check: the LiDAR sees nothing (0 of 450 beams gave a range)')
        few = a_scan(dead)
        few.ranges[:25] = [1.5] * 25            # 25 real ranges are enough to count as seeing
        fake_ros.Bus.publish('/scan_raw', few)
        assert ok[-1] is True


def test_blind_lidar_in_a_run_stops_the_robot(tmp_path):
    w = driving(tmp_path)
    real = sim_nav.raycast
    try:
        sim_nav.raycast = lambda *a: (real(*a)[0] * float('inf'),) + real(*a)[1:]
        took = stops_within(w, P.watch_timeout_s + 2 * DT)
        assert took > 0.5 and w.last_reason() == 'lidar'
        assert warned(w.watch, 'the LiDAR sees nothing')
    finally:
        sim_nav.raycast = real
    assert w.run(2.0, until=w.moving)           # it sees again: it goes on
    w.close()


def test_reverse_needs_the_watch_too(tmp_path):
    from vectornav_m4 import arbiter_node
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path), 'drive': True}
    fake_ros.Tf.frames = {'base_footprint': (2.0, 2.0, 0.0)}
    arb = arbiter_node.ArbiterNode()
    fake_ros.Clock.t = arbiter_node.START_HOLD_S    # past the first seconds, where a fresh arbiter never drives
    out = []
    fake_ros.Bus.subs.setdefault('/controller/cmd_vel', []).append(lambda m: out.append(m.linear.x))
    back = Twist()
    back.linear.x = -0.15

    def run(seconds, watch_ok=None):
        for _ in range(int(round(seconds / DT))):
            fake_ros.Clock.t += DT
            fake_ros.Bus.publish('/vn/state', String(data='BACKING_UP'))
            fake_ros.Bus.publish('/vn/cmd_follow', back)
            fake_ros.Bus.publish('/vn/rear_clear', Bool(data=True))
            if watch_ok is not None:
                fake_ros.Bus.publish('/vn/watch_ok', Bool(data=watch_ok))
            arb.run_timers()
    run(1.0)                                    # "rear clear" alone is not enough
    assert set(out) == {0.0} and arb.last_reason == 'lidar'
    run(0.5, watch_ok=True)
    assert out[-1] == -0.15 and arb.last_reason == 'follow'
    run(0.5, watch_ok=False)                    # the watch says it cannot check
    assert out[-1] == 0.0 and arb.last_reason == 'lidar'
    run(0.5, watch_ok=True)
    assert out[-1] == -0.15
    run(P.watch_timeout_s + 0.1)                # the watch goes quiet
    assert out[-1] == 0.0 and arb.last_reason == 'lidar'
    arb.on_stop()


def test_planner_only_counts_a_fresh_rear_clear(tmp_path):
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path)}
    node = planner_node.PlannerNode()
    assert node.rear_clear() is False           # was True from the start
    fake_ros.Bus.publish('/vn/rear_clear', Bool(data=True))
    assert node.rear_clear() is True
    fake_ros.Clock.t += P.watch_timeout_s + 0.1
    assert node.rear_clear() is False
    fake_ros.Bus.publish('/vn/rear_clear', Bool(data=False))
    assert node.rear_clear() is False
    node.on_stop()


# (4) stale = stop

def test_tfpose_refuses_old_poses():
    fake_ros.Bus.reset()
    node = fake_ros.Node('t')
    tf = TfPose(node, 0.5)
    assert tf.get('map', 'base_footprint') is None and tf.why() == 'not known yet'
    fake_ros.Tf.frames = {'base_footprint': (1.0, 2.0, 0.5)}
    fake_ros.Clock.t = 10.0
    assert tf.get('map', 'base_footprint') == pytest.approx((1.0, 2.0, 0.5))
    fake_ros.Tf.stamp = 9.6                     # 0.4 s old: fine
    assert tf.get('map', 'base_footprint') is not None
    fake_ros.Tf.stamp = 9.4                     # 0.6 s old: refused
    assert tf.get('map', 'base_footprint') is None and tf.why() == '0.6 s old'
    fake_ros.Tf.stamp = 11.0                    # AMCL stamps its transform 1 s ahead of time: fine
    assert tf.get('map', 'base_footprint') == pytest.approx((1.0, 2.0, 0.5))
    fake_ros.Tf.stamp = 40.0                    # 30 s ahead is no pose at all: the clock jumped, or a frozen pose
    assert tf.get('map', 'base_footprint') is None and tf.why() == 'stamped 30 s ahead of the clock (did the clock jump?)'
    fake_ros.Tf.stamp = 0.0
    fake_ros.Clock.t = 1.7e9                    # stamp 0 next to a wall clock: drivers on sim time
    assert tf.get('map', 'base_footprint') is None and 'sim:=false' in tf.why()
    assert TfPose(node, 0.0).get('map', 'base_footprint') is not None      # 0 = check switched off
    fake_ros.Bus.reset()


def test_frozen_pose_stops_the_robot(tmp_path):
    w = driving(tmp_path)
    follow = []
    fake_ros.Bus.subs.setdefault('/vn/cmd_follow', []).append(lambda m: follow.append(w.t))
    w.freeze_tf()                               # AMCL or the odometry died: before, it drove on blind
    took = stops_within(w, P.pose_max_age_s + 2 * DT)
    assert took >= P.pose_max_age_s - DT and w.last_reason() == 'pose'
    assert any('drive: pose (no fresh place on the map)' in ln for ln in w.lines(w.arbiter))
    at = list(w.pose)
    del follow[:]
    w.run(5.0)
    assert w.pose == at and not w.moving()
    assert follow == []                         # the follower sends nothing on an old pose
    assert warned(w.follower, 'no command sent: the place on the map is')
    assert warned(w.watch, "LiDAR watch cannot check: the place of laser_frame on the map is")
    w.tf_on, fake_ros.Tf.stamp = True, None     # the pose is back: it goes on
    assert w.run(2.0, until=w.moving)
    w.close()


def test_planner_dies_in_a_run_and_the_robot_stops(tmp_path):
    w = driving(tmp_path)
    w.kill(w.planner)                           # /vn/state stays DRIVING for ever: before, nothing noticed
    took = stops_within(w, P.state_timeout_s + 2 * DT)
    assert took > 0.5 and w.last_reason() == 'planner'
    assert any('drive: planner (the planner went quiet)' in ln for ln in w.lines(w.arbiter))
    w.run(5.0)
    assert not w.moving()
    w.close()


def test_planner_says_its_state_five_times_a_second(tmp_path):
    w = World(tmp_path)
    times = []
    fake_ros.Bus.subs.setdefault('/vn/state', []).append(lambda m: times.append(w.t))
    w.run(3.0)
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert len(times) >= 14 and max(gaps) <= 0.2 + 1e-6 < P.state_timeout_s / 3
    w.close()


def test_a_normal_run_never_trips_the_new_stops(tmp_path):
    w = World(tmp_path)
    w.run_to(GO_T)
    w.go()
    assert w.run(200.0, until=lambda: w.state() == 'ARRIVED')
    w.close()
    reasons = set(ln.split('drive: ')[1].split(' ')[0] for ln in w.lines(w.arbiter) if ln.startswith('drive: '))
    assert reasons <= {'camera', 'state', 'timeout', 'follow'}, reasons
    assert not [ln for ln in sum(w.logs().values(), []) if ln[0] in ('warn', 'error') and 'ARMED' not in ln[1]]
    log = [f for f in os.listdir(tmp_path) if f.endswith('_arbiter.csv')][0]
    head = open(os.path.join(tmp_path, log)).readline().strip().split(',')
    assert head[12:15] == ['watch_ok', 'state_ok', 'pose_age_s']       # v2 columns keep their places
    assert head[15:] == ['low_stop', 'low_ok', 'slow']                  # v3 columns only at the end


def test_late_map_link_does_not_end_the_reverse(tmp_path):
    # Mapping is busy 0.7 s with every scan it keeps, so the map link is late again and again (it is stamped
    # only 0.2 s ahead). Before, the first late pose in the reverse said "behind is not clear" and the run
    # ended in NO_PATH with free floor behind the robot. Low block: only the camera sees it.
    # v3 (16 Nov audit d): the camera only stops, so the reverse comes after the stop held cam_retry_s, and the
    # robot cannot get round a block only the camera sees: one back up here, then it stops and reports.
    w = World(tmp_path, cam_retry_max=1, **sim_nav.SCENARIOS['C_low_block'])
    st = {'busy_until': 0.0, 'last_kept': -9.0, 'stamp': 0.0, 'next_scan': 0.0, 'waiting': None}
    plain_step = w.step

    def step():
        t = fake_ros.Clock.t + DT
        if t >= st['next_scan']:
            st['next_scan'] += 0.1
            st['waiting'] = t - 0.1
        if t >= st['busy_until'] and st['waiting'] is not None:
            scan_t, st['waiting'] = st['waiting'], None
            st['stamp'] = scan_t
            if scan_t - st['last_kept'] >= 0.5:
                st['last_kept'], st['busy_until'] = scan_t, t + 0.7
        fake_ros.Tf.stamp = min(st['stamp'] + 0.2, t - 0.02)
        plain_step()
    w.step = step
    w.run_to(GO_T)
    w.go()
    assert w.run(250.0, until=lambda: w.state() in ('ARRIVED', 'NO_PATH'))
    w.close()
    reverse = sum(1 for _, v in w.sent if v < 0.0)
    assert w.state() == 'NO_PATH' and w.planner.ms.why.startswith('camera stop held') and w.touches == 0, w.logs()
    assert reverse >= 30, 'the reverse was cut short: %d commands' % reverse
    assert 'backed_up' in w.lines(w.follower)
    assert any('pose' in ln for ln in w.lines(w.arbiter))       # the late pose did stop the wheels for a moment


# (5) a second set of our nodes, and a stop that cannot be cut short

def second_set(w, tmp_path, last_path=None):
    """A new TAB 3 while the old one is still alive: five more of our nodes on the same robot."""
    from vectornav_m4 import arbiter_node, camera_guard_node, follower_node, lidar_watch_node as lw, planner_node as pl
    from sensor_msgs.msg import CameraInfo
    import fake_world
    fake_ros.Bus.overrides = dict(fake_ros.Bus.overrides, drive=True, log_dir=str(tmp_path / 'new'))
    new = [pl.PlannerNode(), follower_node.FollowerNode(), lw.LidarWatchNode(), camera_guard_node.CameraGuardNode(),
           arbiter_node.ArbiterNode()]
    w.nodes += new
    fake_ros.Bus.publish('/map', w.grid)
    fake_ros.Bus.publish('/ascamera/camera_publisher/depth0/camera_info', CameraInfo(
        k=[fake_world.FX, 0, fake_world.CAM_W / 2, 0, fake_world.FX, fake_world.CAM_H / 2, 0, 0, 1],
        width=fake_world.CAM_W, height=fake_world.CAM_H))
    if last_path is not None:       # real ROS keeps the last path for late joiners; the fake bus does not
        new[1].on_path(last_path)
        new[2].on_path(last_path)
    return new


def test_an_old_set_that_is_still_alive_holds_the_robot(tmp_path):
    # Lost tab: the old TAB 3 was only e-stopped, its five nodes stay alive and its planner still says DRIVING.
    # Before, a new armed TAB 3 listened to the old planner and follower and drove with no goal sent.
    w = driving(tmp_path)
    paths = []
    fake_ros.Bus.subs.setdefault('/vn/path', []).append(paths.append)
    w.go()                                      # plan again, to catch the path message the old planner keeps
    w.run(1.0)
    fake_ros.Bus.publish('/vn/estop', Bool(data=True))
    w.run(1.0)
    assert not w.moving() and w.last_reason() == 'estop' and w.state() == 'DRIVING'
    for phase in range(4):                      # the new timers can fall anywhere between the old ones
        w.run(phase * DT)
    old_arbiter = w.arbiter
    new = second_set(w, tmp_path, paths[-1])
    new_arbiter = new[4]
    at = list(w.pose)
    w.run(10.0)
    assert all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in new_arbiter.pub.sent)
    assert w.pose == at and never_moved_since(w, w.t - 10.0)
    assert new_arbiter.last_reason == 'twin'
    said = [ln for ln in w.lines(new_arbiter) if ln.startswith('drive: ')]
    assert 'drive: twin (another TAB 3 is still alive)' in said and 'drive: follow' not in said
    assert any(level == 'error' and 'ANOTHER TAB 3 IS STILL ALIVE (2 planners, 2 followers, 2 arbiters)' in line
               for level, line in new_arbiter.logger.lines)
    assert old_arbiter.twin                     # the old one sees it too and would hold without the e-stop
    # the kill box: the old five are gone. The new set works like a fresh start: no motion until a goal is sent
    for n in w.nodes[:5]:
        w.kill(n)
    w.nodes = list(new)
    w.planner, w.follower, w.watch, w.camera, w.arbiter = new
    w.run(3.0)
    assert new_arbiter.twin == '' and new_arbiter.last_reason != 'twin'
    assert all(m.linear.x == 0.0 for m in new_arbiter.pub.sent)
    w.run_to(w.t + P.goal_hold_s)
    w.go()
    assert w.run(20.0, until=w.moving) and new_arbiter.last_reason == 'follow'
    w.close()


def never_moved_since(w, t0):
    return all(v == 0.0 for t, v in w.sent if t >= t0)


def test_two_sets_hold_each_other_also_without_an_estop(tmp_path):
    w = driving(tmp_path)                       # the old set is armed and on its way
    old_arbiter = w.arbiter
    new = second_set(w, tmp_path)
    w.run(0.5 + 2 * DT)                         # the look comes twice a second
    assert old_arbiter.last_reason == 'twin'
    n_old, n_new = len(old_arbiter.pub.sent), len(new[4].pub.sent)
    w.run(5.0)
    assert new[4].last_reason == 'twin'
    assert all(m.linear.x == 0.0 for m in old_arbiter.pub.sent[n_old:] + new[4].pub.sent[n_new:])
    assert all(m.linear.x == 0.0 for m in new[4].pub.sent)      # the new one never sent a drive command at all
    w.close()


def test_a_fresh_arbiter_does_not_drive_in_its_first_seconds(tmp_path):
    # the time a new arbiter needs to see an old set. In a normal start nothing asks it to drive this early.
    from vectornav_m4 import arbiter_node
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path), 'drive': True}
    fake_ros.Tf.frames = {'base_footprint': (2.0, 2.0, 0.0)}
    arb = arbiter_node.ArbiterNode()
    go = Twist()
    go.linear.x = 0.15
    seen = []
    while fake_ros.Clock.t < 4.0:
        fake_ros.Clock.t += DT
        fake_ros.Bus.publish('/vn/state', String(data='DRIVING'))
        fake_ros.Bus.publish('/vn/cmd_follow', go)
        fake_ros.Bus.publish('/vn/camera_stop', Bool(data=False))
        fake_ros.Bus.publish('/vn/watch_ok', Bool(data=True))
        arb.run_timers()
        seen.append((round(fake_ros.Clock.t, 2), arb.pub.sent[-1].linear.x, arb.last_reason))
    assert all(v == 0.0 and why == 'start' for t, v, why in seen if t < arbiter_node.START_HOLD_S - 1e-6)
    assert all(v == 0.15 and why == 'follow' for t, v, why in seen if t >= arbiter_node.START_HOLD_S + DT)
    assert any('drive: start (this arbiter has only just started)' in ln[1] for ln in arb.logger.lines)
    assert arbiter_node.START_HOLD_S < P.goal_hold_s        # never in the way of a real goal
    arb.on_stop()


def test_twin_check_can_be_switched_off(tmp_path):
    w = World(tmp_path, twin_check=False)
    assert w.arbiter.twin_check is False
    second_set(w, tmp_path)
    w.run(2.0)
    assert w.arbiter.twin == '' and w.last_reason() != 'twin'
    w.close()


def test_one_set_never_sees_a_twin(tmp_path):
    w = World(tmp_path)
    w.run_to(GO_T)
    w.go()
    assert w.run(200.0, until=lambda: w.state() == 'ARRIVED')
    said = [ln for ln in w.lines(w.arbiter) if ln.startswith('drive: ')]
    assert w.arbiter.twin == '' and not any('twin' in ln or 'start' in ln for ln in said), said
    w.close()


def signal_child(tmp_path):
    import subprocess
    import sys
    here = os.path.dirname(os.path.abspath(__file__))
    out = str(tmp_path / 'cmds.txt')
    proc = subprocess.Popen([sys.executable, os.path.join(here, 'signal_runner.py'), str(tmp_path), out],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    assert proc.stdout.readline().strip() == 'READY', proc.stderr.read()
    return proc, out


@pytest.mark.parametrize('second, gap', [('SIGINT', 0.001), ('SIGINT', 0.010), ('SIGINT', 0.030), ('SIGINT', 0.060),
                                         ('SIGTERM', 0.020), ('SIGHUP', 0.005)])
def test_a_second_signal_cannot_cut_the_stop_short(tmp_path, second, gap):
    # ros2 launch passes Ctrl+C on to each node a second time, and people press it twice.
    # Before, the second signal ended the five stop commands after one to three.
    import signal
    import time
    proc, out = signal_child(tmp_path)
    try:
        time.sleep(0.4)
        sent = time.time()
        proc.send_signal(signal.SIGINT)
        time.sleep(gap)
        proc.send_signal(getattr(signal, second))
        time.sleep(0.02)
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)     # and a third for good measure
        proc.wait(5.0)
    finally:
        if proc.poll() is None:
            proc.kill()
        err = proc.stderr.read()
    rows = [ln.split() for ln in open(out).read().splitlines()]
    after = [float(v) for t, v in rows if v != 'EXIT' and float(t) >= sent]
    assert rows[-1][1] == 'EXIT' and 'Traceback' not in err, err
    assert after.count(0.0) == 5 and after[-5:] == [0.0] * 5, after
    assert 'stopped. log:' not in err           # (the fake logger keeps its lines to itself)


def test_one_signal_of_each_kind_stops_cleanly(tmp_path):
    import signal
    import time
    for i, name in enumerate(('SIGINT', 'SIGTERM', 'SIGHUP')):
        d = tmp_path / name
        d.mkdir()
        proc, out = signal_child(d)
        time.sleep(0.3)
        sent = time.time()
        proc.send_signal(getattr(signal, name))
        proc.wait(5.0)
        err = proc.stderr.read()
        rows = [ln.split() for ln in open(out).read().splitlines()]
        after = [float(v) for t, v in rows if v != 'EXIT' and float(t) >= sent]
        assert 'Traceback' not in err and after[-5:] == [0.0] * 5 and after.count(0.0) == 5, (name, after, err)


# (6) the two watch strips follow the body size

def test_strips_keep_the_old_numbers_for_the_old_body():
    p = Params()
    assert p.watch_half_m == 0.18 and p.cam_half_m == 0.13


def test_strips_grow_with_a_bigger_body():
    p = Params(body_rear_m=0.10, body_front_m=0.30, body_half_width_m=0.14)
    assert p.inflate_m == pytest.approx(0.2220, abs=1e-4)
    assert p.watch_half_m == pytest.approx(p.inflate_m + 0.015) and p.watch_half_m > 0.18
    assert p.cam_half_m == pytest.approx(0.175)
    # a bigger number in the yaml still wins
    wide = Params(body_rear_m=0.10, body_front_m=0.30, body_half_width_m=0.14, watch_path_half_m=0.30,
                  cam_half_width_m=0.20)
    assert wide.watch_half_m == 0.30 and wide.cam_half_m == 0.20


def test_lidar_strip_and_camera_strip_use_the_body_size():
    old, big = Params(), Params(body_rear_m=0.10, body_front_m=0.30, body_half_width_m=0.14)
    g = np.zeros((60, 80), dtype=bool)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = True
    path = [(0.5 + 0.05 * i, 1.5, 0.0, 0.0) for i in range(50)]
    pts = np.array([[1.3, 1.71], [1.32, 1.71], [1.34, 1.71], [1.36, 1.71]])     # 0.21 m beside the path
    for p, n in ((old, 0), (big, 4)):
        gm = gridmap.GridMap(80, 60, 0.05, 0.0, 0.0, np.where(g, 100, 0).ravel(), p)
        assert len(watch.blocking_points(pts, gm, path, 0, p)) == n
    # camera: a post 0.15 m to the side, 0.33 m ahead. Outside the old 0.13 m strip, inside the wide body's.
    # (closer than 0.25 m the lens cannot see that far to the side at all, whatever the strip is)
    w, h, fx = 640, 480, 589.0
    z = np.zeros((h, w), dtype=np.float32)
    u0 = int(w / 2 + 0.15 * fx / 0.33)
    z[150:330, u0 - 15:u0 + 15] = 0.33
    a_old, a_big = camera.analyse(z, fx, fx, w / 2, h / 2, old), camera.analyse(z, fx, fx, w / 2, h / 2, big)
    assert a_old['n_near'] == 0 and len(a_old['points']) == 0
    assert a_big['n_near'] >= big.cam_min_pixels and len(a_big['points']) > 0


def test_params_file_shows_the_worked_out_numbers(tmp_path):
    w = World(tmp_path)
    w.close()
    f = [f for f in os.listdir(tmp_path) if f.endswith('_arbiter_params.json')][0]
    d = json.load(open(os.path.join(tmp_path, f)))
    assert d['derived'] == {'inflate_m': 0.1624, 'watch_half_m': 0.18, 'cam_half_m': 0.13}
    for name in ('pose_max_age_s', 'state_timeout_s', 'watch_timeout_s', 'goal_hold_s', 'body_rear_m'):
        assert name in d['params']
