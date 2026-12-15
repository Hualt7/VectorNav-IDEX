"""Runs our five real ROS nodes against a fake robot in the made-up lab (no ROS needed).

Catches wiring mistakes: wrong topic names, message fields, start-up order.
"""
import os

from fake_world import P, World, fake_ros, sim_nav
from vectornav_m4 import arbiter_node

from geometry_msgs.msg import Twist
from std_msgs.msg import String


def run_world(tmp_path, hidden_tall=(), hidden_low=(), t_max=200.0):
    w = World(tmp_path, hidden_tall=hidden_tall, hidden_low=hidden_low)
    w.run_to(P.goal_hold_s + 0.5)       # a goal sent sooner is dropped
    w.go()
    w.run(t_max, until=lambda: w.state() in ('ARRIVED', 'NO_PATH'))
    w.close()
    return w.planner.ms, w.goal_error(), w.touches, w.states, w.logs()


def test_nodes_drive_to_finish(tmp_path):
    ms, err, touches, states, logs = run_world(tmp_path)
    assert ms.state == 'ARRIVED', logs['vn_planner'][-5:]
    assert err < 0.20 and touches == 0
    assert not [ln for ln in sum(logs.values(), []) if ln[0] == 'error']
    files = os.listdir(tmp_path)
    assert any(f.endswith('_arbiter.csv') for f in files) and any(f.endswith('_params.json') for f in files)


def test_nodes_replan_round_tall_block(tmp_path):
    ms, err, touches, states, logs = run_world(tmp_path, hidden_tall=sim_nav.SCENARIOS['B_tall_block']['hidden_tall'])
    assert ms.state == 'ARRIVED' and touches == 0 and ms.replans >= 1
    assert any('blocked' in ln[1] for ln in logs['vn_lidar_watch'])


def test_nodes_camera_stops_for_low_block(tmp_path):
    # v3 (16 Nov audit d): the camera only stops. A low block that only the camera sees is not marked, so after
    # cam_retry_max back ups the robot stops and reports. In v2 the camera marked it and the robot drove round.
    ms, err, touches, states, logs = run_world(tmp_path, hidden_low=sim_nav.SCENARIOS['C_low_block']['hidden_low'])
    assert ms.state == 'NO_PATH' and touches == 0
    assert any('STOP' in ln[1] for ln in logs['vn_camera_guard'])
    assert 'BACKING_UP' in states
    assert ms.cam_tries == P.cam_retry_max and not ms.gm.marks


def test_arbiter_holds_stop_without_camera(tmp_path):
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path)}
    arb = arbiter_node.ArbiterNode()
    out = []
    fake_ros.Bus.subs.setdefault('/controller/cmd_vel', []).append(lambda m: out.append(m.linear.x))
    fake_ros.Bus.publish('/vn/state', String(data='DRIVING'))
    tw = Twist()
    tw.linear.x = 0.15
    for _ in range(10):
        fake_ros.Clock.t += 0.05
        fake_ros.Bus.publish('/vn/cmd_follow', tw)
        arb.run_timers()
    assert out and max(out) == 0.0      # no camera message yet = stopped
    arb.on_stop()
