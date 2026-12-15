"""Runs the real ArbiterNode under ros_io.run() on fake ROS, with real signals (for test_safety.py).

    python3 signal_runner.py /path/to/log_dir /path/to/cmds.txt

The arbiter is made to send "drive" all the time. Every wheel command it publishes is written down with its time.
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))

import fake_ros  # noqa: E402
fake_ros.install()

import rclpy  # noqa: E402
from vectornav_m4 import arbiter, arbiter_node, ros_io  # noqa: E402

log_dir, out_path = sys.argv[1], sys.argv[2]
fake_ros.Bus.reset()
fake_ros.Bus.overrides = {'log_dir': log_dir, 'drive': True}
arbiter.arbitrate = lambda *a, **k: (0.15, 0.0, 'follow')      # the robot is on its way
out = open(out_path, 'w', buffering=1)
fake_ros.Bus.subs.setdefault('/controller/cmd_vel', []).append(
    lambda m: out.write('%.6f %.3f\n' % (time.time(), m.linear.x)))


def spin(node):
    print('READY', flush=True)
    while True:
        time.sleep(0.005)
        fake_ros.Clock.t += 0.005
        node.run_timers()


rclpy.spin = spin
try:
    ros_io.run(arbiter_node.ArbiterNode)
finally:
    out.write('%.6f EXIT\n' % time.time())
