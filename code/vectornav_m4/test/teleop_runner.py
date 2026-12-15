"""Runs the real tools/vn_teleop.py on fake ROS and writes down every command it sends (for test_teleop.py).

    python3 teleop_runner.py /path/to/vn_teleop.py /path/to/log.txt [teleop arguments]

Like real rclpy: after shutdown a publish fails, and without SignalHandlerOptions.NO a Ctrl+C shuts ROS down first.
"""
import os
import runpy
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fake_ros  # noqa: E402
fake_ros.install()

import rclpy  # noqa: E402

script, log_path = sys.argv[1], sys.argv[2]
log = open(log_path, 'a', buffering=1)
up = [False]


def note(text):
    log.write('%.6f %s\n' % (time.monotonic(), text))


class Pub(fake_ros._Pub):
    def publish(self, msg):
        if not up[0]:
            note('publish_after_shutdown')
            raise RuntimeError('ROS is shut down')
        note('cmd %.4f %.7f' % (msg.linear.x, msg.angular.z))

    def get_subscription_count(self):
        return 1


def init(**kw):
    up[0] = True
    if kw.get('signal_handler_options', 'ALL') != 0:        # 0 = SignalHandlerOptions.NO in fake_ros
        def rclpy_sigint(signum, frame):
            up[0] = False
            raise KeyboardInterrupt
        signal.signal(signal.SIGINT, rclpy_sigint)
    note('init')


def shutdown():
    up[0] = False
    note('shutdown')


rclpy.init, rclpy.shutdown = init, shutdown
fake_ros.Node.create_publisher = lambda self, typ, topic, qos: Pub(topic)
sys.argv = [script] + sys.argv[3:]
try:
    runpy.run_path(script, run_name='__main__')
finally:
    note('exit')
