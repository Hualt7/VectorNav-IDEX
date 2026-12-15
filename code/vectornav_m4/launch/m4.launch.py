"""ros2 launch vectornav_m4 m4.launch.py [drive:=true] [params:=/path/to/m4_params.yaml]

Starts our seven nodes (v3.1: vn_passage and vn_dot for Phase 2 as well). Start the robot drivers and m4_localize.launch.py first.
Without drive:=true it is a dry run: everything runs and logs, but the robot never moves.
If the arbiter dies by itself (killed, crashed), zero commands are sent and the other six nodes are stopped.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CMD_TOPIC = '/controller/cmd_vel'       # the same as cmd_topic in m4_params.yaml


def _cfg(name):
    # use the yaml in src so edits work without a rebuild
    src = os.path.expanduser('~/ros2_ws/src/vectornav_m4/config/' + name)
    return src if os.path.isfile(src) else os.path.join(get_package_share_directory('vectornav_m4'), 'config', name)


def _arbiter_gone(arbiter):
    """The arbiter is the only node that writes the wheel command, and Hiwonder's controller keeps the last one.
    So when the arbiter process ends while the launch still runs (killed, crashed): send zeros, then stop the rest.
    After Ctrl+C in the launch tab nothing is done here: the arbiter sends its own zeros then.
    A mistake in here must never keep the launch from starting, so it then gives a note and no watch."""
    try:
        from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
        from launch.event_handlers import OnProcessExit
        from launch.events import Shutdown
        zeros = ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--times', '5', '--rate', '20', CMD_TOPIC,
                                    'geometry_msgs/msg/Twist', '{}'], output='screen')

        def on_exit(event, context):
            if getattr(context, 'is_shutdown', False):
                return None
            return [LogInfo(msg='the arbiter is gone: sending zero commands, then stopping everything'), zeros]
        return [
            RegisterEventHandler(OnProcessExit(target_action=arbiter, on_exit=on_exit)),
            RegisterEventHandler(OnProcessExit(target_action=zeros, on_exit=[
                EmitEvent(event=Shutdown(reason='the arbiter is gone'))])),
        ]
    except Exception as e:      # an older or different launch library
        return [LogInfo(msg='note: no arbiter watch in this launch (%s)' % e)]


def generate_launch_description():
    params = LaunchConfiguration('params')
    drive = LaunchConfiguration('drive')
    nodes = [Node(package='vectornav_m4', executable=exe, name=exe, output='screen', emulate_tty=True,
                  parameters=[params])
             for exe in ('vn_planner', 'vn_follower', 'vn_lidar_watch', 'vn_camera_guard', 'vn_passage', 'vn_dot')]
    arbiter = Node(package='vectornav_m4', executable='vn_arbiter', name='vn_arbiter', output='screen',
                   emulate_tty=True, parameters=[params, {'drive': drive}])
    nodes.append(arbiter)
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=_cfg('m4_params.yaml')),
        # safe by default: the robot only drives when the line says drive:=true
        DeclareLaunchArgument('drive', default_value='false',
                              description='true = armed, a goal makes the robot drive. false = dry run, it never moves'),
        LogInfo(msg=['params file: ', params]),
        # launch reads the word like yaml does, so True, yes, on and 1 arm the robot as well
        LogInfo(msg=['drive:=', drive, '   (true, yes, on or 1 = ARMED. Anything else = dry run)']),
        *nodes,
        *_arbiter_gone(arbiter),
    ])
