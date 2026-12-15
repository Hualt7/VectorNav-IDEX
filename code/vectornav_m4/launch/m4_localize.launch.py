"""ros2 launch vectornav_m4 m4_localize.launch.py map:=/full/path/to/map.yaml [start_x:=0 start_y:=0 start_yaw:=0]

Only the saved map and AMCL. No Nav2 planner or controller: our own nodes do that.
map:= must be given. There is no default map, so a line without it stops at once with an error.
Start Hiwonder's robot drivers first, in their own tab (robot.launch.py sim:=false).
robot:=true starts them from here instead (the same robot.launch.py, with sim:=false).
If mapping started on the start spot, the start pose is 0, 0, 0.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _cfg(name):
    src = os.path.expanduser('~/ros2_ws/src/vectornav_m4/config/' + name)
    return src if os.path.isfile(src) else os.path.join(get_package_share_directory('vectornav_m4'), 'config', name)


def _robot_launch():
    src = '/home/ubuntu/ros2_ws/src/slam/launch/include/robot.launch.py'
    return src if os.path.isfile(src) else os.path.join(get_package_share_directory('slam'), 'launch/include/robot.launch.py')


def _map_picture(map_yaml):
    """The picture file named in the map yaml. A map saved in a hurry can lack it: say so here, in one clear line."""
    image = ''
    with open(map_yaml) as f:
        for line in f:
            if line.strip().startswith('image:'):
                image = line.split(':', 1)[1].strip().strip('\'"')
    if not image:
        raise RuntimeError('no "image:" line in the map file: %s' % map_yaml)
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(map_yaml), image)
    if not os.path.isfile(image):
        raise RuntimeError('map picture not found: %s (named in %s)' % (image, map_yaml))
    return image


def _localize(context):
    """Map server and AMCL. A map file or picture that is not there stops the launch here, before anything starts."""
    lc = LaunchConfiguration
    map_yaml = os.path.abspath(os.path.expanduser(lc('map').perform(context)))
    if not os.path.isfile(map_yaml):
        raise RuntimeError('map file not found: %s' % map_yaml)
    _map_picture(map_yaml)
    start = {'initial_pose.x': ParameterValue(lc('start_x'), value_type=float),
             'initial_pose.y': ParameterValue(lc('start_y'), value_type=float),
             'initial_pose.yaw': ParameterValue(lc('start_yaw'), value_type=float)}
    localize = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[lc('amcl_params'), start]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen', parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
    ]
    # like Hiwonder's navigation launch: give the drivers time to start first
    return [LogInfo(msg='map: ' + map_yaml), TimerAction(period=5.0, actions=localize)]


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        # no default on purpose: a missing map:= is an error, not the wrong map
        DeclareLaunchArgument('map', description='full path of the saved map yaml, for example '
                                                 'map:=/home/ubuntu/ros2_ws/src/slam/maps/vn_home.yaml'),
        DeclareLaunchArgument('amcl_params', default_value=_cfg('amcl.yaml')),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        # safe by default: a line without robot:= never starts a second set of drivers
        DeclareLaunchArgument('robot', default_value='false',
                              description='true = also start Hiwonder robot drivers here (only when no drivers tab runs)'),
        OpaqueFunction(function=_localize),
        # robot.launch.py runs on sim time unless it is told sim:=false
        IncludeLaunchDescription(PythonLaunchDescriptionSource(_robot_launch()),
                                 launch_arguments={'sim': 'false'}.items(), condition=IfCondition(lc('robot'))),
    ])
