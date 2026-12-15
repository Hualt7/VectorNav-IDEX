from glob import glob

from setuptools import setup

package_name = 'vectornav_m4'

setup(
    name=package_name,
    version='3.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team VectorNav',
    maintainer_email='robo304@vectornav.local',
    description='ROBO 304 planner, follower, LiDAR watch, camera guard, low sensors, passage and dot (M4 to M6)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vn_planner = vectornav_m4.planner_node:main',
            'vn_follower = vectornav_m4.follower_node:main',
            'vn_lidar_watch = vectornav_m4.lidar_watch_node:main',
            'vn_camera_guard = vectornav_m4.camera_guard_node:main',
            'vn_arbiter = vectornav_m4.arbiter_node:main',
            'odom_check = vectornav_m4.odom_check:main',
            'vn_low_sensors = vectornav_m4.low_node:main',
            'vn_passage = vectornav_m4.passage_node:main',
            'vn_dot = vectornav_m4.dot_node:main',
        ],
    },
)
