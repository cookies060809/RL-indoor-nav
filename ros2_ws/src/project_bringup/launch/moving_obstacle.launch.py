"""Spawn a translating household obstacle and drive it along a route.

Works against any already-running Gazebo instance started by `home_sim`,
`ppo_nav` or `nav2_nav`; the spawner talks to that gzserver through
/spawn_entity, so no world file is modified.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('project_bringup')
    default_model = os.path.join(share, 'models', 'moving_obstacle', 'model.sdf')
    model = LaunchConfiguration('model')
    script = os.path.join(share, 'scripts', 'moving_obstacle.py')

    x0 = LaunchConfiguration('x0')
    y0 = LaunchConfiguration('y0')
    yaw0 = LaunchConfiguration('yaw0')
    route = LaunchConfiguration('route')
    # `route` is the whole waypoint list; its first entry is where the model is
    # parked at and the walker starts steering towards the second one.
    waypoints = ['waypoints:=', route]

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_moving_obstacle',
        output='screen',
        arguments=['-file', model, '-entity', 'moving_obstacle',
                   '-x', x0, '-y', y0, '-Y', yaw0])

    walker = TimerAction(
        period=3.0,
        actions=[ExecuteProcess(
            cmd=[
                '/usr/bin/python3', script, '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', ['mode:=', LaunchConfiguration('mode')],
                '-p', ['speed:=', LaunchConfiguration('speed')],
                '-p', ['dwell:=', LaunchConfiguration('dwell')],
                '-p', ['cycles:=', LaunchConfiguration('cycles')],
                '-p', waypoints,
            ],
            output='screen')])

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=default_model),
        DeclareLaunchArgument('x0', default_value='-3.0'),
        DeclareLaunchArgument('y0', default_value='2.0'),
        DeclareLaunchArgument('yaw0', default_value='0.0'),
        DeclareLaunchArgument('route', default_value='-3.0,2.0;-3.0,-2.0'),
        DeclareLaunchArgument('mode', default_value='cross'),
        DeclareLaunchArgument('speed', default_value='0.25'),
        DeclareLaunchArgument('dwell', default_value='2.0'),
        DeclareLaunchArgument('cycles', default_value='2'),
        spawn,
        walker,
    ])
