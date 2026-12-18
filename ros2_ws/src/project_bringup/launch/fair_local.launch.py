"""Fair local-controller comparison with one shared global path and safety node.

Both branches run the same simulation, map_server, AMCL, Nav2 planner_server,
route_manager (/global_path) and safety_node. Only the local controller differs:
  local_controller:=ppo   -> local_goal_node + bev_node + policy_node (/cmd_vel_rl)
  local_controller:=nav2  -> controller_server FollowPath (/cmd_vel_nav -> smoother)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rl_nav_pkg.launch_support import runtime_nodes
from rl_nav_pkg.model_profile import load_model_profile, runtime_parameters


def build_runtime(context):
    project_root = LaunchConfiguration('project_root').perform(context)
    model_id = LaunchConfiguration('model_id').perform(context)
    local_controller = LaunchConfiguration('local_controller').perform(context)
    if local_controller not in ('ppo', 'nav2'):
        raise ValueError('local_controller must be ppo or nav2')
    wpr_share = get_package_share_directory('wpr_simulation2')
    nav2_params = os.path.join(wpr_share, 'config', 'nav2_params.yaml')
    map_yaml = LaunchConfiguration('map_yaml').perform(context)
    initial_x = float(LaunchConfiguration('initial_x').perform(context))
    initial_y = float(LaunchConfiguration('initial_y').perform(context))
    initial_yaw = float(LaunchConfiguration('initial_yaw').perform(context))
    cfg = load_model_profile(project_root, model_id)
    _, safety, _ = runtime_parameters(cfg, navigation=True)

    nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[nav2_params, {'yaml_filename': map_yaml, 'use_sim_time': True}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[nav2_params, {
                 'use_sim_time': True, 'set_initial_pose': True,
                 'initial_pose.x': initial_x, 'initial_pose.y': initial_y,
                 'initial_pose.z': 0.0, 'initial_pose.yaw': initial_yaw}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'amcl']}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[nav2_params, {'use_sim_time': True}]),
        Node(package='rl_nav_pkg', executable='route_manager', name='route_manager', output='screen',
             parameters=[{'use_sim_time': True, 'blocked_timeout': 0.0}]),
    ]
    if local_controller == 'ppo':
        nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                          name='lifecycle_manager_navigation', output='screen',
                          parameters=[{'use_sim_time': True, 'autostart': True,
                                       'node_names': ['planner_server']}]))
        nodes.extend(runtime_nodes(context, navigation=True, include_route_manager=False))
    else:
        nodes.extend([
            Node(package='nav2_controller', executable='controller_server', name='controller_server',
                 output='screen', parameters=[nav2_params, {'use_sim_time': True}],
                 remappings=[('cmd_vel', 'cmd_vel_nav')]),
            Node(package='nav2_velocity_smoother', executable='velocity_smoother',
                 name='velocity_smoother', output='screen',
                 parameters=[nav2_params, {'use_sim_time': True}],
                 remappings=[('cmd_vel', 'cmd_vel_nav'),
                             ('cmd_vel_smoothed', '/cmd_vel_nav_smoothed')]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation', output='screen',
                 parameters=[{'use_sim_time': True, 'autostart': True,
                              'node_names': ['planner_server', 'controller_server',
                                             'velocity_smoother']}]),
            Node(package='safety_pkg', executable='safety_node', name='safety_node', output='screen',
                 parameters=[{**safety, 'candidate_topic': '/cmd_vel_nav_smoothed'}]),
            Node(package='rl_nav_pkg', executable='path_follow_bridge', name='path_follow_bridge',
                 output='screen', parameters=[{'use_sim_time': True}]),
        ])
    return nodes


def generate_launch_description():
    wpr_share = get_package_share_directory('wpr_simulation2')
    default_map_yaml = os.path.join(wpr_share, 'maps', 'map.yaml')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('project_bringup'), 'launch', 'home_sim.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'pose_x': LaunchConfiguration('pose_x'),
            'pose_y': LaunchConfiguration('pose_y'),
            'pose_yaw': LaunchConfiguration('pose_yaw'),
            'world': LaunchConfiguration('world'),
            'furniture': LaunchConfiguration('furniture'),
            'use_sim_time': 'true',
        }.items())
    runtime = OpaqueFunction(function=build_runtime)
    rviz = TimerAction(
        period=4.0,
        actions=[Node(package='rviz2', executable='rviz2', name='rviz2',
                      arguments=['-d', os.path.join(wpr_share, 'rviz', 'navi.rviz')],
                      condition=IfCondition(LaunchConfiguration('rviz')), output='screen')])
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=os.path.expanduser('~/ROS2hw')),
        DeclareLaunchArgument('model_id', default_value='ppo_v2_recommended'),
        DeclareLaunchArgument('local_controller', default_value='ppo'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('policy', default_value='true'),
        DeclareLaunchArgument('pose_x', default_value='-6.0'),
        DeclareLaunchArgument('pose_y', default_value='-0.5'),
        DeclareLaunchArgument('pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('world', default_value=os.path.join(wpr_share, 'worlds', 'robocup_home.world')),
        DeclareLaunchArgument('furniture', default_value='true'),
        DeclareLaunchArgument('map_yaml', default_value=default_map_yaml),
        DeclareLaunchArgument('initial_x', default_value='-5.9'),
        DeclareLaunchArgument('initial_y', default_value='-0.5'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        simulation,
        runtime,
        rviz,
    ])
