import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rl_nav_pkg.model_profile import load_model_profile, runtime_parameters



def runtime_nodes(context, navigation=False, include_route_manager=True, route_manager_parameters=None):
    root = LaunchConfiguration('project_root').perform(context)
    model_id = LaunchConfiguration('model_id').perform(context)
    cfg = load_model_profile(root, model_id)
    bev, safety, local = runtime_parameters(cfg, navigation)
    print('[demo] local stop radius 0.08 m, hold time 1.0 s',flush=True)
    safety.update(safety_margin=0.10)
    local.update(goal_radius=0.08,goal_hold_seconds=1.0)
    bev.update(goal_frame='map' if navigation else LaunchConfiguration('goal_frame').perform(context),
               goal_x=float(LaunchConfiguration('initial_x' if navigation else 'goal_x').perform(context)),
               goal_y=float(LaunchConfiguration('initial_y' if navigation else 'goal_y').perform(context)))
    nodes = [Node(package='bev_pkg', executable='bev_node', name='bev_node', output='screen', parameters=[bev]),
             Node(package='safety_pkg', executable='safety_node', name='safety_node', output='screen', parameters=[safety])]
    if navigation:
        if 'NAV_LOOKAHEAD_M' in os.environ:
            distance = float(os.environ['NAV_LOOKAHEAD_M'])
            if distance not in (0.6, 0.8, 1.0, 1.2):
                raise ValueError('Expected NAV_LOOKAHEAD_M in 0.6, 0.8, 1.0, 1.2')
            local['lookahead'] = distance
        if 'NAV_LOOKAHEAD_MODE' in os.environ:
            mode = os.environ['NAV_LOOKAHEAD_MODE']
            if mode not in ('fixed', 'curvature', 'clearance', 'doorway'):
                raise ValueError('Expected NAV_LOOKAHEAD_MODE in fixed, curvature, clearance, doorway')
            local['lookahead_mode'] = mode
        if 'NAV_LOOKAHEAD_M' in os.environ or 'NAV_LOOKAHEAD_MODE' in os.environ:
            print(f'[review] model={model_id} lookahead={local["lookahead"]} m '
                  f'mode={local["lookahead_mode"]}', flush=True)
        if include_route_manager:
            params = {'use_sim_time': True}
            if route_manager_parameters:
                params.update(route_manager_parameters)
            nodes.append(ExecuteProcess(cmd=['python3',os.path.join(os.environ['D'],'retry_route.py'),
                    '--ros-args','-p','use_sim_time:=true'],output='screen'))
        nodes.append(Node(package='rl_nav_pkg', executable='local_goal_node', name='local_goal_node',
                          output='screen', parameters=[local]))
    command = ['bash', root + '/training/scripts/run_policy.sh', model_id,
               '-p', 'goal_mode:=' + ('local' if navigation else 'final'),
               '-p', 'require_navigation_status:=' + ('true' if navigation else 'false'),
               '-p', 'goal_stop_radius:=' + '0.08',
               '-p', 'goal_hold_seconds:=' + str(cfg['environment']['goal_hold_seconds'])]
    nodes.append(ExecuteProcess(condition=IfCondition(LaunchConfiguration('policy')), cmd=command, output='screen'))
    return nodes

def precision_runtime(context):
    nodes=runtime_nodes(context, navigation=True)
    return nodes



def generate_launch_description():
    project_root = LaunchConfiguration('project_root')
    model_id = LaunchConfiguration('model_id')
    use_rviz = LaunchConfiguration('rviz')
    run_policy = LaunchConfiguration('policy')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')

    wpr_share = get_package_share_directory('wpr_simulation2')
    default_map_yaml = os.path.join(wpr_share, 'maps', 'map.yaml')
    map_yaml = LaunchConfiguration('map_yaml')
    nav2_params = os.path.join(wpr_share, 'config', 'nav2_params.yaml')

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

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[nav2_params, {'yaml_filename': map_yaml, 'use_sim_time': True}])

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            nav2_params,
            {
                'use_sim_time': True,
                'set_initial_pose': True,
                'alpha1': 0.01, 'alpha2': 0.01, 'alpha3': 0.01, 'alpha4': 0.01, 'alpha5': 0.01,
                'update_min_d': 0.05, 'update_min_a': 0.08, 'max_beams': 180, 'sigma_hit': 0.08,
                'laser_max_range': 10.0,
                'initial_pose.x': ParameterValue(initial_x, value_type=float),
                'initial_pose.y': ParameterValue(initial_y, value_type=float),
                'initial_pose.z': 0.0,
                'initial_pose.yaw': ParameterValue(initial_yaw, value_type=float),
            },
        ])

    planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': True}])

    localization_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }])

    navigation_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['planner_server'],
        }])

    runtime = OpaqueFunction(function=lambda context: runtime_nodes(context, navigation=True))

    rviz = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', os.path.join(wpr_share, 'rviz', 'navi.rviz')],
                condition=IfCondition(use_rviz),
                output='screen')])

    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=os.path.expanduser('~/ROS2hw')),
        DeclareLaunchArgument('model_id', default_value='ppo_v2_recommended'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('policy', default_value='true'),
        DeclareLaunchArgument('pose_x', default_value='-6.0'),
        DeclareLaunchArgument('pose_y', default_value='-0.5'),
        DeclareLaunchArgument('pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('world', default_value=os.path.join(wpr_share, 'worlds', 'robocup_home.world')),
        DeclareLaunchArgument('furniture', default_value='true'),
        DeclareLaunchArgument('map_yaml', default_value=default_map_yaml),
        # Spawn is at (-6.0, -0.5), exactly on the map edge; AMCL starts 0.1 m inside
# so the global planner does not reject the start pose as out of costmap. For an
# interior start pose, pass initial_x:=<pose_x> so AMCL matches the robot.
        DeclareLaunchArgument('initial_x', default_value='-5.9'),
        DeclareLaunchArgument('initial_y', default_value='-0.5'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        simulation,
        map_server,
        amcl,
        localization_manager,
        planner,
        navigation_manager,
        runtime,
        rviz,
    ])
