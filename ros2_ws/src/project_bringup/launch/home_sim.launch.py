"""Home world with a configurable robot spawn pose.

The course `robocup_home.launch.py` hardcodes the robot at (-6.0, -0.5), which
makes multi-start evaluation impossible without editing the course package.
This launch reproduces the same world, robot and furniture while exposing the
spawn pose and a headless mode for batch evaluation.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    wpr_share = get_package_share_directory('wpr_simulation2')
    world = LaunchConfiguration('world')
    gui_enabled = LaunchConfiguration('gui')
    pose_x = LaunchConfiguration('pose_x')
    pose_y = LaunchConfiguration('pose_y')
    pose_yaw = LaunchConfiguration('pose_yaw')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # libgazebo_ros_state.so bridges /gazebo/model_states and exposes
    # /set_model_state, which the default gzserver plugin set does not provide.
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={
            'world': world,
            'extra_gazebo_args': LaunchConfiguration('extra_gazebo_args'),
        }.items())

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(gui_enabled))

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(wpr_share, 'launch', 'spawn_wpb_lidar.launch.py')),
        launch_arguments={
            'pose_x': pose_x,
            'pose_y': pose_y,
            'pose_theta': pose_yaw,
        }.items())

    # The course package spawns the furniture in timed batches over 5 s.
    furniture = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(wpr_share, 'launch', 'spawn_objects.launch.py')),
        condition=IfCondition(LaunchConfiguration('furniture')))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(wpr_share, 'worlds', 'robocup_home.world')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('furniture', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('pose_x', default_value='-6.0'),
        DeclareLaunchArgument('pose_y', default_value='-0.5'),
        DeclareLaunchArgument('pose_yaw', default_value='0.0'),
        # `libgazebo_ros_state.so` loads (note `-s`, not `-e`, which selects the
        # physics engine) but publishes no /gazebo/model_states on this gazebo_ros
        # build, so nothing depends on it; pass a server plugin here if needed.
        DeclareLaunchArgument('extra_gazebo_args', default_value=''),
        gzserver,
        gzclient,
        robot,
        furniture,
    ])
