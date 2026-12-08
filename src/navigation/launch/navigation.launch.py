import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg_dir = get_package_share_directory('navigation')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    ekf_config = os.path.join(nav_pkg_dir, 'config', 'ekf.yaml')
    nav2_params = os.path.join(nav_pkg_dir, 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_ekf = LaunchConfiguration('launch_ekf')

    # Nav2 has to run on the same clock as Gazebo (/clock), otherwise every TF
    # lookup against the simulator's stamps fails or extrapolates.  This used to
    # be hard-coded to 'False'.  Pass use_sim_time:=false on the real robot.
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use the simulator /clock (true for Gazebo, false on hardware).')

    launch_ekf_arg = DeclareLaunchArgument(
        'launch_ekf', default_value='false',
        description='snowbot_sim.launch.py already starts ekf_filter_node_odom, so '
                    'this is off by default.  Set true only when this launch file is '
                    'used without it (e.g. on the real robot).')

    # ekf.yaml is keyed on the node name "ekf_filter_node_odom".  The old node here
    # was called "ekf_filter_node", which matches nothing in that file, so it ran
    # with default parameters (no sensors) next to the real EKF from the sim launch.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        output='screen',
        parameters=[ekf_config, {'use_sim_time': use_sim_time}],
        condition=IfCondition(launch_ekf),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
        }.items()
    )

    return LaunchDescription([
        use_sim_time_arg,
        launch_ekf_arg,
        ekf_node,
        nav2_launch,
    ])
