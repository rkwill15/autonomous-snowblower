import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg = get_package_share_directory('navigation')
    hw_pkg = get_package_share_directory('hardware')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')
    slam_pkg = get_package_share_directory('slam_toolbox')

    world_file = os.path.join(nav_pkg, 'worlds', 'sidewalk.sdf')
    ekf_file = os.path.join(nav_pkg, 'config', 'ekf.yaml')
    slam_file = os.path.join(nav_pkg, 'config', 'slam_toolbox.yaml')
    xacro_file = os.path.join(hw_pkg, 'urdf', 'snowbot.urdf.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    spawn_snowbot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'snowbot',
            '-topic', 'robot_description',
            '-x', '-1.2',
            '-y', '0.82',
            '-z', '0.15'
        ],
        output='screen'
    )

    sonic_names = [
        'fl_outer', 'fl_inner', 'fr_inner', 'fr_outer',
        'sl_front', 'sl_rear', 'sr_front', 'sr_rear'
    ]
    sonic_bridges = [
        f'/ultrasonic/{name}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        for name in sonic_names
    ]

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/depth_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/thermal/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            *sonic_bridges
        ],
        output='screen'
    )

    ekf_odom = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        parameters=[ekf_file],
        remappings=[('odometry/filtered', '/odometry/local')],
        output='screen'
    )

    # Official slam_toolbox launch automatically configures & activates the lifecycle node
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'True',
            'slam_params_file': slam_file
        }.items()
    )

    curb_detector = Node(
        package='perception',
        executable='pointcloud_filter_node',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        gz_sim,
        rsp_node,
        spawn_snowbot,
        bridge,
        ekf_odom,
        slam_launch,
        curb_detector
    ])
