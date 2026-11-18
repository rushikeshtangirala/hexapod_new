import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

HOME = os.path.expanduser('~')

def generate_launch_description():
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(HOME, 'slam_params.yaml')}.items())

    return LaunchDescription([
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),

        # D500 LiDAR driver -> /scan in frame lidar_link (same name as the URDF)
        Node(package='ldlidar_stl_ros2', executable='ldlidar_stl_ros2_node', name='LD19',
             output='screen',
             parameters=[{'product_name': 'LDLiDAR_LD19', 'topic_name': 'scan',
                          'frame_id': 'lidar_link', 'port_name': '/home/rushikesh/lidar_tty',
                          'port_baudrate': 230400, 'laser_scan_dir': True,
                          'enable_angle_crop_func': False,
                          'angle_crop_min': 135.0, 'angle_crop_max': 225.0}]),

        # base_link -> lidar_link (desk test: 0 offset; on the robot use the URDF instead)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'base_link', '--child-frame-id', 'lidar_link']),

        # Odometry from the scans: odom -> base_link
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             output='log',
             parameters=[{'laser_scan_topic': '/scan_filtered', 'odom_topic': '/odom_rf2o',
                          'publish_tf': True, 'base_frame_id': 'base_link',
                          'odom_frame_id': 'odom', 'init_pose_from_topic': '',
                          'freq': 10.0}]),

        # Start SLAM and RViz a few seconds later, once scans and TF exist
        TimerAction(period=4.0, actions=[slam]),
        TimerAction(period=5.0, actions=[
            Node(package='rviz2', executable='rviz2',
                 arguments=['-d', os.path.join(HOME, 'slam.rviz')])]),
    ])
