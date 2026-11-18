import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

H = os.path.expanduser('~')

def generate_launch_description():
    lidar_slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(H, 'lidar_slam.launch.py')))

    return LaunchDescription([
        # 1. Wireless LiDAR link
        ExecuteProcess(cmd=['bash', '-c',
            f'rm -f {H}/lidar_tty; socat pty,link={H}/lidar_tty,raw,echo=0 tcp:127.0.0.1:8888'],
            output='screen'),
        ExecuteProcess(cmd=['python3', f'{H}/scan_filter.py'], output='screen'),
        # 2. Camera
        ExecuteProcess(cmd=['python3', f'{H}/esp32_cam_node.py'], output='screen'),
        # 3. LiDAR driver + odometry + SLAM + RViz (after the link is up)
        TimerAction(period=3.0, actions=[lidar_slam]),
        # 4. Obstacle detection + leaf health detection
        TimerAction(period=6.0, actions=[
            ExecuteProcess(cmd=['python3', f'{H}/obstacle_detector.py', '--ros-args', '-p', 'ignore_below:=0.25'], output='screen'),
            ExecuteProcess(cmd=['python3', f'{H}/leaf_health.py'], output='screen'),
        ]),
        # 5. Detection viewer window
        TimerAction(period=8.0, actions=[
            ExecuteProcess(cmd=['python3', f'{H}/view.py'], output='screen'),
        ]),
    ])
