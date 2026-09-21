#!/usr/bin/env python3
"""
slam.launch.py : checkpoint 7. The robot maps the field while it works.

    ros2 launch hexapod_bringup slam.launch.py

WHAT THIS ADDS OVER mission.launch.py
=====================================
    world       hexapod_field.world : a 7 x 6 m plot with walls, two crates
                and a pillar. hexapod.world has visual-only stems and nothing
                else, so a lidar there returns 12 m on every beam and SLAM
                has nothing to match.
    lidar       enabled (off by default because rendering costs sim speed)
    slam_toolbox  async mapping, building /map from /scan while the mission
                walks the robot around.

THE FRAME QUESTION, WHICH IS THE WHOLE TRICK
============================================
slam_toolbox needs a continuous odom -> base transform to predict where the
next scan was taken from, and it publishes map -> odom to correct it.

This stack has no wheel odometry. What it has is body_driver, which publishes
world -> base_link at 100 Hz: the body pose integrated from the gait's own
non-slip geometry. That is exactly an odometry source, so `world` is handed
to slam_toolbox AS the odom frame, and the resulting tree is

    map  ->  world  ->  base_link  ->  lidar_link
    (slam)   (body_driver)          (robot_state_publisher)

No extra publisher, no fake odom node. On real hardware this same slot gets
leg odometry plus IMU, and nothing above it changes.

HONEST LIMITS, SAY THESE BEFORE YOU ARE ASKED
=============================================
  * The pose fed to SLAM comes from the gait's assumed displacement, not from
    measured motion, so the map is as good as the non-slip assumption. That
    assumption is asserted at every gait phase by verify_gait.py, which is
    why it is defensible, but it is an assumption.
  * A hexapod's body pitches and rolls as it walks. The lidar plane tilts
    with it, so scans are not all taken in one plane. At 0.08 m/s the effect
    is small; at speed it smears the map.

SAVING THE MAP once the run looks right:
    ros2 run nav2_map_server map_saver_cli -f ~/hexapod_field_map
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    bringup = FindPackageShare("hexapod_bringup")
    slam_params = PathJoinSubstitution([bringup, "config", "slam.yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world_file", default_value="hexapod_field.world"),
        # Every delay is wall-clock. With the camera AND the lidar rendering,
        # WSL runs at roughly a quarter of real time, so these are longer than
        # mission.launch.py's. Raise them, do not shorten them.
        DeclareLaunchArgument("slam_delay", default_value="22.0"),
        DeclareLaunchArgument("detector_delay", default_value="30.0"),
        DeclareLaunchArgument("mission_delay", default_value="38.0"),
        # ------------------------------------------------------------------
        # 1. Simulation, in the field world, with both sensors on.
        # ------------------------------------------------------------------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([bringup, "launch", "hexapod_sim.launch.py"])
            ]),
            launch_arguments={
                "control_mode": "position",
                "sim_profile": "demo",
                "fix_base": "false",
                "world_file": LaunchConfiguration("world_file"),
                "enable_camera": "true",
                "enable_lidar": "true",
                "gui": LaunchConfiguration("gui"),
                "rviz": "false",
            }.items(),
        ),

        # Demo mode removes collisions and needs world gravity off with them.
        TimerAction(period=8.0, actions=[
            ExecuteProcess(cmd=["gz", "physics", "-g", "0,0,0"], output="screen"),
        ]),

        # ------------------------------------------------------------------
        # 2. Gait, then body driver. Same numbers as demo.launch.py.
        # ------------------------------------------------------------------
        TimerAction(period=14.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([bringup, "launch", "walk.launch.py"])
                ]),
                launch_arguments={
                    "control_mode": "position",
                    "cycle_time": "2.0",
                    "step_height": "0.045",
                    "max_stride": "0.20",
                    "max_linear_speed": "0.08",
                    "max_angular_speed": "0.30",
                    "startup_ramp": "3.0",
                }.items(),
            ),
        ]),

        TimerAction(period=19.0, actions=[
            Node(
                package="hexapod_gait",
                executable="body_driver",
                name="hexapod_body_driver",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "model_name": "hexapod",
                    "rate": 100.0,
                    "ride_height": 0.132,
                    "max_linear_speed": 0.08,
                    "max_angular_speed": 0.30,
                }],
            ),
        ]),

        # ------------------------------------------------------------------
        # 3. SLAM. Started before the robot moves, so the first scan is taken
        #    from a known, stationary pose: that scan becomes the map origin
        #    and everything after it is measured against a clean reference.
        # ------------------------------------------------------------------
        TimerAction(period=LaunchConfiguration("slam_delay"), actions=[
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[slam_params, {"use_sim_time": True}],
            ),
        ]),

        # ------------------------------------------------------------------
        # 4. Perception and the mission.
        # ------------------------------------------------------------------
        TimerAction(period=LaunchConfiguration("detector_delay"), actions=[
            Node(
                package="hexapod_vision",
                executable="stem_detector",
                name="stem_detector",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
        ]),

        TimerAction(period=LaunchConfiguration("mission_delay"), actions=[
            Node(
                package="hexapod_vision",
                executable="stem_mission",
                name="stem_mission",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "max_linear_speed": 0.08,
                    "max_angular_speed": 0.30,
                }],
            ),
        ]),
    ])
