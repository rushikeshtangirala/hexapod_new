#!/usr/bin/env python3
"""
mission.launch.py : the whole autonomous demonstration, one command.

    ros2 launch hexapod_bringup mission.launch.py

WHAT IT STARTS, AND WHY IN THIS ORDER
=====================================
    demo.launch.py            Gazebo, controllers, gait, body driver
    +25 s  stem_detector      needs /camera/camera_info to exist first
    +32 s  stem_mission       needs TF world -> base_link, which body_driver
                              only publishes once it is connected to Gazebo

The delays are wall-clock and deliberately generous. demo.launch.py already
waits 12 s for the controllers and 17 s for the body driver, and on WSL with
the camera rendering the real time factor is roughly 0.3, so a node started
too early fails in a way that looks like a logic bug: the detector sits on
"waiting for camera_info" and the mission on "waiting for TF".

If your machine is slower than mine, raise detector_delay and mission_delay
rather than restarting by hand:

    ros2 launch hexapod_bringup mission.launch.py \\
        detector_delay:=40.0 mission_delay:=50.0

WHAT IT DOES NOT DO
===================
No teleop. The mission publishes /cmd_vel itself, and two publishers on one
topic is the failure that looks like "the robot ignores my keyboard".
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    bringup = FindPackageShare("hexapod_bringup")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("detector_delay", default_value="25.0"),
        DeclareLaunchArgument("mission_delay", default_value="32.0"),

        # Stop distance from base_link to the stem. The nozzle sits on the
        # front of the body, so this is a body-centre figure, not a nozzle
        # one: 0.30 m here is about 0.14 m from the front face.
        DeclareLaunchArgument("standoff", default_value="0.30"),
        DeclareLaunchArgument("spray_time", default_value="3.0"),
        DeclareLaunchArgument("max_stems", default_value="3"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([bringup, "launch", "demo.launch.py"])
            ]),
            launch_arguments={"gui": LaunchConfiguration("gui")}.items(),
        ),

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
                    "standoff": ParameterValue(LaunchConfiguration("standoff"), value_type=float),
                    "spray_time": ParameterValue(LaunchConfiguration("spray_time"), value_type=float),
                    "max_stems": ParameterValue(LaunchConfiguration("max_stems"), value_type=int),
                    # Matches demo.launch.py. The gait clamps to these anyway;
                    # setting them here keeps the mission from commanding a
                    # speed the legs will not deliver, which would make the
                    # body driver and the legs disagree.
                    "max_linear_speed": 0.08,
                    "max_angular_speed": 0.30,
                }],
            ),
        ]),
    ])
