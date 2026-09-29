#!/usr/bin/env python3
"""
farm.launch.py : the agricultural demonstration. Crop rows, weeds, spraying.

    ros2 launch hexapod_bringup farm.launch.py

WHAT IS DIFFERENT FROM slam.launch.py
=====================================
The world. hexapod_farm.world is a planted field rather than an empty plot:
two crop rows, four weeds growing between and beside them, a red-flowered
decoy, a fence with posts, a water butt and a crate. Everything else in the
stack is unchanged, which is the point -- the perception and the mission were
not tuned for this world, they were pointed at it.

THE COLOUR ARGUMENT, WHICH IS THE WHOLE PERCEPTION DESIGN
=========================================================
Measured in OpenCV HSV units, the world separates cleanly:

    object        hue    sat    val
    weed           34    228    242      <- the target
    crop canopy    62    194    107
    crop leaf      62    177    133
    trunk          14    153     89
    soil           14    134     97
    fence post     16    142    115
    decoy flower    0    217    204

So the detector window below (hue 24..44, sat >= 120, val >= 150) admits the
weed and nothing else, and it is bounded on BOTH sides by real objects: brown
at 14 below it and green at 62 above it. The value floor is the second,
independent gate -- every plant part in the field is dark (V <= 133) while the
weed flower is bright (V = 242), so even a hue shift under different lighting
does not let the crop through.

That is a deliberately honest model of how commercial spot-sprayers treat
FLOWERING weeds. Leaf-shape or multispectral discrimination is the general
problem and a single RGB camera cannot do it; say so rather than implying the
robot recognises species.

WHAT THE LIDAR SEES, AND WHY THE PLANTS ARE MOSTLY INVISIBLE TO IT
==================================================================
Crop trunks, fence, posts, butt and crate carry collision geometry, so they
appear in the map: the result is a field boundary with two rows of trunks
down the middle, which looks like what it is. Foliage and weeds are visual
only, so the safety stop never fires on the plant the robot is treating, and
the scan is not cluttered by leaves the robot is entitled to brush past.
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
        DeclareLaunchArgument("world_file", default_value="hexapod_farm.world"),
        DeclareLaunchArgument("slam", default_value="true"),
        # Wall-clock delays. Camera and lidar both rendering puts WSL near a
        # quarter of real time; raise these rather than shorten them.
        DeclareLaunchArgument("slam_delay", default_value="22.0"),
        DeclareLaunchArgument("detector_delay", default_value="30.0"),
        DeclareLaunchArgument("mission_delay", default_value="38.0"),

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

        TimerAction(period=8.0, actions=[
            ExecuteProcess(cmd=["gz", "physics", "-g", "0,0,0"], output="screen"),
        ]),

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
                package="hexapod_gait", executable="body_driver",
                name="hexapod_body_driver", output="screen",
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

        TimerAction(period=LaunchConfiguration("slam_delay"), actions=[
            Node(
                package="slam_toolbox", executable="async_slam_toolbox_node",
                name="slam_toolbox", output="screen",
                parameters=[slam_params, {"use_sim_time": True}],
            ),
        ]),

        # ------------------------------------------------------------------
        # Perception, tuned to the field. See the colour table in the header:
        # every number here is a measured property of the world, not a knob
        # twiddled until the demo worked.
        # ------------------------------------------------------------------
        TimerAction(period=LaunchConfiguration("detector_delay"), actions=[
            Node(
                package="hexapod_vision", executable="stem_detector",
                name="stem_detector", output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "h_min": 27, "h_max": 44,    # weed 34; trunk 14, crop 62
                    "s_min": 120,                # rejects washed-out soil
                    "v_min": 150,                # crop <= 133, weed 242
                    "min_area_px": 40.0,
                    "min_aspect": 1.2,           # the weed is tall and thin
                }],
            ),
        ]),

        TimerAction(period=LaunchConfiguration("mission_delay"), actions=[
            Node(
                package="hexapod_vision", executable="stem_mission",
                name="stem_mission", output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "max_linear_speed": 0.08,
                    "max_angular_speed": 0.30,
                    "max_stems": 4,              # four weeds in this field
                    # THE COVERAGE ROUTE.
                    #
                    # A lane straight down the middle of the field, between
                    # the two crop rows at y = +/-0.62, from just ahead of the
                    # spawn point to the far end. The four weeds sit at
                    # x = 1.05, 1.95, 2.85, 3.75 with |y| <= 0.1, so a robot
                    # driving this lane passes every one of them inside the
                    # 0.6 to 3.0 m band the camera can resolve.
                    #
                    # y = 0 rather than an offset lane: it leaves 0.62 m to
                    # the trunks on either side, which is the widest berth
                    # available and keeps the lidar safety stop out of the
                    # picture except for real obstacles.
                    "patrol_waypoints": [
                        0.80, 0.0,
                        1.60, 0.0,
                        2.40, 0.0,
                        3.20, 0.0,
                        4.00, 0.0,
                    ],
                    "waypoint_tol": 0.25,
                    "standoff": 0.30,
                    "spray_time": 3.0,
                    # Crop trunks are 0.45 m off the robot's path and do carry
                    # collision, so the arc is kept narrow enough that walking
                    # BETWEEN two plants does not read as an obstruction.
                    "safety_distance": 0.30,
                    "safety_arc_deg": 25.0,
                    "blocked_timeout": 15.0,
                }],
            ),
        ]),
    ])
