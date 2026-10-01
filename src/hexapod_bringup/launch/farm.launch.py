#!/usr/bin/env python3
"""
farm.launch.py : the agricultural demonstration. Crop rows, weeds, spraying.

    ros2 launch hexapod_bringup farm.launch.py                  # red weed
    ros2 launch hexapod_bringup farm.launch.py target:=yellow   # old targets

WHICH PLANT IS THE WEED
=======================
target:=red (the default) treats the RED-flowered plant as the weed and the
yellow-flowered plants as crop to be left alone. target:=yellow is the
earlier behaviour, where the four yellow plants were the weeds and the red
one was the decoy. Only the detector window and the stem count change; the
route, the nozzle and the mission logic are the same for both, except that
for the red weed the robot first turns to face it (camera and lidar on the
plant) before spraying. There are two red weeds: (2.40, -0.02) and
(3.30, 0.05).

LOCALIZATION: WHERE THE ROBOT THINKS IT IS
==========================================
localization:=slam (the default) runs the robot on its OWN estimate:

    map  --slam_toolbox-->  odom  --leg_odometry-->  base_link
         lidar scan matching       joint angles -> planted feet -> motion

leg_odometry measures motion from the joint angles alone (which feet are
planted and how they moved in the body frame); slam_toolbox corrects its
drift by matching lidar scans against the map it is building. The mission,
the weed map and the spray all work in `map`. Gazebo's ground truth is
still published on /odom (p3d) but nothing in the control loop reads it:
it is kept only so tools/slam_eval.py can say how good the estimate was.

localization:=truth is the earlier demo: body_driver publishes world ->
base_link and the mission works in `world`. Use it to separate a SLAM
problem from a perception or mission problem.

Nothing else changes between the two, which is the point of doing it with
frames: the same mission code runs on either, and on the real robot, where
there is no ground truth at all.

    ros2 launch hexapod_bringup farm.launch.py rviz:=true
    python3 tools/slam_eval.py                 # second terminal, Ctrl-C = report
    ros2 service call /weeds/save std_srvs/srv/Trigger   # weed map to YAML
    ros2 run nav2_map_server map_saver_cli -f ~/farm_map # occupancy map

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
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# ---------------------------------------------------------------------------
# PARAMETERS LIVE IN config/farm/*.yaml, NOT HERE.
#
# This file decides WHICH nodes run and how they are wired (frames, TF
# ownership, timing). Every tuned number is in a YAML file next to the reason
# for its value:
#
#   detector_red.yaml      detector_yellow.yaml     colour window, ranging
#   mission.yaml           route, reach, standoff, safety, logging
#   mission_red.yaml       mission_yellow.yaml      per-target overrides
#   localization.yaml      body_driver, leg_odometry
#   weed_mapper.yaml       fusion and output file
#
# Edit the YAML in src/, then hexsync and rebuild hexapod_bringup (the files
# are installed to share/). tools/check_params.py verifies every value's type
# against what the node declares, because ROS 2 rejects a float written as
# an int and the node then dies at startup with a message that is easy to
# miss in a busy launch log.
# ---------------------------------------------------------------------------
PRESETS = {
    # target: (detector file, mission override file)
    "red":    ("detector_red.yaml", "mission_red.yaml"),
    "yellow": ("detector_yellow.yaml", "mission_yellow.yaml"),
}


def cfg(name: str):
    """Installed path of config/farm/<name>."""
    return PathJoinSubstitution(
        [FindPackageShare("hexapod_bringup"), "config", "farm", name])


def _perception(context, *_, **__):
    target = LaunchConfiguration("target").perform(context).strip().lower()
    if target not in PRESETS:
        raise RuntimeError(
            f"target:={target} is not one of {sorted(PRESETS)}")
    det_file, mission_file = PRESETS[target]
    frame = "map" if _mode(context) == "slam" else "world"
    return [
        TimerAction(period=LaunchConfiguration("detector_delay"), actions=[
            Node(
                package="hexapod_vision", executable="stem_detector",
                name="stem_detector", output="screen",
                parameters=[cfg(det_file), {"use_sim_time": True}],
            ),
        ]),
        TimerAction(period=LaunchConfiguration("mission_delay"), actions=[
            Node(
                package="hexapod_vision", executable="stem_mission",
                name="stem_mission", output="screen",
                parameters=[cfg("mission.yaml"), cfg(mission_file), {
                    "use_sim_time": True,
                    "world_frame": frame,
                    "run_label": target,     # names the log directory
                }],
            ),
        ]),
        # The weed map: every detection carried into `frame` through TF and
        # fused per plant, with treated/untreated from the mission's sprays.
        TimerAction(period=LaunchConfiguration("detector_delay"), actions=[
            Node(
                package="hexapod_vision", executable="weed_mapper",
                name="weed_mapper", output="screen",
                parameters=[cfg("weed_mapper.yaml"),
                            {"use_sim_time": True, "map_frame": frame}],
            ),
        ]),
    ]


def _mode(context) -> str:
    loc = LaunchConfiguration("localization").perform(context).strip().lower()
    slam = LaunchConfiguration("slam").perform(context).strip().lower()
    if slam in ("false", "0", "no"):
        return "truth"            # no SLAM running, so nothing else to use
    if loc not in ("slam", "truth"):
        raise RuntimeError(f"localization:={loc} must be slam or truth")
    return loc


def _localization(context, *_, **__):
    mode = _mode(context)
    slam_on = LaunchConfiguration("slam").perform(context).strip().lower() \
        not in ("false", "0", "no")
    bringup = FindPackageShare("hexapod_bringup")
    slam_params = PathJoinSubstitution([bringup, "config", "slam.yaml"])
    actions = [
        TimerAction(period=19.0, actions=[
            Node(
                package="hexapod_gait", executable="body_driver",
                name="hexapod_body_driver", output="screen",
                parameters=[cfg("localization.yaml"), {
                    "use_sim_time": True,
                    # Under SLAM, body_driver only moves the Gazebo model;
                    # base_link's parent comes from leg odometry instead.
                    "publish_tf": mode == "truth",
                }],
            ),
        ]),
    ]
    if mode == "slam":
        # Started with body_driver, after the gait's startup ramp has put
        # the feet down, so the stance change is not read as motion.
        actions.append(TimerAction(period=19.0, actions=[
            Node(
                package="hexapod_gait", executable="leg_odometry",
                name="leg_odometry", output="screen",
                parameters=[cfg("localization.yaml"), {
                    "use_sim_time": True,
                    "publish_tf": True,
                }],
            ),
        ]))
    if mode == "slam":
        # map -> world, identity. The SLAM map starts where the robot starts,
        # and the robot spawns at the Gazebo origin, so the two coincide.
        # This edge exists for DISPLAY and EVALUATION only: it lets RViz draw
        # the ground-truth /odom (frame "world") over the map. Nothing in the
        # control loop looks up `world` in this mode.
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="map_to_world", output="log",
            arguments=["--frame-id", "map", "--child-frame-id", "world"],
            parameters=[{"use_sim_time": True}],
        ))
    if slam_on:
        actions.append(TimerAction(
            period=LaunchConfiguration("slam_delay"), actions=[
                Node(
                    package="slam_toolbox",
                    executable="async_slam_toolbox_node",
                    name="slam_toolbox", output="screen",
                    # slam.yaml says odom_frame: world, for slam.launch.py,
                    # which still uses body_driver as its odometry. Here the
                    # odometry is measured, so the slot is `odom`.
                    parameters=[slam_params, {
                        "use_sim_time": True,
                        "odom_frame": "odom" if mode == "slam" else "world",
                    }],
                ),
            ]))
    return actions


def generate_launch_description() -> LaunchDescription:
    bringup = FindPackageShare("hexapod_bringup")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("target", default_value="red",
                              description="weed colour: red or yellow"),
        DeclareLaunchArgument("world_file", default_value="hexapod_farm.world"),
        DeclareLaunchArgument("slam", default_value="true"),
        DeclareLaunchArgument(
            "localization", default_value="slam",
            description="slam: map->odom->base_link from slam_toolbox and "
                        "leg odometry. truth: body_driver world->base_link"),
        DeclareLaunchArgument("rviz", default_value="false",
                              description="open RViz with the farm view"),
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

        # body_driver, leg odometry and SLAM, chosen by localization:=.
        OpaqueFunction(function=_localization),

        # Perception and mission, chosen by target:=. See PRESETS above.
        OpaqueFunction(function=_perception),

        Node(
            package="rviz2", executable="rviz2", name="rviz2", output="log",
            arguments=["-d", PathJoinSubstitution([
                FindPackageShare("hexapod_description"), "rviz", "farm.rviz"])],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
