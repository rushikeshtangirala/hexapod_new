#!/usr/bin/env python3
"""
hardware.launch.py : the same robot, without a simulator.

    ros2 launch hexapod_bringup hardware.launch.py
    ros2 launch hexapod_bringup hardware.launch.py hardware_plugin:=hexapod_hardware/HexapodServoBus

WHAT THIS DEMONSTRATES
======================
Phase 9's claim is that moving to hardware is a configuration change, not a
rewrite. This file is the evidence. Compare it with hexapod_sim.launch.py:

    the URDF                 identical, expanded with sim:=false use_hardware:=true
    the controllers          identical types, identical joint list
    the gait and IK          untouched, they publish to the same controller
    what actually differs    which ros2_control hardware component is loaded,
                             and who owns the controller manager

In simulation the controller manager lives INSIDE Gazebo, because the control
loop has to run in lockstep with the physics step. On hardware there is no
physics step, so the controller manager is an ordinary process and this file
starts it.

WHAT IT DOES NOT DO YET, STATED PLAINLY
=======================================
hardware_plugin defaults to mock_components/GenericSystem. That component
ships with ros2_control and echoes every command straight back as state. It
drives no servos. What it does prove, today, on a laptop with no robot
attached, is that the switch is real: the model expands without the Gazebo
plugin, a standalone controller manager loads it, the controllers reach
active, and the gait drives /joint_states through the same path a real bus
would use.

The remaining work is one C++ class implementing hardware_interface::SystemInterface
whose read() and write() talk to tools/arduino/hexapod_servo_driver.ino over
the serial port declared below. Nothing in this launch file, the URDF, the
controllers or the gait changes when it lands: only hardware_plugin.

Do not run this at the same time as a simulation. Two controller managers
publishing /joint_states for the same robot is a confusing afternoon.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    description = FindPackageShare("hexapod_description")
    control = FindPackageShare("hexapod_control")

    use_hardware = LaunchConfiguration("use_hardware")
    hardware_plugin = LaunchConfiguration("hardware_plugin")
    servo_port = LaunchConfiguration("servo_port")
    servo_baud = LaunchConfiguration("servo_baud")

    # sim:=false drops hexapod.gazebo.xacro; use_hardware:=true selects the
    # servo bus component instead of GazeboSystem. control_mode:=position
    # because servos take an angle.
    robot_description = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([description, "urdf", "hexapod.urdf.xacro"]),
        " sim:=false",
        " use_hardware:=", use_hardware,
        " hardware_plugin:=", hardware_plugin,
        " servo_port:=", servo_port,
        " servo_baud:=", servo_baud,
        " control_mode:=position",
    ])

    controllers = PathJoinSubstitution([control, "config", "controllers_hw.yaml"])

    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster",
                          "--controller-manager", "/controller_manager"],
               output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("use_hardware", default_value="true"),
        DeclareLaunchArgument(
            "hardware_plugin", default_value="mock_components/GenericSystem",
            description="ros2_control system component. Replace with "
                        "hexapod_hardware/HexapodServoBus once it exists."),
        DeclareLaunchArgument("servo_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("servo_baud", default_value="115200"),

        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description,
                         "use_sim_time": False}],
        ),

        # The controller manager as an ordinary process. In simulation this
        # same role is played by libgazebo_ros2_control.so inside Gazebo.
        Node(
            package="controller_manager", executable="ros2_control_node",
            output="screen",
            parameters=[{"robot_description": robot_description,
                         "use_sim_time": False},
                        controllers],
        ),

        jsb,

        # Ordered, not raced. The position controller claims the same joints
        # the broadcaster reads; starting them together intermittently fails
        # with a resource conflict that looks like a configuration error.
        RegisterEventHandler(OnProcessExit(
            target_action=jsb,
            on_exit=[Node(package="controller_manager", executable="spawner",
                          arguments=["leg_position_controller",
                                     "--controller-manager", "/controller_manager"],
                          output="screen")],
        )),
    ])
