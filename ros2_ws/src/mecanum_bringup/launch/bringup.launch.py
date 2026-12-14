"""Bring up the mecanum robot, in MuJoCo or on the real robot.

    ros2 launch mecanum_bringup bringup.launch.py use_sim:=true
    ros2 launch mecanum_bringup bringup.launch.py use_sim:=false serial_port:=/dev/ttyACM0

use_sim is the only switch (Gate 1, criterion 1). Everything else, URDF,
hardware plugin, controllers and teleop chain, is identical; use_sim only
chooses what plays the MCU:
    true  -> mujoco_mcu_sim (MuJoCo, speaks the Pico's topics)
    false -> micro_ros_agent on serial_port (the Pico 2 W)

Teleop:  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_key
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def controller_params_file():
    """controllers.yaml with the kinematics taken from dimensions.yaml."""
    desc = get_package_share_directory("mecanum_description")
    bringup = get_package_share_directory("mecanum_bringup")
    with open(os.path.join(desc, "config", "dimensions.yaml"), encoding="utf-8") as f:
        dims = yaml.safe_load(f)
    with open(os.path.join(bringup, "config", "controllers.yaml"), encoding="utf-8") as f:
        params = yaml.safe_load(f)
    kin = params["mecanum_drive_controller"]["ros__parameters"]["kinematics"]
    kin["wheels_radius"] = float(dims["wheel"]["radius"])
    kin["sum_of_robot_center_projection_on_X_Y_axis"] = float(
        (dims["wheel"]["separation_x"] + dims["wheel"]["separation_y"]) / 2)
    out = tempfile.NamedTemporaryFile("w", prefix="mecanum_controllers_", suffix=".yaml",
                                      delete=False)
    yaml.safe_dump(params, out)
    out.close()
    return out.name


def launch_setup(context, *args, **kwargs):
    use_sim = LaunchConfiguration("use_sim")
    serial_port = LaunchConfiguration("serial_port")
    headless = LaunchConfiguration("headless")
    rviz = LaunchConfiguration("rviz")

    xacro_file = PathJoinSubstitution(
        [FindPackageShare("mecanum_description"), "urdf", "mecanum.urdf.xacro"])
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " serial_port:=", serial_port]), value_type=str)
    ctrl_params = controller_params_file()
    twist_mux_params = PathJoinSubstitution(
        [FindPackageShare("mecanum_bringup"), "config", "twist_mux.yaml"])

    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),

        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[ctrl_params],
             remappings=[("~/robot_description", "/robot_description")],
             output="screen"),

        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"]),
        Node(package="controller_manager", executable="spawner",
             arguments=["mecanum_drive_controller", "--controller-manager", "/controller_manager"]),

        # Teleop chain: inputs -> twist_mux -> stamper -> controller reference.
        Node(package="twist_mux", executable="twist_mux",
             parameters=[twist_mux_params],
             remappings=[("cmd_vel_out", "cmd_vel_mux")], output="screen"),
        Node(package="mecanum_bringup", executable="cmd_vel_stamper.py",
             remappings=[("cmd_vel_in", "cmd_vel_mux"),
                         ("cmd_vel_out", "/mecanum_drive_controller/reference")]),

        # The MCU: simulator or the real Pico through the micro-ROS agent.
        Node(package="mecanum_bringup", executable="mujoco_mcu_sim.py",
             parameters=[{"headless": ParameterValue(headless, value_type=bool)}],
             condition=IfCondition(use_sim), output="screen"),
        Node(package="micro_ros_agent", executable="micro_ros_agent",
             arguments=["serial", "--dev", serial_port, "-b", "115200"],
             condition=UnlessCondition(use_sim), output="screen"),

        Node(package="rviz2", executable="rviz2", condition=IfCondition(rviz)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim", default_value="true",
                              description="true: MuJoCo, false: real robot"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0",
                              description="Pico 2 W USB serial port (real robot only)"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="Sim without the MuJoCo viewer window"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=launch_setup),
    ])
