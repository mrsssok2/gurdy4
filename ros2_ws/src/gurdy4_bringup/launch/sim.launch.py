"""Gazebo Harmonic sim for Gurdy 4.0 — SKELETON, NOT RUN (2026-11-27 prep day: no Gazebo / Docker).

One launch per test SESSION; tests reset the world between episodes (gz service /world/<w>/control reset or
set_pose teleports) instead of relaunching (CLAUDE.md efficiency rules). Sensors default off: lidar / cameras only
for the tests that need them. World: lab4 / lab4_fetch from Gurdy 3.0 (copied + regenerated in stage S2, never edited
in gurdy3).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration("world")
    lidar = LaunchConfiguration("lidar")
    cameras = LaunchConfiguration("cameras")
    xacro_file = PathJoinSubstitution([FindPackageShare("gurdy4_description"), "urdf", "gurdy4.urdf.xacro"])
    desc = ParameterValue(Command(["xacro ", xacro_file, " gazebo:=true lidar:=", lidar, " cameras:=", cameras]), value_type=str)
    gz = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]),
        launch_arguments={"gz_args": ["-r -s ", world]}.items())          # headless server; GUI only when asked
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="empty.sdf"),
        DeclareLaunchArgument("lidar", default_value="false"),
        DeclareLaunchArgument("cameras", default_value="false"),
        gz,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": desc, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", arguments=["-topic", "robot_description", "-name", "gurdy4", "-z", "0.16"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": PathJoinSubstitution([FindPackageShare("gurdy4_bringup"), "config", "bridge.yaml"])}]),
    ])
