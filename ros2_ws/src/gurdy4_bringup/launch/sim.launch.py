"""Gazebo Harmonic sim for Gurdy 4.0 — SKELETON, NOT RUN (2026-11-27 prep day: no Gazebo / Docker).

One launch per test SESSION; tests reset the world between episodes (gz service /world/<w>/control reset or
set_pose teleports) instead of relaunching (CLAUDE.md efficiency rules). Sensors default off: lidar / cameras only
for the tests that need them. World: lab4 / lab4_fetch from Gurdy 3.0 (copied + regenerated in stage S2, never edited
in gurdy3).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration("world")
    lidar = LaunchConfiguration("lidar")
    cameras = LaunchConfiguration("cameras")
    down_camera = LaunchConfiguration("down_camera")
    rigid_legs = LaunchConfiguration("rigid_legs")
    spawn_z = LaunchConfiguration("spawn_z")
    joint_ctrl = LaunchConfiguration("joint_ctrl")
    gui = LaunchConfiguration("gui")
    claw_coupled = LaunchConfiguration("claw_coupled")
    pad_contacts = LaunchConfiguration("pad_contacts")
    claw_palm_stop = LaunchConfiguration("claw_palm_stop")
    claw_yaml = PathJoinSubstitution([FindPackageShare("gurdy4_bringup"), "config", "claw_controllers.yaml"])
    xacro_file = PathJoinSubstitution([FindPackageShare("gurdy4_description"), "urdf", "gurdy4.urdf.xacro"])
    desc = ParameterValue(Command(["xacro ", xacro_file, " gazebo:=true lidar:=", lidar, " cameras:=", cameras, " down_camera:=", down_camera, " rigid_legs:=", rigid_legs, " joint_ctrl:=", joint_ctrl,
                                          " claw_coupled:=", claw_coupled, " claw_controllers_yaml:=", claw_yaml, " pad_contacts:=", pad_contacts, " claw_palm_stop:=", claw_palm_stop]), value_type=str)
    gz = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]),
        launch_arguments={"gz_args": ["-r ", PythonExpression(["'' if '", gui, "' == 'true' else '-s '"]), world]}.items())  # headless unless gui:=true
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="empty.sdf"),
        DeclareLaunchArgument("lidar", default_value="false"),
        DeclareLaunchArgument("cameras", default_value="false"),
        DeclareLaunchArgument("down_camera", default_value="false"),   # belly camera only (flag belly_camera)
        # "" = normal revolute legs (need leg controllers, stage S4); "land" = legs fixed in the land pose (first flight)
        DeclareLaunchArgument("rigid_legs", default_value=""),
        DeclareLaunchArgument("spawn_z", default_value="0.16"),
        DeclareLaunchArgument("joint_ctrl", default_value="false"),
        DeclareLaunchArgument("claw_coupled", default_value="false"),  # fingers coupled (one servo + rack), gz_ros2_control
        DeclareLaunchArgument("pad_contacts", default_value="false"),
        DeclareLaunchArgument("claw_palm_stop", default_value="false"),  # 36 mm fingers (flag claw_palm_stop)  # finger pad contact sensors (logging only)
        DeclareLaunchArgument("gui", default_value="false"),           # viewing only (scripts/view_first_flight.sh)    # gz joint position controllers (claw test)
        gz,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": desc, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", arguments=["-topic", "robot_description", "-name", "gurdy4", "-z", spawn_z]),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": PathJoinSubstitution([FindPackageShare("gurdy4_bringup"), "config", "bridge.yaml"])}]),
        Node(package="controller_manager", executable="spawner", condition=IfCondition(claw_coupled),
             arguments=["claw_controller", "--controller-manager-timeout", "60"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="bridge_down_camera", condition=IfCondition(down_camera),
             parameters=[{"config_file": PathJoinSubstitution([FindPackageShare("gurdy4_bringup"), "config", "bridge_down_camera.yaml"])}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="bridge_pads", condition=IfCondition(pad_contacts),
             parameters=[{"config_file": PathJoinSubstitution([FindPackageShare("gurdy4_bringup"), "config", "bridge_pads.yaml"])}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="bridge_joints", condition=IfCondition(joint_ctrl),
             parameters=[{"config_file": PathJoinSubstitution([FindPackageShare("gurdy4_bringup"), "config", "bridge_joints.yaml"])}]),
    ])
