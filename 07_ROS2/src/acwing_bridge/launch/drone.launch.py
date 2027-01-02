"""Bridge, model of the drone and RViz.

ros2 launch acwing_bridge drone.launch.py port:=/dev/ttyACM0 | file:=capture.bin | demo:=true   [rviz:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration as Arg, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution([FindPackageShare("acwing_description"), "urdf", "mech_b1.urdf.xacro"])
    view = PathJoinSubstitution([FindPackageShare("acwing_bridge"), "rviz", "drone.rviz"])
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="", description="USB port of the drone"),
        DeclareLaunchArgument("file", default_value="", description="capture of acwing-tools"),
        DeclareLaunchArgument("demo", default_value="false", description="made-up data"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="acwing_bridge", executable="bridge", output="screen", parameters=[{
            "port": ParameterValue(Arg("port"), value_type=str),
            "file": ParameterValue(Arg("file"), value_type=str),
            "demo": ParameterValue(Arg("demo"), value_type=bool)}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{
            "robot_description": ParameterValue(Command(["xacro ", model]), value_type=str)}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", view], condition=IfCondition(Arg("rviz"))),
    ])
