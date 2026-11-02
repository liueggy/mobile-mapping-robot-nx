"""Diff_Car topology node only; UART bridge is managed independently."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("topology_file", default_value=""),
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution(
            [FindPackageShare("unitree_topo_nav"), "config", "topo_nav_diff_car.yaml"])),
        Node(package="unitree_topo_nav", executable="topo_nav_node",
             name="topo_nav_node", output="screen",
             parameters=[LaunchConfiguration("params_file"), {
                 "use_sim_time": LaunchConfiguration("use_sim_time"),
                 "topology_file": LaunchConfiguration("topology_file")}]),
    ])
