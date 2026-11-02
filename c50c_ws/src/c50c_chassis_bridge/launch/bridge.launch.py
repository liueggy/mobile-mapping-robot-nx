from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/c50c_stm32', description='Persistent udev serial alias'),
        Node(package='c50c_chassis_bridge', executable='c50c_bridge',
             name='c50c_cmd_vel_bridge', output='screen',
             parameters=[{'port': LaunchConfiguration('port')}]),
    ])
