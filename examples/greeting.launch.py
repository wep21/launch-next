"""A declarative launch accepted by both ROS launch and launch-next."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    label = LaunchConfiguration("label")
    return LaunchDescription([
        DeclareLaunchArgument("label", default_value="world"),
        ExecuteProcess(cmd=["printf", "Hello, %s!\\n", label], output="screen"),
    ])
