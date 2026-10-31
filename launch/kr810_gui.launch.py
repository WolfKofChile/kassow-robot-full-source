from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="kr810_gui",
            executable="kr810_gui",
            name="kr810_gui",
            output="screen",
        )
    ])
