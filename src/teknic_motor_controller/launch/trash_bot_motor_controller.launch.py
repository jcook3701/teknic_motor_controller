"""Launch the command-logging controller, never the hardware examples."""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description() -> LaunchDescription:
    config = PathJoinSubstitution(
        [FindPackageShare("teknic_motor_controller"), "config", "controller.yaml"]
    )
    return LaunchDescription(
        [
            Node(
                package="teknic_motor_controller",
                executable="trash_bot_motor_controller",
                name="trash_bot_motor_controller",
                parameters=[config],
                output="screen",
            )
        ]
    )
