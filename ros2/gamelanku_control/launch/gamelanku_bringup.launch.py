from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    desc_share = Path(get_package_share_directory("gamelanku_description"))
    urdf_text = (desc_share / "urdf" / "gamelanku.urdf").read_text(encoding="utf-8")

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": urdf_text}],
        ),
        Node(
            package="gamelanku_control",
            executable="gamelanku_hardware_node",
            name="gamelanku_hardware_node",
            output="screen",
        ),
    ])
