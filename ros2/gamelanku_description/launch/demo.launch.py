"""Play both arms in RViz using the same clip as the Fusion animation."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    share=Path(get_package_share_directory('gamelanku_description'))
    description=(share/'urdf/gamelanku.urdf').read_text(encoding='utf-8')
    return LaunchDescription([
        DeclareLaunchArgument('speed',default_value='1.0'),
        DeclareLaunchArgument('loop',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('rviz',default_value='true',choices=['true','false']),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description':ParameterValue(description,value_type=str)}],output='screen'),
        Node(package='gamelanku_description',executable='gamelanku_motion.py',output='screen',
             parameters=[{'speed':ParameterValue(LaunchConfiguration('speed'),value_type=float),
                          'loop':ParameterValue(LaunchConfiguration('loop'),value_type=bool)}]),
        Node(package='rviz2',executable='rviz2',condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d',str(share/'rviz/gamelanku.rviz')],output='screen'),
    ])
