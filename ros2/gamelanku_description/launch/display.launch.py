"""Display the estimated dual-arm model. No hardware interface is launched."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share=Path(get_package_share_directory('gamelanku_description'))
    description=(share/'urdf/gamelanku.urdf').read_text(encoding='utf-8')
    gui=LaunchConfiguration('gui'); rviz=LaunchConfiguration('rviz')
    # Substitution list constructs photo_pose.yaml or ready_pose.yaml.
    preset=PathJoinSubstitution([str(share/'config'),[LaunchConfiguration('pose'),TextSubstitution(text='_pose.yaml')]])
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('rviz',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('pose',default_value='photo',choices=['photo','ready']),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description':description}],output='screen'),
        Node(package='joint_state_publisher_gui',executable='joint_state_publisher_gui',
             parameters=[preset],condition=IfCondition(gui)),
        Node(package='joint_state_publisher',executable='joint_state_publisher',
             parameters=[preset],condition=UnlessCondition(gui)),
        Node(package='rviz2',executable='rviz2',condition=IfCondition(rviz),
             arguments=['-d',str(share/'rviz/gamelanku.rviz')],output='screen'),
    ])
