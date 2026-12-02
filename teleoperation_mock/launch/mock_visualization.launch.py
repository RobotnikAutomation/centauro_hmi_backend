import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_visualization(context):
    with open(LaunchConfiguration('urdf_file').perform(context), encoding='utf-8') as f:
        robot_description = f.read()
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
            remappings=[('joint_states', LaunchConfiguration('joint_states_topic'))],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', LaunchConfiguration('rviz_config')],
        ),
    ]


def generate_launch_description():
    share = get_package_share_directory('teleoperation_mock')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Arrancar RViz2'),
        DeclareLaunchArgument(
            'joint_states_topic', default_value='/robot/joint_states',
            description='Joint-state topic for the visualization',
        ),
        DeclareLaunchArgument('urdf_file', default_value=os.path.join(share, 'urdf', 'arm.urdf')),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share, 'rviz', 'arm.rviz')),
        OpaqueFunction(function=launch_visualization),
    ])
