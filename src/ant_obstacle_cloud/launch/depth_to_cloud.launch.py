"""뎁스 -> 장애물 점 노드를 로봇 이름을 붙여 켠다.

    ros2 launch ant_obstacle_cloud depth_to_cloud.launch.py namespace:=robot4
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot4', description='robot4 또는 robot5'),
        Node(
            package='ant_obstacle_cloud',
            executable='depth_to_cloud',
            name='depth_to_cloud',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
        ),
    ])
