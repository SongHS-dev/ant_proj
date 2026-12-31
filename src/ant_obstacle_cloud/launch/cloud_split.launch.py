"""PC 에서 나눔 노드를 로봇 이름을 붙여 켠다. 로봇에서는 depth_to_cloud 를 먼저 켜 둔다.

    ros2 launch ant_obstacle_cloud cloud_split.launch.py namespace:=robot4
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
            executable='cloud_split',
            name='cloud_split',
            namespace=LaunchConfiguration('namespace'),
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],     # TF 도 로봇 이름 아래 것을 쓴다
            output='screen',
        ),
    ])
