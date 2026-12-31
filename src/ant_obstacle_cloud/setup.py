from glob import glob

from setuptools import setup

package_name = 'ant_obstacle_cloud'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SongHS-dev',
    maintainer_email='todo@example.com',
    description='뎁스 영상을 점으로 바꾸는 노드(로봇)와 장애물 점으로 나누는 노드(PC)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'depth_to_cloud = ant_obstacle_cloud.depth_to_cloud:main',
            'cloud_split = ant_obstacle_cloud.cloud_split:main',
        ],
    },
)
