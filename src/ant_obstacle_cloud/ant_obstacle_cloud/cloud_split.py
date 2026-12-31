#!/usr/bin/env python3
"""로봇이 보낸 점을 장애물 점과 지우기용 점으로 나누는 노드. PC 에서 실행한다.

    depth_cloud (PointCloud2, 로봇의 depth_to_cloud) --+--> obstacle_cloud        장애물만. 이 자리에 물체가 있다
    tf_static (base_link <- 카메라) -------------------+--> obstacle_clear_cloud  전부. 이 점까지 가는 길은 비어 있다
                                                       +--> oakd/depth_ok         1초 끊기면 False

obstacle_cloud 는 로봇에서 수평 거리 0.8~2.5 m, 바닥에서 높이 0.05~0.60 m 인 점만 담는다.
장애물이 없어도 빈 메시지를 계속 보낸다. 받는 쪽은 메시지가 끊기면 카메라 고장으로 보고 멈추기 때문이다.
obstacle_clear_cloud 는 바닥 점과 먼 점까지 담는다. 코스트맵이 치운 물체를 지울 때만 쓰고, 장애물로 읽으면 안 된다.
좌표(카메라 기준), 촬영 시각, 프레임은 depth_cloud 그대로다.
    ros2 launch ant_obstacle_cloud cloud_split.launch.py namespace:=robot4
"""
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from ant_obstacle_cloud.depth_to_cloud import FAR_M, make_cloud


def split(xyz, rot, trans, range_m, height_m):
    """점을 (장애물 점, 지우기용 점)으로 나눈다. rot, trans 는 카메라 좌표를 base_link 로 옮기는 값."""
    base = xyz @ rot.T + trans
    dist = np.hypot(base[:, 0], base[:, 1])          # 단독주행 obstacle.visible() 과 같은 기준
    near = dist < range_m[0]                         # 너무 가까운 점은 거리가 틀려서 양쪽 다 안 쓴다
    obstacle = ~near & (dist <= range_m[1]) & (base[:, 2] >= height_m[0]) & (base[:, 2] <= height_m[1])
    return xyz[obstacle], xyz[~near]


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], np.float32)


class CloudSplit(Node):
    def __init__(self):
        super().__init__('cloud_split')
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # 장애물로 보는 범위. 단독주행 params.py 의 cloud_range_min, cloud_range_max 와 같아야 한다
        self.range_m = (self.declare_parameter('cloud_range_min', 0.8).value,
                        self.declare_parameter('cloud_range_max', 2.5).value)
        self.height_m = (self.declare_parameter('cloud_height_min', 0.05).value,
                         self.declare_parameter('cloud_height_max', 0.60).value)
        self.timeout = self.declare_parameter('depth_timeout_s', 1.0).value  # 끊김 판단(초)
        if self.range_m[1] > FAR_M - 0.39:           # 로봇이 FAR_M 으로 당긴 먼 점이 장애물로 찍히는 것을 막는다
            raise ValueError(f'cloud_range_max 는 {FAR_M - 0.4:.1f} m 이하여야 함. 더 늘리려면 depth_to_cloud.py 의 FAR_M 도 늘린다')

        self.mount = None                            # (프레임, 회전, 이동): 카메라가 달린 자리
        self.stats = []                              # (장애물 점, 지우기용 점)
        self.last_cloud = None
        self.was_ok = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PointCloud2, 'obstacle_cloud', 1)
        self.clear_pub = self.create_publisher(PointCloud2, 'obstacle_clear_cloud', 1)
        self.ok_pub = self.create_publisher(Bool, 'oakd/depth_ok', 1)
        self.create_subscription(PointCloud2, 'depth_cloud', self.on_cloud, 1)
        self.create_timer(0.5, self.check_timeout)
        self.create_timer(5.0, self.report)

    def find_mount(self, frame):
        """카메라가 로봇 어디에 달렸는지 TF 에서 찾는다. 고정된 값이라 한 번만 찾는다."""
        if self.mount is None or self.mount[0] != frame:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time()).transform
            except TransformException as e:
                self.get_logger().warning(f'TF 를 기다리는 중 ({self.base_frame} <- {frame}): {e}',
                                          throttle_duration_sec=5.0)
                return None
            t = tf.translation
            self.mount = (frame, rotation(tf.rotation), np.array([t.x, t.y, t.z], np.float32))
            self.get_logger().info(f'카메라 위치: 앞 {t.x:.3f}, 왼쪽 {t.y:.3f}, 높이 {t.z:.3f} m')
        return self.mount

    def on_cloud(self, msg):
        self.last_cloud = time.monotonic()
        mount = self.find_mount(msg.header.frame_id)
        if mount is None:
            return                                   # 높이를 모르면 바닥을 장애물로 보낼 수 있어 보내지 않는다
        xyz = np.frombuffer(msg.data, np.float32).reshape(-1, 3)    # depth_to_cloud 의 make_cloud 형식: x, y, z
        obstacle, clear = split(xyz, mount[1], mount[2], self.range_m, self.height_m)
        self.clear_pub.publish(make_cloud(msg.header, clear))
        self.pub.publish(make_cloud(msg.header, obstacle))
        self.stats.append((len(obstacle), len(clear)))

    def report(self):
        if self.stats:
            obstacle, clear = np.array(self.stats).T
            self.get_logger().info(f'{len(obstacle) / 5:.1f} Hz | 장애물 점 {obstacle.mean():.0f}, '
                                   f'지우기용 점 {clear.mean():.0f}')
            self.stats = []

    def check_timeout(self):
        ok = self.last_cloud is not None and time.monotonic() - self.last_cloud < self.timeout
        if ok != self.was_ok:
            if ok:
                self.get_logger().info('점 수신 정상')
            else:
                self.get_logger().warning('점 끊김 (카메라, 로봇 노드, 와이파이 확인)')
            self.was_ok = ok
        self.ok_pub.publish(Bool(data=ok))


def main():
    rclpy.init()
    node = CloudSplit()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
