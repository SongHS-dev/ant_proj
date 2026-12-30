#!/usr/bin/env python3
"""뎁스 영상을 줄여서 PointCloud2 로 바꾸는 노드.

    oakd/stereo/image_raw   (Image 16UC1, mm) --+
    oakd/stereo/camera_info (fx, fy, cx, cy) ---+--> obstacle_cloud (PointCloud2, m)
                                                +--> oakd/depth_ok (Bool, 1초 끊기면 False)

카메라 좌우 10 fps -> 깊이 10 Hz -> 2장 중 1장만 써서 5 Hz 로 보낸다.
704x704 가 오면 4칸에 1점씩 써서 176x176 (최대 30,976점) 으로 줄인다. 640x640 이면 160x160 이다.
3 cm 정육면체 칸마다 점 1개만 남기고, 점이 4개보다 적은 칸은 헛점으로 보고 버린다 (cloud_voxel_m, cloud_min_points). 5초마다 점 수와 처리 시간을 출력한다.
2 m 보다 먼 곳은 버리지 않고 앞거리 2 m 자리의 점으로 보낸다. 장애물이 아니라 "2 m 까지 비었음" 표시이고,
코스트맵이 치운 물체를 지울 때 쓴다. 그래서 장애물로 볼 거리(obstacle_max_range)는 2 m 보다 짧아야 한다.
토픽이 상대 이름이라 로봇 이름은 실행할 때 붙인다. 로봇(라즈베리 파이)에서 실행한다.
    python3 depth_to_cloud.py --ros-args -r __ns:=/robot4
"""
from array import array
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool


def depth_to_xyz(depth_mm, fx, fy, cx, cy, stride, min_m, max_m):
    """뎁스 배열(mm) -> N x 3 점(m). x 오른쪽, y 아래, z 앞 (카메라 optical 좌표)."""
    start = stride // 2
    z = depth_mm[start::stride, start::stride].astype(np.float32) / 1000.0
    v, u = np.indices(z.shape) * stride + start      # 줄이기 전 원래 픽셀 위치
    ok = z >= min_m                                  # 0 은 측정 실패라 여기서 빠진다
    z, u, v = z[ok], u[ok], v[ok]
    z = np.minimum(z, max_m)                         # 먼 점은 같은 방향의 앞거리 max_m 자리로
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    return np.column_stack((x, y, z)).astype(np.float32)


def thin(xyz, size, min_points):
    """한 변이 size(m)인 정육면체 칸마다 점 1개만 남긴다. 점이 min_points 보다 적은 칸은 헛점으로 보고 버린다."""
    if size <= 0 or not len(xyz):
        return xyz
    c = np.floor(xyz / size).astype(np.int64)
    c -= c.min(axis=0)
    n = c.max(axis=0) + 1
    _, first, num = np.unique((c[:, 0] * n[1] + c[:, 1]) * n[2] + c[:, 2],
                              return_index=True, return_counts=True)
    return xyz[first[num >= min_points]]


def make_cloud(header, xyz):
    msg = PointCloud2(header=header, height=1, width=len(xyz))
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
    msg.point_step = 12                              # float32 x 3
    msg.row_step = 12 * len(xyz)
    msg.is_dense = True
    msg.data = array('B', xyz.tobytes())
    return msg


class DepthToCloud(Node):
    def __init__(self):
        super().__init__('depth_to_cloud')
        self.depth_topic = self.declare_parameter('depth_topic', 'oakd/stereo/image_raw').value
        self.info_topic = self.declare_parameter('info_topic', 'oakd/stereo/camera_info').value
        self.out_width = self.declare_parameter('out_width', 160).value    # 가로 점 수 목표
        self.every_n = self.declare_parameter('every_n', 2).value          # 10 Hz -> 5 Hz
        self.min_m = self.declare_parameter('cloud_range_min', 0.3).value
        self.max_m = self.declare_parameter('cloud_range_max', 2.0).value
        self.timeout = self.declare_parameter('depth_timeout_s', 1.0).value        # 끊김 판단(초)
        # camera_info 초점거리 보정 배율. 704x704 에서 상자(폭 25.4 cm)를 1.0, 1.4 m 에 놓고 잰 값
        # 카메라 설정을 바꾸면 상자로 다시 잰다. 1.0 이면 보정하지 않는다
        self.focal_scale = self.declare_parameter('focal_scale', 1.85).value

        self.voxel = self.declare_parameter('cloud_voxel_m', 0.03).value     # 솎는 칸 크기(m). 0.06 이면 치운 물체가 안 지워진다
        self.min_points = self.declare_parameter('cloud_min_points', 4).value  # 한 칸에 이보다 적으면 허공의 헛점으로 보고 버린다

        self.info = None
        self.stats = []                              # (처리 ms, 솎기 전 점, 솎은 뒤 점)
        self.count = 0
        self.last_depth = None
        self.was_ok = None

        self.pub = self.create_publisher(PointCloud2, 'obstacle_cloud', 1)
        self.ok_pub = self.create_publisher(Bool, 'oakd/depth_ok', 1)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)
        self.create_timer(0.5, self.check_timeout)
        self.create_timer(5.0, self.report)

    def warn(self, text):
        self.get_logger().warning(text, throttle_duration_sec=5.0)

    def on_info(self, msg):
        self.info = msg

    def on_depth(self, msg):
        self.last_depth = time.monotonic()
        self.count += 1
        if self.count % self.every_n:
            return
        if self.info is None:
            self.warn(f'camera_info 를 기다리는 중: {self.info_topic}')
            return
        if msg.encoding not in ('16UC1', 'mono16'):
            self.warn(f'뎁스 형식이 16UC1 이 아님: {msg.encoding}')
            return
        if (self.info.width, self.info.height) != (msg.width, msg.height):
            self.warn(f'크기가 다름: 뎁스 {msg.width}x{msg.height}, '
                      f'camera_info {self.info.width}x{self.info.height}')
            return

        t0 = time.perf_counter()
        dtype = '>u2' if msg.is_bigendian else '<u2'
        depth = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // 2)[:, :msg.width]
        k = self.info.k                              # [fx 0 cx, 0 fy cy, 0 0 1]
        stride = max(1, msg.width // self.out_width) # 640, 704 이면 4
        xyz = depth_to_xyz(depth, k[0] * self.focal_scale, k[4] * self.focal_scale,
                           k[2], k[5], stride, self.min_m, self.max_m)
        before = len(xyz)
        xyz = thin(xyz, self.voxel, self.min_points)
        # 촬영 시각과 프레임을 그대로 넘겨야 코스트맵이 올바른 위치로 옮긴다
        self.pub.publish(make_cloud(msg.header, xyz))
        self.stats.append((1000 * (time.perf_counter() - t0), before, len(xyz)))

    def report(self):
        if self.stats:
            ms, before, after = np.array(self.stats).T
            self.get_logger().info(f'{len(ms) / 5:.1f} Hz | 점 {before.mean():.0f} -> {after.mean():.0f} | '
                                   f'처리 평균 {ms.mean():.1f} ms, 최대 {ms.max():.1f} ms')
            self.stats = []

    def check_timeout(self):
        ok = self.last_depth is not None and time.monotonic() - self.last_depth < self.timeout
        if ok != self.was_ok:
            if ok:
                self.get_logger().info('뎁스 수신 정상')
            else:
                self.get_logger().warning('뎁스 끊김')
            self.was_ok = ok
        self.ok_pub.publish(Bool(data=ok))


def main():
    rclpy.init()
    node = DepthToCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
