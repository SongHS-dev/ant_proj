#!/usr/bin/env python3
"""뎁스 영상을 점으로 바꾸고 솎아서 보내는 노드. 로봇(라즈베리 파이)에서 실행한다.

    oakd/stereo/image_raw   (Image 16UC1, mm, 704x704, 10 Hz) --+--> depth_cloud (PointCloud2, 5 Hz)
    oakd/stereo/camera_info (fx, fy, cx, cy) -------------------+

depth_cloud 에는 바닥과 먼 점도 들어 있다. 장애물로 바로 쓰지 말고 PC 의 cloud_split 이 나눈 토픽을 쓴다.
와이파이에는 이 토픽이 한 번만 실리게, PC 에서는 cloud_split 만 이 토픽을 받는다.
점의 좌표는 카메라 기준(x 오른쪽, y 아래, z 앞)이고, 촬영 시각과 프레임은 영상 그대로다.
3 cm 정육면체 칸마다 점 1개만 남기고, 점이 4개보다 적은 칸은 헛점으로 보고 버린다.
이 파일 하나만 로봇에 복사해서 실행할 수 있다.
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

FAR_M = 2.9             # 이보다 먼 점은 같은 방향의 이 거리로 당긴다. cloud_split 의 cloud_range_max 보다 0.4 m 이상 멀어야 한다


def depth_to_xyz(depth_mm, fx, fy, cx, cy, stride, far_m, depth_offset=0.0):
    """뎁스 배열(mm) -> N x 3 점(m). x 오른쪽, y 아래, z 앞 (카메라 optical 좌표)."""
    start = stride // 2
    z = depth_mm[start::stride, start::stride].astype(np.float32) / 1000.0
    v, u = np.indices(z.shape) * stride + start      # 줄이기 전 원래 픽셀 위치
    ok = z > 0                                       # 0 은 측정 실패
    z, u, v = z[ok], u[ok], v[ok]
    z = z / (1.0 + depth_offset * z)                 # 거리 보정. 1/실제거리 = 1/잰거리 + depth_offset
    z = np.minimum(z, far_m)                         # 먼 점은 같은 방향의 앞거리 far_m 자리로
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
        self.out_width = self.declare_parameter('out_width', 160).value    # 가로 점 수 목표. 704, 640 이면 4칸마다 1칸
        self.every_n = self.declare_parameter('every_n', 2).value          # 10 Hz -> 5 Hz
        # camera_info 초점거리 보정 배율. 704x704 에서 상자(폭 25.4 cm)를 1.0, 1.4 m 에 놓고 잰 값
        # 카메라 설정을 바꾸면 상자로 다시 잰다. 1.0 이면 보정하지 않는다
        self.focal_scale = self.declare_parameter('focal_scale', 1.85).value
        # 거리 보정(1/m). 카메라가 실제보다 멀게 재서 넣었다. robot5 에서 잰 값. 0.0 이면 보정하지 않는다
        self.depth_offset = self.declare_parameter('depth_offset', 0.033).value
        self.voxel = self.declare_parameter('cloud_voxel_m', 0.03).value     # 솎는 칸 크기(m). 0.06 이면 치운 물체가 안 지워진다
        self.min_points = self.declare_parameter('cloud_min_points', 4).value  # 한 칸에 이보다 적으면 허공의 헛점으로 보고 버린다

        self.info = None
        self.count = 0
        self.stats = []                              # (처리 ms, 점 수)
        self.pub = self.create_publisher(PointCloud2, 'depth_cloud', 1)
        self.create_subscription(CameraInfo, 'oakd/stereo/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'oakd/stereo/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_timer(5.0, self.report)

    def warn(self, text):
        self.get_logger().warning(text, throttle_duration_sec=5.0)

    def on_info(self, msg):
        self.info = msg

    def on_depth(self, msg):
        self.count += 1
        if self.count % self.every_n:
            return
        if self.info is None or (self.info.width, self.info.height) != (msg.width, msg.height):
            self.warn('뎁스와 크기가 같은 camera_info 를 기다리는 중')
            return
        if msg.encoding not in ('16UC1', 'mono16'):
            self.warn(f'뎁스 형식이 16UC1 이 아님: {msg.encoding}')
            return

        t0 = time.perf_counter()
        dtype = '>u2' if msg.is_bigendian else '<u2'
        depth = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // 2)[:, :msg.width]
        k = self.info.k                              # [fx 0 cx, 0 fy cy, 0 0 1]
        stride = max(1, msg.width // self.out_width)
        xyz = depth_to_xyz(depth, k[0] * self.focal_scale, k[4] * self.focal_scale, k[2], k[5], stride, FAR_M,
                           self.depth_offset)
        xyz = thin(xyz, self.voxel, self.min_points)
        self.pub.publish(make_cloud(msg.header, xyz))    # 촬영 시각과 프레임을 그대로 넘긴다
        self.stats.append((1000 * (time.perf_counter() - t0), len(xyz)))

    def report(self):
        if self.stats:
            ms, num = np.array(self.stats).T
            self.get_logger().info(f'{len(ms) / 5:.1f} Hz | 점 {num.mean():.0f}개, {12 * num.sum() / 5e6:.2f} MB/s | '
                                   f'처리 평균 {ms.mean():.1f} ms, 최대 {ms.max():.1f} ms')
            self.stats = []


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
