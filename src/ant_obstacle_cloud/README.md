# `ant_obstacle_cloud`: 장애물 점 노드

뎁스 영상을 로봇 안에서 장애물 점(`obstacle_cloud`)으로 바꿔 보냅니다. 뎁스 영상은 와이파이로 나가지 않습니다.

| 파일 | 쓰는 곳 |
|---|---|
| `ant_obstacle_cloud/depth_to_cloud.py` | 로봇(라즈베리 파이)에서 실행. 이 파일 하나만 복사해도 됨 |
| `launch/depth_to_cloud.launch.py` | 패키지로 빌드해서 켤 때 |
| `config/costmap_depth.yaml` | Nav2 설정(`nav2.yaml`)에 넣을 부분 |

## 1. 실행

robot4 예시입니다. robot5는 이름을 `/robot5`로 바꿉니다. `<ROBOT_USER>`, `<ROBOT_IP>`에는 쓰는 로봇의 계정과 주소를 넣습니다.

### 파일 하나만 복사해서 (로봇에서 빌드하지 않음)

```bash
# PC에서: 로봇으로 복사하고 접속
scp src/ant_obstacle_cloud/ant_obstacle_cloud/depth_to_cloud.py <ROBOT_USER>@<ROBOT_IP>:~/
ssh <ROBOT_USER>@<ROBOT_IP>

# 로봇에서: 실행 (끄기 Ctrl+C)
source /etc/turtlebot4/setup.bash
python3 ~/depth_to_cloud.py --ros-args -r __ns:=/robot4
```

### 패키지로 빌드해서

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_obstacle_cloud
source install/setup.bash
ros2 launch ant_obstacle_cloud depth_to_cloud.launch.py namespace:=robot4
```

로봇이 충전독에 있으면 카메라가 꺼져 점이 나오지 않습니다. 독에서 내린 뒤 확인합니다.

## 2. 확인

로봇 화면에 5초마다 `4.6 Hz | 점 … -> …`처럼 4.5~5.0 Hz가 나오면 정상입니다. PC에서는 이렇게 봅니다.

```bash
ros2 topic hz /robot4/obstacle_cloud     # 약 5 Hz
ros2 topic echo /robot4/oakd/depth_ok    # data: true
```

PC에서 뎁스 영상(`oakd/stereo/image_raw`)은 열지 마세요. 여는 순간 원본 영상이 와이파이로 나갑니다.

## 3. 주고받는 데이터

| 방향 | 토픽 | 형식 | 주기 |
|---|---|---|---|
| 받음 | `/robot4/oakd/stereo/image_raw` | `sensor_msgs/Image` (16UC1, mm) | 10 Hz |
| 받음 | `/robot4/oakd/stereo/camera_info` | `sensor_msgs/CameraInfo` | 10 Hz |
| 보냄 | `/robot4/obstacle_cloud` | `sensor_msgs/PointCloud2` (x, y, z, m) | 5 Hz |
| 보냄 | `/robot4/oakd/depth_ok` | `std_msgs/Bool` (1초 끊기면 false) | 2 Hz |

점의 좌표계는 카메라 기준입니다(x 오른쪽, y 아래, z 앞). 코스트맵은 TF로 알아서 옮깁니다.

**앞거리 2 m 자리의 점은 장애물이 아닙니다.** "2 m까지 비었음"을 뜻하고, 치운 물체를 지울 때 씁니다. 점에는 바닥도 들어 있습니다.

그래서 **점을 직접 읽어 장애물을 찾는 코드는 먼저 두 가지로 걸러야 합니다.** 거르지 않으면 앞이 비어 있어도 장애물로 판정합니다.

- 카메라에서 수평 거리 1.5 m 안쪽
- 바닥에서 높이 0.05~0.60 m (TF로 `base_link` 기준으로 바꾼 뒤의 z)

## 4. Nav2에 붙이기

1. `nav2.yaml`의 `local_costmap` > `voxel_layer`에 `config/costmap_depth.yaml` 내용을 넣습니다.
2. robot5는 `topic`의 `/robot4`를 `/robot5`로 바꿉니다.
3. 주행 중 라이다를 장애물에 쓰지 않으면 `observation_sources`에서 `scan`을 뺍니다.

## 5. 바꿀 수 있는 값

실행 명령 끝에 `-p 이름:=값`을 붙입니다.

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `cloud_range_min` | 0.3 m | 이보다 가까운 점은 버림 |
| `cloud_range_max` | 2.0 m | 이보다 먼 점은 2 m 자리로 옮김 |
| `cloud_voxel_m` | 0.03 m | 3 cm 칸마다 점 1개. 0.06이면 치운 물체가 안 지워짐 |
| `depth_timeout_s` | 1.0 초 | 뎁스 끊김으로 보는 시간 |
| `cloud_min_points` | 4 | 한 칸의 점이 이보다 적으면 허공의 헛점으로 보고 버림 |
| `focal_scale` | 1.85 | 폭·높이 보정 배율. robot5, 704×704에서 상자로 잰 값. 카메라 설정을 바꾸면 다시 재야 함 |

## 6. 실물 시험 결과 (2026-12-30, robot5)

로봇을 세워 두고 704×704로 쟀습니다. 상자는 폭 25.4 cm, 높이 34.2 cm입니다.

| 카메라에서 상자까지 (라이다) | 장애물 점의 거리 | 결과 |
|---|---|---|
| 0.51 m | 0.6~1.4 m로 흩어짐 | 있다는 것은 알지만 **위치가 틀림** |
| 0.72 m | 0.73 m | 정상 |
| 0.92 m | 0.95 m | 정상 |
| 1.42 m | 1.49 m | 정상 |

| 항목 | 값 |
|---|---|
| 상자 폭 (1.4 m, 배율 1.85) | 25.8 cm |
| 치운 뒤 코스트맵에서 지워지는 시간 | 약 0.4초 |
| 점 주기 / 늦어지는 시간 | 약 4.7 Hz / 약 0.09초 |
| 로봇 CPU | 전체 약 28%, 이 노드만 코어 1개의 약 23% |
| 로봇이 와이파이로 보내는 양 | 코스트맵 1개가 받을 때 합계 약 0.32 MB/s |

## 7. 쓸 때 주의할 점

- **0.7 m보다 가까운 물체의 위치는 믿지 마세요.** 라이다(높이 약 19 cm)에 안 보이는 낮은 물체는 그보다 멀 때 미리 피해야 합니다.
- **약 1.4 m 안의 물체만 표시됩니다.** 1.4 m에서 거리가 약 7 cm 멀게 나오고, 표시 한계가 1.5 m이기 때문입니다.
- 허공에 헛점이 가끔 찍힙니다(화면의 약 3%). 대부분 다음 화면에서 지워집니다. 화면 오른쪽 끝에는 로봇이 서 있는 동안 1칸이 계속 남았습니다. 한 번 보인 것만으로 장애물이라고 판단하지 마세요.
- 뒤가 너무 멀거나 유리·검은 면이라 뎁스가 0으로 나오면, 치운 물체가 바로 안 지워질 수 있습니다.
- 카메라 앞쪽만 봅니다. 옆과 뒤의 물체는 점에 나오지 않습니다.

아직 안 한 것: 주행하면서 시험, Nav2 전체와 함께 시험, 로봇 2대 동시 시험, 판자처럼 낮은 물체 시험.
