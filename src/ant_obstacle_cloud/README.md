# `ant_obstacle_cloud`: 장애물 점 노드

뎁스 영상을 장애물 점으로 바꿉니다. 로봇이 점으로 바꾸고 솎아서 와이파이로 한 번만 보내고, PC가 그 점을 쓰임새별로 나눕니다.

```
로봇: 뎁스 704×704, 10 Hz → depth_to_cloud → depth_cloud, 5 Hz
PC:   depth_cloud → cloud_split → obstacle_cloud, obstacle_clear_cloud, oakd/depth_ok
```

| 파일 | 쓰는 곳 |
|---|---|
| `ant_obstacle_cloud/depth_to_cloud.py` | 로봇(라즈베리 파이). 이 파일 하나만 복사해도 됨 |
| `ant_obstacle_cloud/cloud_split.py` | PC (robot4는 PC1, robot5는 PC2) |
| `launch/cloud_split.launch.py` | PC에서 켤 때 |
| `config/costmap_depth.yaml` | Nav2 설정(`nav2.yaml`)에 넣을 부분 |

## 1. 실행

robot4 예시입니다. robot5는 이름을 모두 `robot5`로 바꿉니다. `<ROBOT_USER>`, `<ROBOT_IP>`에는 쓰는 로봇의 계정과 주소를 넣습니다.

### 먼저 로봇에서

```bash
# PC에서: 로봇으로 복사하고 접속
scp src/ant_obstacle_cloud/ant_obstacle_cloud/depth_to_cloud.py <ROBOT_USER>@<ROBOT_IP>:~/
ssh <ROBOT_USER>@<ROBOT_IP>

# 로봇에서: 실행 (끄기 Ctrl+C)
source /etc/turtlebot4/setup.bash
python3 ~/depth_to_cloud.py --ros-args -r __ns:=/robot4
```

### 다음에 PC에서

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_obstacle_cloud
source install/setup.bash
ros2 launch ant_obstacle_cloud cloud_split.launch.py namespace:=robot4
```

로봇이 충전독에 있으면 카메라가 꺼져 점이 나오지 않습니다. 독에서 내린 뒤 확인합니다.

## 2. 확인

```bash
ros2 topic hz /robot4/obstacle_cloud          # 약 5 Hz
ros2 topic hz /robot4/obstacle_clear_cloud    # 약 5 Hz
ros2 topic echo /robot4/oakd/depth_ok         # data: true
```

두 노드 모두 5초마다 주기와 점 수를 터미널에 띄웁니다.

PC에서 원본 뎁스(`oakd/stereo/image_raw`)는 열지 마세요. 약 10 MB/s가 와이파이로 나갑니다. `depth_cloud`도 `cloud_split`만 받게 둡니다. 다른 노드가 또 받으면 와이파이로 한 번 더 나갈 수 있습니다.

## 3. 주고받는 데이터

| 노드 | 방향 | 토픽 | 형식 | 주기 |
|---|---|---|---|---|
| depth_to_cloud | 받음 | `/robot4/oakd/stereo/image_raw`, `camera_info` | `Image` (16UC1, mm), `CameraInfo` | 10 Hz |
| depth_to_cloud | 보냄 | `/robot4/depth_cloud` | `PointCloud2` (x, y, z, m) | 5 Hz |
| cloud_split | 받음 | `/robot4/depth_cloud`, `/robot4/tf`, `tf_static` | | |
| cloud_split | 보냄 | `/robot4/obstacle_cloud` | `PointCloud2` (x, y, z, m) | 5 Hz |
| cloud_split | 보냄 | `/robot4/obstacle_clear_cloud` | `PointCloud2` (x, y, z, m) | 5 Hz |
| cloud_split | 보냄 | `/robot4/oakd/depth_ok` | `std_msgs/Bool` (1초 끊기면 false) | 2 Hz |

두 장애물 토픽은 뜻이 반대입니다.

- **`obstacle_cloud`**: 그 자리에 물체가 있습니다. 바닥과 먼 점은 이미 뺐으니 그대로 쓰면 됩니다. 장애물이 없으면 빈 메시지가 계속 나옵니다.
- **`obstacle_clear_cloud`**: 카메라에서 그 점까지 비어 있습니다. 코스트맵이 치운 물체를 지울 때만 씁니다. **장애물로 읽으면 바닥이 전부 장애물이 됩니다.**

`depth_cloud`는 나누기 전의 점이라 바닥도 들어 있습니다. 직접 쓰지 않습니다.

점의 좌표계는 카메라 기준입니다(x 오른쪽, y 아래, z 앞). 거리와 높이는 `base_link` 기준으로 걸렀습니다.

## 4. Nav2에 붙이기

1. MPPI는 점을 직접 받지 않고 `local_costmap`을 봅니다. `nav2.yaml`의 `local_costmap` > `voxel_layer`에 `config/costmap_depth.yaml` 내용을 넣습니다.
2. robot5는 `topic`의 `/robot4`를 `/robot5`로 바꿉니다.
3. 주행 중 라이다를 장애물에 쓰지 않으면 `observation_sources`에서 `scan`을 뺍니다.
4. `global_costmap`에 장애물을 넣는다면 `obstacle_clear_cloud`도 함께 넣습니다. `obstacle_cloud`만 넣으면 치운 물체가 잘 안 지워집니다.

## 5. 바꿀 수 있는 값

`depth_to_cloud` (로봇):

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `every_n` | 2 | 영상 2장 중 1장만 처리 (10 Hz → 5 Hz) |
| `out_width` | 160 | 가로 점 수 목표. 704는 4칸마다 1칸이라 실제 176 |
| `cloud_voxel_m` | 0.03 m | 3 cm 칸마다 점 1개. 0.06이면 치운 물체가 안 지워짐 |
| `cloud_min_points` | 4 | 한 칸의 점이 이보다 적으면 헛점으로 보고 버림 |
| `focal_scale` | 1.85 | 폭·높이 보정 배율. robot5, 704×704에서 상자로 잰 값. robot4는 아직 안 잼 |

`cloud_split` (PC):

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `cloud_range_min` | 0.8 m | 이보다 가까운 점은 버림. 주행 코드의 값과 같게 |
| `cloud_range_max` | 2.5 m | 이보다 먼 점은 장애물로 보지 않음. 주행 코드의 값과 같게. 더 늘리려면 `depth_to_cloud.py`의 `FAR_M`도 늘림 |
| `cloud_height_min` / `cloud_height_max` | 0.05 / 0.60 m | 이 높이 사이만 장애물 |
| `depth_timeout_s` | 1.0 초 | 점이 끊긴 것으로 보는 시간 |

## 6. 시험 결과

모두 PC에서 돌린 결과입니다. **로봇에서는 아직 실행하지 않았습니다.**

### 저장한 실물 뎁스 영상 (robot5, 704×704, 상자 폭 25.4 cm)

| 상자까지 (라이다) | 결과 |
|---|---|
| 0.72 m | **안 보임** (0.8 m보다 가까워서 버림) |
| 0.92 m | 8장 모두 보임 |
| 1.42 m | 8장 모두 보임 |

`depth_cloud`는 영상 1장에 점 약 1,600~3,200개입니다. 5 Hz면 0.10~0.19 MB/s로 계산됩니다.

### 가짜 뎁스 영상 + 실제 `nav2_costmap_2d`

- 1.0, 1.8, 2.4 m의 상자가 코스트맵에 표시되고, 치우면 지워졌습니다(거리마다 1번).
- 약 5 Hz로 나왔고, 점 변환은 영상 1장에 평균 4~5 ms 걸렸습니다(PC 기준, 라즈베리 파이는 더 느림).
- 뎁스가 끊기면 약 1초 뒤 `depth_ok`가 false가 됩니다.

### 아직 안 한 것

로봇에서 실행(CPU, 실제 주기, 와이파이 사용량), 주행 중 시험, MPPI와 함께 시험, 로봇 2대 동시, 판자처럼 낮은 물체, 2 m보다 먼 실물 상자, robot4의 `focal_scale`.
## 7. 쓸 때 주의할 점

- **0.8 m보다 가까운 물체는 점에 나오지 않습니다.** 충돌 감시가 이 점만 보면 가까운 물체에 멈추지 못합니다. 0.7 m보다 가까우면 카메라가 재는 위치도 틀립니다.
- **먼 물체는 실제보다 멀게 나옵니다.** 1.42 m가 1.49 m로 나왔고, 2 m에서는 약 0.14 m로 추정합니다. 그래서 실제로 보이는 거리는 약 2.3 m까지입니다(추정).
- 헛점이 가끔 찍힙니다(이전 버전에서 화면의 약 3%). 한 번 보인 것만으로 장애물이라고 판단하지 마세요.
- 카메라가 가려지거나 뎁스가 전부 0이면 `obstacle_cloud`가 비어서 앞이 빈 것처럼 보입니다. `depth_ok`는 이 경우를 잡지 못합니다.
- 카메라 TF가 없으면 점을 보내지 않습니다.
- 카메라 앞쪽만 봅니다. 옆과 뒤의 물체는 나오지 않습니다.
