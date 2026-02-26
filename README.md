# Donkibot Workspace

Donkibot AMR(Autonomous Mobile Robot) 프로젝트의 ROS 2 워크스페이스입니다.
PaceCat 단선 LiDAR + ToF 카메라 합성 포인트클라우드 기반 FAST-LIO2 SLAM과 실시간 Elevation Mapping을 수행합니다.

<!-- Donkibot 로봇 사진 -->
![Donkibot](docs/images/donkibot.jpg)

---

## System

| 항목 | 사양 |
|------|------|
| Board | Qualcomm Dragonwing IQ-9075 (ARM) |
| OS | Ubuntu 24.04 LTS |
| ROS | ROS 2 Jazzy |

## Hardware

| 장치 | 모델 | 연결 | ROS Topic |
|------|------|------|-----------|
| LiDAR | PaceCat LDS-M300 (단선) | Ethernet `192.168.1.103:6543` | `/pointcloud`, `/imu` |
| Camera | MRDVS S10 Ultra (ToF + RGB) | Ethernet `192.168.30.82` | `/lx_camera_node/LxCamera_Cloud` |
| Motor | Serial via omorobot | `/dev/ttyUSB0` @ 115200 | `/cmd_vel`, `/odom` |
| IMU | PaceCat 내장 (LiDAR 내부) | LiDAR와 동일 | `/imu` |

---

## 초기 설정 가이드 (새 보드)

완전히 초기화된 Qualcomm 보드에서 처음부터 세팅하는 과정입니다.

### 1. ROS 2 Jazzy 설치

```bash
# locale
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# ROS 2 apt repository
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
  sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 설치
sudo apt update
sudo apt install -y ros-jazzy-desktop

# 기본 개발 도구
sudo apt install -y python3-colcon-common-extensions python3-rosdep
sudo rosdep init
rosdep update

# bashrc에 source 추가
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2. 시스템 의존성 설치

```bash
# 빌드 도구
sudo apt install -y build-essential cmake git

# FAST_LIO 의존성
sudo apt install -y libeigen3-dev libpcl-dev python3-dev

# ROS 패키지 의존성
sudo apt install -y \
  ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-cv-bridge \
  ros-jazzy-image-transport

# omorobot 시리얼 통신
sudo apt install -y python3-serial
```

### 3. LX Camera SDK 설치

LX Camera 드라이버는 `/opt/Lanxin-MRDVS/`에 SDK가 설치되어 있어야 합니다.
제조사 제공 `.deb` 패키지로 설치합니다.

```bash
# 제조사 제공 SDK 설치 (예시)
sudo dpkg -i Lanxin-MRDVS_*.deb
# 설치 후 /opt/Lanxin-MRDVS/include, /opt/Lanxin-MRDVS/lib 확인
ls /opt/Lanxin-MRDVS/
```

### 4. 네트워크 설정

LiDAR와 Camera가 같은 이더넷 인터페이스(`end0`)에 별도 서브넷으로 연결됩니다.

```bash
# end0 인터페이스에 두 개의 IP 할당
sudo ip addr add 192.168.1.5/24 dev end0     # LiDAR 서브넷
sudo ip addr add 192.168.30.100/24 dev end0  # Camera 서브넷
sudo ip link set end0 up
```

영구 적용을 위해 netplan 설정:

```bash
sudo nano /etc/netplan/01-network.yaml
```

```yaml
network:
  version: 2
  ethernets:
    end0:
      addresses:
        - 192.168.1.5/24
        - 192.168.30.100/24
      dhcp4: false
```

```bash
sudo netplan apply
```

연결 확인:

```bash
ping 192.168.1.103   # LiDAR
ping 192.168.30.82   # Camera
```

### 5. 워크스페이스 클론 및 빌드

```bash
cd ~
git clone https://github.com/Kangsoonhyuk/AMR_FASTLIO.git donkibot_ws
cd donkibot_ws

# 빌드
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# bashrc에 워크스페이스 source 추가
echo "source ~/donkibot_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 6. 시리얼 포트 권한

모터 제어를 위해 시리얼 포트 접근 권한이 필요합니다.

```bash
sudo usermod -aG dialout $USER
# 재로그인 필요
```

---

## Package Structure

```
donkibot_ws/
├── omorobot/                              # 로봇 기본 패키지
│   ├── omorobot_bringup/                  #   통합 launch (모터 + URDF TF)
│   ├── omorobot_description/              #   URDF, mesh (DONKEYBOTI)
│   ├── omorobot_robot/                    #   모터 제어, odometry, encoder
│   ├── omorobot_teleop/                   #   키보드/조이스틱 원격 조작
│   └── omorobot_navigation2/              #   Nav2 연동
│
├── src/
│   ├── m300/M300-ROS2/                    # PaceCat M300 LiDAR 드라이버
│   │   └── pacecat_m300_driver/           #   /pointcloud, /imu 발행
│   │
│   ├── CameraSDK/                         # LX Camera (MRDVS S10) 드라이버
│   │   └── .../lx_camera_ros/             #   /lx_camera_node/LxCamera_Cloud 발행
│   │
│   └── FAST_LIO_ROS2/                     # FAST-LIO2 SLAM + 커스텀 노드
│       ├── config/pacecat.yaml            #   SLAM 설정
│       ├── launch/
│       │   ├── mapping.launch.py          #   FAST-LIO SLAM 실행
│       │   ├── cloud_merge.launch.py      #   포인트클라우드 합성
│       │   └── fastlio_elevation.launch.py#   Elevation Map + Costmap
│       └── src/
│           ├── laserMapping.cpp           #   FAST-LIO2 SLAM 알고리즘
│           ├── cloud_merge_node.cpp       #   PaceCat + LX Camera 합성
│           └── elevation_mapping_node.cpp #   Elevation/Costmap 생성
│
└── bag/                                   # 녹화 스크립트
    ├── start_sensors_only.sh              #   센서만 실행
    └── stop_all.sh                        #   전체 종료
```

---

## Launch 순서

총 5~6개의 launch를 순서대로 실행합니다. 각 터미널에서 하나씩 실행하세요.

```bash
# 1. 로봇 기본 (모터 제어 + URDF TF 발행)
ros2 launch omorobot_bringup bringup_launch.py

# 2. PaceCat LiDAR + IMU
ros2 launch pacecat_m300_driver LDS-M300-E.launch

# 3. LX Camera (ToF 포인트클라우드 + RGB)
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false

# 4. 포인트클라우드 합성 (PaceCat + LX Camera → /merged_cloud)
ros2 launch fast_lio cloud_merge.launch.py

# 5. FAST-LIO SLAM
ros2 launch fast_lio mapping.launch.py

# 6. (선택) Elevation Map + Costmap
ros2 launch fast_lio fastlio_elevation.launch.py
```

> LX Camera 없이 LiDAR만 사용하려면 3, 4번을 건너뛰고,
> `pacecat.yaml`에서 `lid_topic`을 `/pointcloud`로 변경하면 됩니다.

---

## 코드 상세 설명

### 1. `cloud_merge_node.cpp` — 포인트클라우드 합성

PaceCat LiDAR(단선)와 LX Camera(ToF)의 포인트클라우드를 하나로 합칩니다.

**동작 원리:**
1. `/pointcloud` (PaceCat)와 `/lx_camera_node/LxCamera_Cloud` (LX Camera)를 각각 구독
2. LX Camera 포인트를 TF(`lx_camera_link → base_scan`)로 좌표 변환
3. LX Camera 포인트를 VoxelGrid 다운샘플링 (기본 0.03m)
4. PaceCat 포인트 수신 시 (10Hz 기준), 변환된 LX Camera 포인트를 합쳐서 `/merged_cloud`로 발행

**왜 필요한가?**
PaceCat M300은 단선 LiDAR라 수평 한 줄만 스캔합니다. LX Camera의 3D ToF 포인트를 합성하면 수직 방향 정보가 보강되어 SLAM 품질이 향상됩니다.

**파라미터:**

| 파라미터 | 기본값 | 설명 |
|---------|--------|------|
| `output_frame` | `base_scan` | 합성 결과의 좌표 프레임 |
| `lx_voxel_size` | `0.03` | LX Camera 다운샘플링 해상도 (m) |

---

### 2. `laserMapping.cpp` — FAST-LIO2 SLAM

FAST-LIO2(Fast LiDAR-Inertial Odometry) 알고리즘의 핵심 노드입니다.

**동작 원리:**
1. `/merged_cloud` (또는 `/pointcloud`)와 `/imu`를 구독
2. IMU 데이터로 상태 예측 (Fast Iterated Extended Kalman Filter)
3. LiDAR 포인트를 ikd-Tree(Incremental KD-Tree)에 등록하며 맵 업데이트
4. 현재 자세(position + orientation)를 `/Odometry`, `/path`로 발행
5. TF: `camera_init → body` 프레임 변환 발행

**주요 설정 (`pacecat.yaml`):**

| 항목 | 값 | 설명 |
|------|-----|------|
| `lid_topic` | `/merged_cloud` | 입력 포인트클라우드. `/pointcloud`으로 변경 시 LiDAR 단독 |
| `imu_topic` | `/imu` | IMU 입력 |
| `lidar_type` | `1` | 1=PACECAT (PointXYZI, standard format) |
| `scan_line` | `1` | 단선 LiDAR |
| `scan_rate` | `10` | 10Hz 스캔 |
| `filter_size_surf` | `0.5` | 서피스 필터 해상도 (m) |
| `filter_size_map` | `0.5` | 맵 필터 해상도 (m) |
| `fov_degree` | `360.0` | 360도 시야각 |
| `det_range` | `50.0` | 최대 감지 거리 (m) |
| `extrinsic_R` | `[0,1,0,-1,0,0,0,0,1]` | base_scan → body 회전 (Rz(-90°)) |
| `extrinsic_T` | `[0,0,0]` | LiDAR-IMU 동일 위치 (내장) |

**출력 토픽:**

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/Odometry` | `nav_msgs/Odometry` | 현재 로봇 자세 |
| `/path` | `nav_msgs/Path` | 이동 궤적 |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | 등록된 포인트클라우드 (map 프레임) |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2` | body 프레임 포인트클라우드 |

---

### 3. `elevation_mapping_node.cpp` — Elevation Map + Costmap 생성

FAST-LIO가 출력한 `/cloud_registered` 포인트클라우드를 받아 2.5D Elevation Map과 Navigation용 Costmap을 생성합니다.

**전체 파이프라인:**

```
/cloud_registered (3D points)
    │
    ▼
[cloudCallback] ── body 근처 포인트 필터링 (손잡이 등 자체 차폐 제거)
    │
    ▼
[elevation_map_] ── z_histogram에 높이별 hit 카운트 누적
    │
    ▼
[decayHistograms] ── 1Hz로 카운트 반감 (동적 장애물 자연 소멸)
    │
    ▼
[publishMap] (10Hz)
    ├── Loop 1: 높이 히스토그램 → 지면/장애물 분류
    │     ├── noise filter (min_valid_points 이하 무시)
    │     ├── ceiling filter (robot 위 ceiling_cutoff 이상 무시)
    │     └── obstacle check (지면~최고점 높이차 > obstacle_height_thresh → 장애물)
    │
    ├── Loop 2: Robot Footprint Correction
    │     └── body 중심 robot_radius 이내 → 무조건 free (force_free)
    │
    ├── Loop 2.5: Speckle Filter (고립된 단일 장애물 셀 제거)
    │
    ├── Loop 3: Gradient Check (PCA)
    │     ├── 주변 9셀로 평면 피팅 → 경사도 계산
    │     └── max_slope_degree 초과 시 장애물
    │
    ├── Hole Filling: unknown 셀 중 free 이웃 있으면 free로 보간
    │
    └── Costmap: BFS 거리 변환 → inflation 적용
```

**핵심 기능 설명:**

- **z_histogram**: 각 그리드 셀에 5cm 단위로 높이별 포인트 히트 수를 누적합니다. `min_valid_points` 이상 히트된 높이만 유효한 데이터로 간주해 노이즈를 필터링합니다.

- **Body 포인트 필터링**: `cloudCallback`에서 TF로 body 위치를 구한 뒤, `robot_radius` 이내의 포인트는 히스토그램에 넣지 않습니다. LiDAR 뒤 손잡이 같은 자체 구조물의 간섭을 원천 차단합니다.

- **Histogram Decay**: 1Hz로 모든 히스토그램 카운트를 절반으로 감쇠합니다. 계속 관측되는 벽은 카운트가 유지되고, 사람이 지나간 후 관측이 끊기면 2~3초 내 카운트가 `min_valid_points` 이하로 떨어져 자연 소멸합니다.

- **Force Free**: Robot Footprint 영역은 `force_free` 플래그가 설정되어 gradient check도 건너뛰고 무조건 free(0)로 처리됩니다.

- **Costmap**: BFS(너비 우선 탐색) 기반 거리 변환으로 장애물로부터의 거리를 계산하고, `robot_radius` 이내는 lethal(100), `inflation_radius` 이내는 지수 감쇠 비용을 부여합니다.

**파라미터:**

| 파라미터 | 기본값 | 설명 |
|---------|--------|------|
| `grid_resolution` | `0.1` | 그리드 셀 크기 (m). 작을수록 정밀하지만 연산 증가 |
| `robot_height` | `2.0` | 로봇 높이 (m). 이 높이 이상의 gap은 별도 공간으로 분리 |
| `obstacle_height_thresh` | `0.4` | 지면 대비 이 높이 이상 돌출 시 장애물 (m) |
| `max_slope_degree` | `45.0` | 이 경사도 초과 시 장애물 (도) |
| `min_valid_points` | `5` | 유효 데이터로 인정하는 최소 히트 수 (노이즈 필터) |
| `sensor_height` | `0.63` | 센서 높이 (m). footprint 보정 시 지면 높이 추정에 사용 |
| `ceiling_cutoff` | `2.0` | 로봇 위 이 높이 이상은 천장으로 무시 (m) |
| `robot_radius` | `0.6` | body 기준 이 반경 내 포인트 필터링 + footprint 클리어 (m) |
| `inflation_radius` | `1.0` | 장애물 주변 inflation 반경 (m) |
| `cost_scaling_factor` | `5.0` | inflation 비용 감쇠 계수. 클수록 빠르게 감쇠 |

**출력 토픽:**

| 토픽 | 주기 | 설명 |
|------|------|------|
| `/map` | 10Hz | 로봇 주변 Local Elevation Map (OccupancyGrid) |
| `/costmap` | 10Hz | Inflation 적용된 Costmap (OccupancyGrid) |
| `/total_map` | 0.2Hz | 전체 탐사 이력 맵 (OccupancyGrid) |
| `/elevation_points` | 10Hz | Elevation 시각화 (PointCloud2, 빨강=장애물 초록=지면) |

---

### 4. PaceCat M300 드라이버

PaceCat LDS-M300 단선 LiDAR의 ROS 2 드라이버입니다.

**설정 파일:** `pacecat_m300_driver/params/LDS-M300-E.yaml`

| 항목 | 값 | 설명 |
|------|-----|------|
| `frame_id` | `base_scan` | 포인트클라우드 프레임 ID |
| `lidar_ip` | `192.168.1.103` | LiDAR IP 주소 |
| `lidar_port` | `6543` | 데이터 포트 |
| `adapter` | `end0` | 네트워크 인터페이스 |
| `output_pointcloud` | `true` | PointCloud2 발행 여부 |
| `output_imu` | `true` | IMU 데이터 발행 여부 |

**발행 토픽:**
- `/pointcloud` — `PointCloud2` (x, y, z, intensity, tag, line, timestamp)
- `/imu` — `sensor_msgs/Imu`
- `/custommsg` — PaceCat 전용 포맷 (CustomMsg)

---

### 5. Omorobot 로봇 제어

Donkibot 본체(DONKEYBOTI)의 모터 제어, odometry, TF 발행을 담당합니다.

**주요 파라미터 (`DONKEYBOTI.yaml`):**

| 항목 | 값 |
|------|-----|
| 포트 | `/dev/ttyUSB0` @ 115200 |
| 바퀴 간격 | 0.555m |
| 바퀴 반지름 | 0.1m |
| 기어비 | 25.0 |
| 최대 선속도 | 0.6 m/s |
| 최대 각속도 | 0.5 rad/s |

**구독:** `/cmd_vel` (Twist)
**발행:** `/odom` (Odometry), `/joint_states`, TF(`odom → base_footprint`)

---

## TF Tree

<!-- TF 트리 다이어그램 사진 -->
![TF Tree](docs/images/tf_tree.png)

```
camera_init ─── body (IMU 프레임, FAST_LIO 발행)
                  │
                  ├── base_scan (LiDAR 프레임, Rz(-90°))
                  │
                  └── base_link (로봇 중심, Rz(-90°) + offset)
                          │
                          ├── base_footprint (지면 접촉점)
                          ├── wheel_left_link
                          └── wheel_right_link
```

- `camera_init → body`: FAST-LIO가 발행 (SLAM 결과)
- `body → base_scan`: URDF 정의, Rz(-90°) 회전
- `body → base_link`: URDF 정의, Rz(-90°) + (0, 0.335, -0.5295) 오프셋
- `odom → base_footprint`: omorobot_robot이 발행 (wheel odometry)

---

## Topic 구조

### 센서 토픽

```
/pointcloud                         ← PaceCat LiDAR (base_scan 프레임)
/imu                                ← PaceCat 내장 IMU
/lx_camera_node/LxCamera_Cloud      ← LX Camera ToF 포인트클라우드
/lx_camera_node/LxCamera_Rgb        ← LX Camera RGB 이미지
```

### 처리 토픽

```
/merged_cloud          ← cloud_merge_node 합성 결과 (base_scan 프레임)
/cloud_registered      ← FAST-LIO 등록 포인트클라우드 (camera_init 프레임)
/Odometry              ← FAST-LIO 자세 추정
/path                  ← FAST-LIO 이동 궤적
```

### 맵 토픽

```
/map                   ← Local Elevation Map (10Hz)
/costmap               ← Inflation Costmap (10Hz)
/total_map             ← 전체 탐사 이력 맵 (0.2Hz)
/elevation_points      ← Elevation 시각화 포인트클라우드
```

---

## FAST_LIO 설정 요약 (pacecat.yaml)

| 항목 | 값 | 설명 |
|------|-----|------|
| `lid_topic` | `/merged_cloud` | PaceCat + LX Camera 합성. `/pointcloud` 시 LiDAR 단독 |
| `imu_topic` | `/imu` | IMU 입력 |
| `lidar_type` | `1` | 1=PACECAT (PointXYZI, standard format) |
| `scan_line` | `1` | 단선 LiDAR |
| `scan_rate` | `10` | 10Hz 스캔 |
| `extrinsic_R` | `[0,1,0,-1,0,0,0,0,1]` | base_scan → body 회전 (Rz(-90°)) |
| `extrinsic_T` | `[0,0,0]` | LiDAR-IMU 동일 위치 (내장) |
| `filter_size_surf` | `0.5` | 서피스 다운샘플링 (m) |
| `det_range` | `50.0` | 최대 감지 거리 (m) |
| `pcd_save_en` | `true` | PCD 맵 저장 활성화 |

---

## Network 설정

LiDAR와 Camera가 같은 `end0` 인터페이스에 별도 서브넷으로 연결됩니다.

| 장치 | 서브넷 | Host IP | Device IP |
|------|--------|---------|-----------|
| PaceCat LiDAR | 192.168.1.x/24 | 192.168.1.5 | 192.168.1.103 |
| LX Camera | 192.168.30.x/24 | 192.168.30.100 | 192.168.30.82 |

---

## Calibration (LiDAR ↔ Camera)

LiDAR → Camera 변환 행렬:
```
R = [ 0  1  0]    t = [-0.0141]
    [ 0  0 -1]        [-0.1272]
    [-1  0  0]        [-0.0080]
```

---

## 문제 해결

### LiDAR 연결 안 됨

```bash
# 네트워크 확인
ip addr show end0
ping 192.168.1.103

# end0에 IP가 없으면
sudo ip addr add 192.168.1.5/24 dev end0
```

### 모터 연결 안 됨

```bash
# 시리얼 포트 확인
ls -l /dev/ttyUSB0

# 권한 없으면
sudo usermod -aG dialout $USER
# 재로그인
```

### FAST-LIO 시작 후 움직이지 않음

IMU 초기화를 위해 시작 후 1~2초간 정지 상태를 유지해야 합니다.
그 후 천천히 움직이면 초기화가 완료됩니다.

### Elevation Map에 body 주변 장애물이 생김

`robot_radius` 파라미터를 늘려서 body 근처 포인트 필터링 범위를 확대하세요.

```bash
# fastlio_elevation.launch.py에서 수정
{'robot_radius': 0.6}  # → 더 큰 값으로
```
