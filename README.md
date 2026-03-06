# DONKIBOT(AMR) Autonomous Driving Manual

<p align="center">
  <img src="docs/images/omorobot_DONKIBOT.png" width="400" alt="DONKIBOT AMR">
</p>

DONKEYBOTI 캐터필러 AMR의 자율주행 시스템 매뉴얼입니다.
PaceCat LiDAR + ToF 카메라 합성 포인트클라우드 기반 FAST-LIO2 SLAM과 Nav2 자율주행을 수행합니다.

## System Pipeline

<p align="center">
  <img src="docs/images/pipeline.png" width="900" alt="System Pipeline">
</p>

## Demo

| 평지 주행 | 경사면 주행 |
|:---------:|:----------:|
| <img src="docs/images/planeX2.gif" width="400" alt="Plane driving"> | <img src="docs/images/slopeX2.gif" width="400" alt="Slope driving"> |

| 항목 | 사양 |
|------|------|
| Board | Qualcomm Dragonwing IQ-9075 (ARM) |
| OS | Ubuntu 24.04 LTS |
| ROS | ROS 2 Jazzy |
| Robot | DONKEYBOTI 캐터필러 AMR (1.432m x 0.85m) |

| 장치 | 모델 | 연결 | ROS Topic |
|------|------|------|-----------|
| LiDAR | PaceCat LDS-M300 | Ethernet `192.168.1.103:6543` | `/pointcloud`, `/imu` |
| Camera | MRDVS S10 Ultra (ToF + RGB) | Ethernet `192.168.30.82` | `/lx_camera_node/LxCamera_Cloud` |
| Motor | omorobot Serial | `/dev/ttyUSB0` @ 115200 | `/cmd_vel`, `/odom` |
| IMU | PaceCat 내장 (LiDAR 내부) | LiDAR와 동일 | `/imu` |

---

# Part 1. 초기 설정 가이드

완전히 초기화된 Qualcomm 보드에서 처음부터 세팅하는 과정입니다.

## 1.1 ROS 2 Jazzy 설치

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

## 1.2 시스템 의존성 설치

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

# Nav2 의존성
sudo apt install -y \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup

# omorobot 시리얼 통신
sudo apt install -y python3-serial
```

## 1.3 센서 드라이버 설치

본 프로젝트의 센서 드라이버는 아래 원본 리포지토리를 기반으로 수정하여 사용합니다.

- **PaceCat LiDAR:** https://github.com/BlueSeaLidar/m300
- **LX Camera:** https://github.com/Lanxin-MRDVS/CameraSDK

### PaceCat M300 LiDAR 드라이버

워크스페이스의 `src/m300/` 에 이미 포함되어 있습니다. 별도 설치가 필요한 의존성:

```bash
# PaceCat 드라이버 빌드 의존성 (1.2에서 이미 설치된 항목 제외)
sudo apt install -y ros-jazzy-pcl-ros ros-jazzy-pcl-conversions
```

> 원본 리포지토리와의 차이: 타임스탬프를 `data->timestamp` 대신 `clock->now()` (epoch)로 변경하여 Nav2 TF 호환성 확보 (3.5절 참조)

### LX Camera SDK 설치

LX Camera 드라이버는 `/opt/Lanxin-MRDVS/`에 SDK가 설치되어 있어야 빌드됩니다.

```bash
# 원본 리포지토리에서 SDK .deb 파일 다운로드 후 설치
sudo dpkg -i Lanxin-MRDVS_*.deb

# 설치 확인
ls /opt/Lanxin-MRDVS/include /opt/Lanxin-MRDVS/lib
```

> LX Camera가 없는 환경에서는 이 단계를 건너뛰고, `pacecat.yaml`에서 `lid_topic`을 `/pointcloud`로 변경하면 LiDAR만으로 동작합니다.

## 1.4 네트워크 설정

LiDAR와 Camera가 같은 이더넷 인터페이스(`end0`)에 별도 서브넷으로 연결됩니다.

| 장치 | 서브넷 | Host IP | Device IP |
|------|--------|---------|-----------|
| PaceCat LiDAR | 192.168.1.x/24 | 192.168.1.5 | 192.168.1.103 |
| LX Camera | 192.168.30.x/24 | 192.168.30.100 | 192.168.30.82 |

```bash
# 임시 설정
sudo ip addr add 192.168.1.5/24 dev end0
sudo ip addr add 192.168.30.100/24 dev end0
sudo ip link set end0 up
```

영구 적용 (`/etc/netplan/01-network.yaml`):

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

# 연결 확인
ping 192.168.1.103   # LiDAR
ping 192.168.30.82   # Camera
```

## 1.5 워크스페이스 클론 및 빌드

```bash
cd ~
git clone https://github.com/Kangsoonhyuk/FASTLIO_AMR.git donkibot_ws
cd donkibot_ws

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

echo "source ~/donkibot_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc

# PCD 맵 저장 디렉터리 사전 생성 (FAST-LIO pcd_save 기능 사용 시 필요)
mkdir -p ~/donkibot_ws/pcd
```

## 1.6 시리얼 포트 권한

```bash
sudo usermod -aG dialout $USER
# 재로그인 필요
```

---

# Part 2. 실행 방법

## 2.1 하드웨어 연결

Qualcomm 보드 전원을 켠 후 아래 순서로 장치를 연결합니다.

1. **센서 연결:** PaceCat LiDAR와 LX Camera의 LAN 케이블을 Switching Hub에 연결하고, Hub를 Qualcomm 보드의 Ethernet 포트에 연결
2. **모터 연결:** 모터 시리얼 케이블을 USB-to-C 허브를 통해 Qualcomm 보드에 연결

> **모터 동작 확인 (권장):** 센서 런치 전에 모터가 정상 작동하는지 먼저 확인하는 것을 추천합니다.
> ```bash
> # 터미널 1: 모터 + URDF TF
> ros2 launch omorobot_bringup bringup_launch.py
>
> # 터미널 2: 키보드 원격 조작
> ros2 run omorobot_teleop teleop_keyboard
> ```
> 키보드로 전진/후진/회전이 정상 동작하면 Ctrl+C로 종료 후 다음 단계로 진행합니다.

## 2.2 전체 Launch 순서

각 터미널에서 하나씩 순서대로 실행합니다.

```bash
# 1. 로봇 기본 (모터 제어 + URDF TF 발행)
ros2 launch omorobot_bringup bringup_launch.py

# 2. PaceCat LiDAR + IMU
ros2 launch pacecat_m300_driver LDS-M300-E.launch

# 3. LX Camera (ToF 포인트클라우드)
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false

# 4. 포인트클라우드 합성 (PaceCat + LX Camera → /merged_cloud)
ros2 launch fast_lio cloud_merge.launch.py

# 5. FAST-LIO SLAM + TF bridge
ros2 launch fast_lio mapping.launch.py

# 6. Elevation Map (Nav2용 /map 생성)
ros2 launch fast_lio fastlio_elevation.launch.py

# 7. Nav2 자율주행
ros2 launch fast_lio nav2.launch.py
```

> **LX Camera 없이 LiDAR만 사용:** 3, 4번을 건너뛰고 `pacecat.yaml`에서 `lid_topic`을 `/pointcloud`로 변경

> **FAST-LIO 시작 직후:** IMU 초기화를 위해 1~2초간 정지 상태 유지 필요

## 2.3 RViz에서 Goal Pose 설정

1. 별도 PC에서 SSH 접속 후 RViz2 실행 (같은 ROS_DOMAIN_ID 필요, X11 포워딩 또는 로컬 ROS 환경 필요)
   ```bash
   export ROS_DOMAIN_ID=<보드와_동일한_값>
   rviz2
   ```
2. `2D Goal Pose` 버튼 클릭
3. 맵 위에서 목표 지점과 방향을 드래그하여 설정
4. Nav2가 자동으로 경로 계획 → 로봇 이동 시작

## 2.4 수동 조작 (cmd_vel 직접 발행)

```bash
# 직진 (0.1 m/s)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}" -1

# 제자리 회전 (0.3 rad/s)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.3}}" -1

# 정지
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" -1
```

## 2.5 문제 해결

| 증상 | 원인 | 해결 |
|------|------|------|
| LiDAR 연결 안 됨 | end0에 IP 미설정 | `sudo ip addr add 192.168.1.5/24 dev end0` |
| 모터 연결 안 됨 | 시리얼 권한 | `sudo usermod -aG dialout $USER` + 재로그인 |
| FAST-LIO 시작 후 정지 | IMU 미초기화 | 1~2초 정지 후 천천히 이동 |
| Nav2 Goal 설정해도 안 움직임 | TF 또는 타임스탬프 | `ros2 topic echo`로 TF/타임스탬프 확인 |
| costmap 업데이트 안 됨 | 포인트클라우드 타임스탬프 불일치 | `/pointcloud`의 stamp가 epoch인지 확인 |
| Elevation Map에 body 주변 장애물 | 자체 구조물 간섭 | `robot_radius` 파라미터 증가 |

---

# Part 3. 시스템 아키텍처 및 코드 상세

## 3.1 전체 데이터 흐름

<p align="center">
  <img src="docs/images/pipeline.png" width="900" alt="System Pipeline">
</p>

```
PaceCat M300                  LX Camera (ToF)
  /pointcloud, /imu             /lx_camera_node/LxCamera_Cloud
  (epoch timestamp)             │
       │                        │
       └──────┐    ┌────────────┘
              ▼    ▼
         cloud_merge_node
              │
         /merged_cloud (base_scan frame, epoch timestamp)
              │
              ▼
      FAST-LIO (laserMapping)
         ├── /Odometry                   (자세 추정)
         ├── /cloud_registered           (camera_init frame)
         ├── /cloud_registered_body      (body frame)
         ├── /path                       (이동 궤적)
         └── TF: camera_init → body      (동적, ~10Hz)
              │
              ├──────────────────────────────────┐
              ▼                                  ▼
     elevation_mapping_node                  Nav2 Stack
         ├── /map (OccupancyGrid)          ┌─────────────────────────┐
         ├── /costmap                      │ SmacPlanner2D (Global)  │
         └── /elevation_points             │ DWBLocalPlanner (Local) │
                                           │ velocity_smoother       │
                                           └──────────┬──────────────┘
                                                      │
                                                  /cmd_vel
                                                      │
                                                      ▼
                                               robot_control
                                              (Serial → 모터)
```

## 3.2 센서 데이터 수집 아키텍처

### 센서 사양 요약

| 항목 | PaceCat M300 LiDAR | LX Camera (MRDVS S10 ToF) |
|------|-------------------|---------------------------|
| **포인트 수/프레임** | ~19,200 (150 패킷 × 128 포인트) | 38,400 (240 × 160 픽셀) |
| **발행 주기** | ~10Hz (하드웨어 의존) | ~5Hz (코드상 20Hz이나 ToF exposure로 실제 ~5Hz) |
| **Intensity 포함** | O (reflectivity 필드) | X (XYZ만 발행, amplitude는 별도 이미지 토픽) |
| **데이터 수집 방식** | 자체 SDK + UDP 소켓 | 외부 SDK (`libLxCameraApi.so`) 동적 링크 + 폴링 |

> **발행 주기 차이와 FAST-LIO:** `cloud_merge_node`가 PaceCat 콜백에서만 합성+발행하므로 `/merged_cloud`는 항상 ~10Hz로 유지됩니다. LX Camera는 최신 프레임만 저장해두고 PaceCat 도착 시 합쳐지므로, Hz 차이로 인한 문제는 없습니다.

### PaceCat M300 LiDAR — 자체 SDK + UDP 소켓 통신

PaceCat M300은 외부 SDK 없이 드라이버 내부에 포함된 `PaceCatLidarSDK`가 센서로부터 직접 UDP 패킷을 수신합니다.

**데이터 수집 흐름:**
```
센서 (192.168.1.103:6543)
    │  UDP 패킷 (최대 4096 bytes)
    ▼
UDPDataThreadProc (로컬 포트 6668)
    │  패킷 헤더로 데이터 타입 식별
    │    0x00/0x01 → 포인트클라우드
    │    0xFA 0x88 → IMU
    ▼
PacketToPoints()
    │  구면좌표(depth, theta, phi) → 직교좌표(x, y, z) 변환
    │  depth(mm→m), 각도(milli-degree→radian)
    ▼
프레임 조립 (150 패킷/프레임, ~19,200 포인트)
    │
    ▼
ROS 토픽 발행 (~10Hz, 하드웨어 스캔 속도에 의존)
```

**좌표 변환 공식:**
```
r = depth × cos(vertical_angle)
x = cos(azimuth) × r
y = sin(azimuth) × r
z = depth × sin(vertical_angle)
```

**발행 토픽 (3개 채널):**

| 토픽 | 메시지 타입 | 설명 |
|------|-----------|------|
| `/pointcloud` | `sensor_msgs/PointCloud2` | 포인트당 26바이트: x, y, z (FLOAT32), intensity (FLOAT32), tag (UINT8), line (UINT8), timestamp (FLOAT64) |
| `/imu` | `sensor_msgs/Imu` | 내장 IIM42652 IMU — angular_velocity (rad/s), linear_acceleration (m/s²). 드리프트 캘리브레이션 적용 |
| `/custommsg` | `pacecat_m300_inter/CustomMsg` | PaceCat 전용 포맷 — timebase(프레임 시작 시각) + 포인트별 offset_time으로 정밀 타임스탬프 제공 |

> 본 프로젝트에서는 `/pointcloud`와 `/imu`만 사용합니다. `/custommsg`는 FAST-LIO에서 사용하지 않습니다.

### LX Camera (MRDVS S10) — SDK 동적 링크 + 폴링

LX Camera는 `libLxCameraApi.so` SDK를 `dlopen`으로 런타임 동적 링크하여 사용합니다. 코드상 20Hz 주기로 프레임을 폴링하나, ToF exposure time으로 인해 실측 ~5Hz로 동작합니다. 하나의 프레임에서 4개 스트림이 동기화되어 반환됩니다.

**데이터 수집 흐름:**
```
libLxCameraApi.so (dlopen 동적 링크)
    │
DcGetDeviceList() → DcOpenDevice()    장치 검색 및 연결
    │
DcSetCmd(LX_CMD_GET_NEW_FRAME)        폴링 (코드 20Hz, 실측 ~5Hz)
    │
    ▼
FrameInfo 구조체 (4개 스트림 동기화)
    ├── depth_data   → Depth 이미지 (mono16)
    ├── amp_data     → ToF 반사 강도 이미지
    ├── rgb_data     → RGB 컬러 이미지
    └── app_data     → 알고리즘 출력 (장애물 감지 등)
    │
DcGetPtrValue(LX_PTR_XYZ_DATA)        XYZ 포인트클라우드 취득 (240×160 = 38,400 포인트)
    │
    ▼
ROS 토픽 발행
```

**발행 토픽 (전체 채널):**

| 토픽 | 메시지 타입 | 스트림 | 설명 |
|------|-----------|--------|------|
| `LxCamera_Cloud` | `sensor_msgs/PointCloud2` | 3D | XYZ 포인트클라우드 (SDK에서 depth→XYZ 변환, **intensity 미포함**) |
| `LxCamera_Depth` | `sensor_msgs/Image` | 3D | 깊이 이미지 (mono16, 0~65535 정규화) |
| `LxCamera_Amp` | `sensor_msgs/Image` | 3D | ToF 반사 강도 (mono8/mono16) — 별도 이미지로만 발행, 포인트클라우드에 미포함 |
| `LxCamera_Rgb` | `sensor_msgs/Image` | 2D | RGB 컬러 이미지 (bgr8/mono8) |
| `LxCamera_RgbInfo` | `sensor_msgs/CameraInfo` | 2D | RGB 카메라 내부 파라미터 |
| `LxCamera_TofInfo` | `sensor_msgs/CameraInfo` | 3D | ToF 카메라 내부 파라미터 |
| `LxCamera_Obstacle` | `lx_camera_ros/Obstacle` | 알고리즘 | 장애물 감지 결과 (바운딩 박스) |
| `LxCamera_FrameRate` | `lx_camera_ros/FrameRate` | 진단 | 각 스트림 FPS + 디바이스 온도 |

> 본 프로젝트에서는 **`LxCamera_Cloud`** (포인트클라우드)만 사용하여 cloud_merge_node에서 LiDAR와 합성합니다. RGB, Depth 이미지 등 나머지 채널은 캘리브레이션 시에만 활용합니다.

## 3.3 Nav2 cmd_vel 파이프라인

```
controller_server ─┐
                   ├──→ /cmd_vel_nav ──→ velocity_smoother ──→ /cmd_vel ──→ robot_control
behavior_server  ──┘
```

- controller_server, behavior_server의 출력이 `/cmd_vel_nav`로 remapping
- velocity_smoother가 평활화 후 `/cmd_vel`로 발행
- robot_control이 `/cmd_vel` (geometry_msgs/Twist) 구독하여 모터 구동
- **Ctrl+C 시 zero velocity 자동 발행** (OnShutdown 핸들러)

### 속도 제한

| 단계 | linear.x 최대 | angular.z 최대 |
|------|--------------|----------------|
| DWB 컨트롤러 | 0.4 m/s | 0.4 rad/s |
| velocity_smoother | 0.5 m/s | 0.5 rad/s |
| omorobot 하드웨어 | 0.6 m/s | 0.5 rad/s |

조절: `nav2_params.yaml`의 DWB `max_vel_x`, `max_vel_theta` + velocity_smoother `max_velocity`

### Global Planner

- **SmacPlanner2D** (A* 그리드 탐색)
- global_costmap: `map` 프레임, elevation_mapping `/map` 사용 (static_layer + inflation_layer)
- 해상도 0.1m, `allow_unknown: true`

### Local Planner

- **DWBLocalPlanner** (Dynamic Window Approach)
- local_costmap: `odom` 프레임, 5m x 5m rolling window, 해상도 0.05m
- 센서: `/merged_cloud` (PointCloud2)
- 캐터필러 전용: `max_vel_y: 0.0`, `vy_samples: 0` (횡방향 이동 비활성화)
- critics: RotateToGoal, Oscillation, BaseObstacle, GoalAlign, PathAlign, PathDist, GoalDist

## 3.4 TF Tree

```
map ──(static identity)──→ camera_init ──(FAST-LIO dynamic)──→ body (IMU)
 │                                                               │
 └──(static identity)──→ odom                                    ├── base_scan (Rz(-90°))
                                                                 │
                                                                 └── base_link (Rz(-90°) + offset)
                                                                       │
                                                                       ├── base_footprint (-0.1005m z)
                                                                       ├── wheel_left_link
                                                                       └── wheel_right_link
```

| TF | 발행자 | 타입 | 설명 |
|----|--------|------|------|
| `map → camera_init` | map_odom_bridge | static | Identity. FAST-LIO 원점 = map 원점 |
| `map → odom` | map_odom_bridge | static | Identity. Nav2 local_costmap용 |
| `camera_init → body` | FAST-LIO | dynamic (~10Hz) | SLAM 결과 (로봇 자세) |
| `body → base_scan` | URDF | static | Rz(-90°). LiDAR 프레임 |
| `body → base_link` | URDF | static | Rz(-90°) + (0, 0.335, -0.5295) |
| `base_link → base_footprint` | URDF | static | (0, 0, -0.1005) |

**odom → base_footprint TF는 비활성화.** Caterpillar Robot은 Track Slip으로 wheel odometry가 부정확하기 때문에, FAST-LIO가 유일한 localization 소스이다.

## 3.5 타임스탬프 전략

### 문제

PaceCat M300은 PTP 시간 동기화 미설정 시 센서 부팅 후 경과 시간(~4850초)을 타임스탬프로 사용합니다. ROS 2의 TF2는 Unix epoch 시간(~1.77 x 10^9초) 기반 버퍼를 사용하므로, 센서 시간으로 TF lookup 시 약 17억 초 차이로 인해 변환을 찾을 수 없습니다.

```
센서 타임스탬프로 TF lookup 시:
  TF 버퍼: camera_init → body @ t=1772116800s (epoch)
  Nav2 요청: "t=4850s의 변환을 찾아줘"
  → 버퍼에 해당 시각 없음 → 실패
```

### 해결

PaceCat 드라이버에서 `data->timestamp` 대신 `rclcpp::Clock::now()` (epoch)를 사용합니다.
IMU, PointCloud, CustomMsg 세 출력 모두 동일하게 epoch으로 전환하여,
FAST-LIO 내부 IMU-LiDAR 동기화는 동일한 시간 도메인에서 동작합니다.
포인트별 `offset_time`(스캔 내 상대 시간)은 하드웨어 값을 유지하므로 모션 보정에 영향 없습니다.

```
변경 전: 센서 → data->timestamp(4850s) → FAST-LIO → TF(4850s)    → Nav2 실패
변경 후: 센서 → clock->now()(epoch)     → FAST-LIO → TF(epoch)   → Nav2 성공
```

## 3.6 주요 코드 상세

### cloud_merge_node.cpp — 포인트클라우드 합성

PaceCat LiDAR와 LX Camera(ToF)의 포인트클라우드를 하나의 `/merged_cloud`로 합칩니다.

**동작:**
1. `/pointcloud` (PaceCat)와 `/lx_camera_node/LxCamera_Cloud` (LX Camera) 구독
2. LX Camera 포인트를 TF로 `lx_camera_link → base_scan` 좌표 변환
3. LX Camera 포인트를 VoxelGrid 다운샘플링 (기본 0.03m)
4. PaceCat 수신 시(~10Hz), LX Camera 포인트와 합쳐서 발행
5. `z_max_from_footprint` 이상 높이의 포인트 필터링

PaceCat M300은 -10도 까지만 스캔하기 때문에 바닥면을 파악할 수 없습니다. LX Camera의 3D ToF 포인트를 합성하면 바닥 정보가 보강되어 SLAM 품질이 향상됩니다.

| 파라미터 | 기본값 | 설명 |
|---------|--------|------|
| `output_frame` | `base_scan` | 출력 좌표 프레임 |
| `lx_voxel_size` | `0.03` | LX Camera 다운샘플링 (m) |
| `z_max_from_footprint` | `2.0` | 최대 높이 필터 (m) |

### laserMapping.cpp — FAST-LIO2 SLAM

**동작:**
1. `/merged_cloud`와 `/imu` 구독
2. IMU로 상태 예측 (Iterated Extended Kalman Filter)
3. LiDAR 포인트를 ikd-Tree에 등록하며 맵 업데이트
4. `/Odometry`, `/path`, TF(`camera_init → body`) 발행

| 설정 (pacecat.yaml) | 값 | 설명 |
|---------------------|-----|------|
| `lid_topic` | `/merged_cloud` | 입력 포인트클라우드 |
| `imu_topic` | `/imu` | IMU 입력 |
| `lidar_type` | `1` | PACECAT (PointXYZI) |
| `scan_rate` | `10` | 10Hz |
| `filter_size_surf` | `0.5` | 서피스 필터 (m) |
| `det_range` | `50.0` | 최대 감지 거리 (m) |
| `extrinsic_R` | `[0,1,0,-1,0,0,0,0,1]` | base_scan → body (Rz(-90°)) |
| `extrinsic_T` | `[0,0,0]` | LiDAR-IMU 동일 위치 (내장 IMU) |

### elevation_mapping_node.cpp — Elevation Map

FAST-LIO 출력 `/cloud_registered`를 받아 2.5D Elevation Map과 Costmap을 생성합니다.

**파이프라인:**
```
/cloud_registered → body 근처 필터링 → z_histogram 누적 → decay(1Hz)
    → 지면/장애물 분류 → footprint clear → speckle filter
    → gradient check(PCA) → hole filling → BFS costmap(inflation)
```

- **z_histogram:** 5cm 단위 높이별 히트 카운트, `min_valid_points` 이하는 노이즈로 무시
- **Histogram Decay:** 1Hz로 카운트 반감 → 동적 장애물 2~3초 내 소멸
- **Body 필터링:** `robot_radius` 이내 포인트 제거 (손잡이 등 자체 구조물 차폐 방지)

| 파라미터 | 기본값 | 설명 |
|---------|--------|------|
| `grid_resolution` | `0.2` | 셀 크기 (m) |
| `obstacle_height_thresh` | `0.4` | 장애물 높이 (m) |
| `max_slope_degree` | `45.0` | 최대 경사도 |
| `robot_radius` | `0.6` | 필터링/클리어 반경 (m) |
| `inflation_radius` | `0.5` | 장애물 inflation (m) |

| 출력 토픽 | 주기 | 설명 |
|----------|------|------|
| `/map` | 10Hz | Local Elevation Map |
| `/costmap` | 10Hz | Inflation Costmap |
| `/total_map` | 0.2Hz | Global Occupancy Grid Map |

### map_odom_bridge.cpp — Static TF Bridge

FAST-LIO 좌표계를 Nav2 좌표계로 연결하는 static TF를 발행합니다.
- `map → camera_init` (identity): FAST-LIO 원점 = map 원점
- `map → odom` (identity): Nav2 local_costmap의 global_frame

mapping.launch.py에서 FAST-LIO와 함께 자동 실행됩니다.

### PaceCat M300 드라이버 (driver.cpp)

**타임스탬프:** `clock->now()` (epoch) 사용. PTP 미설정 환경에서 Nav2 TF 호환성 확보.

| 발행 토픽 | 타입 | 설명 |
|----------|------|------|
| `/pointcloud` | PointCloud2 | x, y, z, intensity, tag, line, timestamp |
| `/imu` | sensor_msgs/Imu | 내장 IMU (가속도, 각속도) |
| `/custommsg` | CustomMsg | PaceCat 전용 포맷 |

### robot_control.py — 모터 제어

| 항목 | 값 |
|------|-----|
| 구독 | `/cmd_vel` (geometry_msgs/Twist) |
| 발행 | `/odom`, `/joint_states` |
| 바퀴 간격 | 0.555m |
| 최대 선속도 | 0.6 m/s |
| 최대 각속도 | 0.5 rad/s |
| odom→base_footprint TF | 비활성화 (FAST-LIO 사용) |

## 3.7 Package Structure

```
donkibot_ws/
├── omorobot/                              # 로봇 기본 패키지
│   ├── omorobot_bringup/                  #   통합 launch (모터 + URDF TF)
│   ├── omorobot_description/              #   URDF, mesh (DONKEYBOTI)
│   ├── omorobot_robot/                    #   모터 제어, odometry
│   └── omorobot_teleop/                   #   키보드/조이스틱 원격 조작
│
├── src/
│   ├── m300/M300-ROS2/                    # PaceCat M300 LiDAR 드라이버
│   │   └── pacecat_m300_driver/
│   │
│   ├── CameraSDK/                         # LX Camera (MRDVS S10) 드라이버
│   │   └── .../lx_camera_ros/
│   │
│   └── FAST_LIO_ROS2/                     # FAST-LIO2 SLAM + 커스텀 노드
│       ├── config/
│       │   ├── pacecat.yaml               #   SLAM 설정
│       │   └── nav2_params.yaml           #   Nav2 설정
│       ├── launch/
│       │   ├── mapping.launch.py          #   FAST-LIO + TF bridge
│       │   ├── cloud_merge.launch.py      #   포인트클라우드 합성
│       │   ├── fastlio_elevation.launch.py#   Elevation Map
│       │   └── nav2.launch.py             #   Nav2 자율주행
│       └── src/
│           ├── laserMapping.cpp
│           ├── cloud_merge_node.cpp
│           ├── elevation_mapping_node.cpp
│           └── map_odom_bridge.cpp
│
└── scripts/                               # Launch & stop shell scripts
```

## 3.8 Topic 전체 목록

### 센서
```
/pointcloud                         ← PaceCat LiDAR (base_scan, epoch)
/imu                                ← PaceCat 내장 IMU (epoch)
/lx_camera_node/LxCamera_Cloud      ← LX Camera ToF
```

### SLAM 처리
```
/merged_cloud                       ← cloud_merge_node 합성 결과
/cloud_registered                   ← FAST-LIO (camera_init frame)
/cloud_registered_body              ← FAST-LIO (body frame)
/Odometry                           ← FAST-LIO 자세 추정
/path                               ← FAST-LIO 이동 궤적
```

### Elevation Map
```
/map                                ← Local Elevation Map (10Hz)
/costmap                            ← Inflation Costmap (10Hz)
/total_map                          ← Global Occupancy Grid Map (0.2Hz)
/elevation_points                   ← 시각화 포인트클라우드
```

### Nav2
```
/cmd_vel_nav                        ← controller/behavior 출력
/cmd_vel                            ← velocity_smoother → 모터
/local_costmap/costmap_raw          ← 5m x 5m rolling window
/global_costmap/costmap_raw         ← elevation /map 기반
```

## 3.9 Calibration (LiDAR <-> Camera)

LiDAR → Camera 변환 행렬:
```
R = [ 0  1  0]    t = [-0.0141]
    [ 0  0 -1]        [-0.1272]
    [-1  0  0]        [-0.0080]
```
