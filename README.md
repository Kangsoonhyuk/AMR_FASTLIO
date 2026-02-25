# Donkibot Workspace

Donkibot AMR(Autonomous Mobile Robot) 프로젝트의 ROS 2 워크스페이스입니다.

## System

| 항목 | 사양 |
|------|------|
| Board | Qualcomm Dragonwing IQ-9075 (ARM) |
| OS | Ubuntu 24.04 LTS |
| ROS | ROS 2 Jazzy |

## Hardware

| 장치 | 모델 | 연결 |
|------|------|------|
| LiDAR | PaceCat LDS-M300 (단선) | Ethernet `192.168.1.103:6545` |
| Camera | MRDVS S10 Ultra (ToF + RGB) | Ethernet `192.168.30.82` |
| Motor | Serial via omorobot | `/dev/ttyUSB0` @ 115200 |
| IMU | PaceCat 내장 (LiDAR 내부) | LiDAR와 동일 |

## Package Structure

```
donkibot_ws/
├── omorobot/                          # 로봇 기본 패키지
│   ├── omorobot_bringup/              # 통합 launch (robot_control + robot_state_publisher)
│   ├── omorobot_description/          # URDF, mesh
│   └── omorobot_robot/                # 모터 제어, odometry
│
├── src/
│   ├── m300/M300-ROS2/                # PaceCat M300 드라이버
│   │   └── pacecat_m300_driver/       #   /pointcloud, /imu 발행
│   │
│   ├── CameraSDK/                     # LX Camera (MRDVS S10) 드라이버
│   │   └── .../lx_camera_ros/         #   /lx_camera_node/LxCamera_Cloud 발행
│   │
│   └── FAST_LIO_ROS2/                 # FAST-LIO2 (LiDAR-Inertial Odometry)
│       ├── config/pacecat.yaml        #   FAST_LIO 설정
│       └── src/cloud_merge_node.cpp   #   PaceCat + LX Camera 포인트클라우드 합성
│
└── bag/                               # rosbag 및 실행 스크립트
```

## Launch 순서

총 5개의 launch를 순서대로 실행합니다.

```bash
# 1. 로봇 기본 (모터 제어 + URDF TF)
ros2 launch omorobot_bringup bringup_launch.py

# 2. PaceCat LiDAR + IMU
ros2 launch pacecat_m300_driver LDS-M300-E.launch

# 3. LX Camera (ToF 포인트클라우드 + RGB)
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false

# 4. 포인트클라우드 합성 (PaceCat + LX Camera → /merged_cloud)
ros2 launch fast_lio cloud_merge.launch.py

# 5. FAST-LIO SLAM
ros2 launch fast_lio mapping.launch.py
```

## TF Tree

FAST_LIO가 `camera_init → body` TF를 발행하고, URDF가 나머지를 연결합니다.

```
camera_init → body (IMU, FAST_LIO 발행)
                ├── base_scan (LiDAR, Rz(-90°))
                └── base_link (로봇 중심, Rz(-90°) + 오프셋)
                        ├── base_footprint
                        ├── wheel_left_link
                        └── wheel_right_link
```

## Topic 구조

```
/pointcloud          ← PaceCat LiDAR (base_scan 프레임)
/imu                 ← PaceCat 내장 IMU
/lx_camera_node/LxCamera_Cloud  ← LX Camera ToF 포인트클라우드
/merged_cloud        ← cloud_merge_node 합성 결과 (base_scan 프레임)
```

## FAST_LIO 설정 요약 (pacecat.yaml)

| 항목 | 값 | 설명 |
|------|-----|------|
| lid_topic | `/merged_cloud` | PaceCat + LX Camera 합성 (`/pointcloud`으로 변경 시 단독 사용) |
| lidar_type | 1 | default_handler (5로 변경 시 pacecat_handler, per-point timestamp 지원) |
| extrinsic_R | Rz(-90°) | base_scan → body 회전 |
| extrinsic_T | [0, 0, 0] | LiDAR와 IMU 동일 위치 (내장) |

## Network 설정

LiDAR와 Camera가 별도 서브넷을 사용합니다.

| 장치 | 서브넷 | Host IP |
|------|--------|---------|
| PaceCat LiDAR | 192.168.1.x/24 | 192.168.1.5 |
| LX Camera | 192.168.30.x/24 | 자동 |

## Calibration (LiDAR ↔ Camera)

LiDAR → Camera 변환 행렬:
```
R = [ 0  1  0]    t = [-0.0141]
    [ 0  0 -1]        [-0.1272]
    [-1  0  0]        [-0.0080]
```
