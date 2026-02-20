# Qualcomm System Configuration Manual

이 문서는 Qualcomm Dragonwing IQ-9075 (RB5) 기반의 Donkibot 시스템 설정을 위한 매뉴얼입니다.
시스템 재설정이나 디버깅 시 **이 문서를 기준으로** 환경을 점검하십시오.

## 1. System Overview
- **Host Device**: Qualcomm Dragonwing IQ-9075
- **OS**: Ubuntu 24.04 LTS (Noble Numbat)
- **Middleware**: ROS 2 Jazzy Jalisco
- **Robot Platform**: Donkibot (AMR)

## 2. Hardware Specifications

### 2.1. Sensors
| Device | Model | Connection Details |
|---|---|---|
| **Camera** | MRDVS S10 Ultra | **Ethernet** <br> - IP: `192.168.30.82` (Default) |
| **LiDAR** | Pacecat_LDS-M300 | **Ethernet** <br> - LiDAR IP: `192.168.1.103` (Port 6545) <br> - Host IP: `192.168.1.5` (Subnet `/24`) |

### 2.2. Actuators
- **Motor Controller**: Custom Driver via Serial
  - Port: `/dev/ttyUSB0`
  - Baudrate: `115200`
  - Protocol: ASCII (`$cVW,v,w`)
  - **Note**: DTR/RTS signals MUST be disabled to prevent MCU reset.

## 3. Calibration Data (LiDAR ↔ Camera)

### 3.1. Extrinsic Parameters (LiDAR to Camera)
Transformation matrix to project LiDAR points into the Camera coordinate system.

**Rotation Matrix (R):**
```
 0  1  0
 0  0 -1
-1  0  0
```

**Translation Vector (t):**
```
-0.0141304
-0.127174
-0.00804348
```

**JSON Format (for configuration):**
```json
"Extrinsic": [
  [0, 1, 0, -0.0141304],
  [0, 0, -1, -0.127174],
  [-1, 0, 0, -0.00804348],
  [0, 0, 0, 1]
]
```

### 3.2. Intrinsic Parameters (Camera)
Internal camera parameters for projection.

**Camera Matrix (K):**
```
416.257    0    660.554
   0    418.187 549.246
   0       0       1
```

**Distortion Coefficients (D):**
```
[0, 0, 0, 0, 0]
```

**JSON Format:**
```json
"Intrinsic": [
  [416.257, 0, 660.554],
  [0, 418.187, 549.246],
  [0, 0, 1]
],
"Distortion": [0, 0, 0, 0, 0]
```

## 4. Key Software Components

### 4.1. Launch Commands
- **Camera Driver**:
  ```bash
  ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false
  ```
- **Robot Bringup**:
  ```bash
  ros2 launch omorobot_bringup bringup_launch.py
  ```

### 4.2. Tool Scripts
- **LiDAR Projection (`lidar_projection.py`)**:
  - Projects `LxCamera_Cloud` (ToF) onto RGB image.
  - Uses `tf2_ros` for dynamic transformation.
  - Visualization: Purple (0m) -> Red (6m).
  
- **Motor Test (`test_motor_serial.py`)**:
  - Direct serial interface test.
  - Handles DTR/RTS disabling for safe connection.

## 5. Network Configuration Guide
1. **Camera Network**: Ensure host is on `192.168.30.x` subnet (or modify launch file `ip` param).
2. **LiDAR Network**: Configure host ethernet interface to static IP `192.168.1.5` with netmask `255.255.255.0`.
