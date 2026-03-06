#!/bin/bash

# 전체 자율주행 스택 실행
# bringup → LiDAR → Camera → merge → SLAM → elevation → Nav2

WORKSPACE="/home/ubuntu/donkibot_ws"
source $WORKSPACE/install/setup.bash

echo "전체 자율주행 스택 실행 중..."

# 1. 로봇 기본 (모터 제어 + URDF TF)
ros2 launch omorobot_bringup bringup_launch.py > /dev/null 2>&1 &
sleep 3

# 2. PaceCat LiDAR + IMU
ros2 launch pacecat_m300_driver LDS-M300-E.launch > /dev/null 2>&1 &
sleep 3

# 3. LX Camera (ToF 포인트클라우드)
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false > /dev/null 2>&1 &
sleep 3

# 4. 포인트클라우드 합성 (PaceCat + LX Camera → /merged_cloud)
ros2 launch fast_lio cloud_merge.launch.py > /dev/null 2>&1 &
sleep 2

# 5. FAST-LIO SLAM + TF bridge
# IMU 초기화를 위해 시작 직후 1~2초 정지 상태 유지할 것
ros2 launch fast_lio mapping.launch.py > /dev/null 2>&1 &
sleep 5

# 6. Elevation Map (Nav2용 /map 생성)
ros2 launch fast_lio fastlio_elevation.launch.py > /dev/null 2>&1 &
sleep 3

# 7. Nav2 자율주행
ros2 launch fast_lio nav2.launch.py > /dev/null 2>&1 &

echo "실행 완료! (stop_all.sh로 종료)"
ros2 topic list

# 종료 대기
wait
