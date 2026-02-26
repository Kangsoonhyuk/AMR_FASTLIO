#!/bin/bash

# 센서만 실행 (녹화 안 함)
# 로컬 RViz 시각화용

WORKSPACE="/home/ubuntu/donkibot_ws"
source $WORKSPACE/install/setup.bash

echo "센서만 실행 중..."

# 라이다
ros2 launch pacecat_m300_driver LDS-M300-E.launch > /dev/null 2>&1 &
sleep 3

# 카메라
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false > /dev/null 2>&1 &
sleep 3

# DONKIBOT
#ros2 launch omorobot_bringup bringup_launch.py
#sleep 3

echo "실행 완료! (Ctrl+C로 종료)"
ros2 topic list

# 종료 대기
wait

: << 'COMMEND'

전체 launch
ros2 launch omorobot_bringup bringup_launch.py 
ros2 launch pacecat_m300_driver LDS-M300-E.launch
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false
ros2 launch fast_lio cloud_merge.launch.py 

ros2 launch fast_lio mapping.launch.py 
ros2 launch fast_lio fastlio_elevation.launch.py 

Nav2와 함께:
ros2 launch fast_lio mapping.launch.py publish_tf:=false
ros2 launch fast_lio fastlio_elevation.launch.py map_frame:=map
ros2 launch fast_lio nav2.launch.py
