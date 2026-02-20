#!/bin/bash

# 모든 센서 및 녹화 프로세스 종료

echo "센서 및 녹화 종료 중..."

pkill -f "pacecat_m300_driver"
pkill -f "lx_camera_ros"
pkill -f "ros2 bag record"

sleep 1
echo "종료 완료!"
