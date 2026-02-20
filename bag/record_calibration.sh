#!/bin/bash

# 캘리브레이션용 bag 녹화
# 사용법: ./record_calibration.sh [bag_이름]

WORKSPACE="/home/ubuntu/donkibot_ws"
BAG_DIR="$WORKSPACE/bag"

source $WORKSPACE/install/setup.bash

# Humble 호환 metadata로 변환하는 함수
convert_metadata_to_humble() {
    local metadata_file="$BAG_PATH/metadata.yaml"
    
    if [ ! -f "$metadata_file" ]; then
        echo "경고: metadata.yaml을 찾을 수 없습니다."
        return
    fi
    
    echo ""
    echo "Humble 호환 형식으로 변환 중..."
    
    # 백업
    cp "$metadata_file" "$metadata_file.jazzy_backup"
    
    # type_description_hash 줄 제거
    sed -i '/type_description_hash:/d' "$metadata_file"
    
    # version 9 → 5로 변경
    sed -i 's/version: 9/version: 5/' "$metadata_file"
    
    # ros_distro jazzy → humble로 변경
    sed -i 's/ros_distro: jazzy/ros_distro: humble/' "$metadata_file"
    
    # offered_qos_profiles 복잡한 내용 간소화
    sed -i '/offered_qos_profiles:/,/avoid_ros_namespace_conventions: false/c\        offered_qos_profiles: ""' "$metadata_file"
    
    echo "✓ Humble 호환 변환 완료!"
    echo "  - type_description_hash 제거"
    echo "  - version: 5"
    echo "  - ros_distro: humble"
    echo "  - 원본: ${metadata_file}.jazzy_backup"
}

BAG_NAME=${1:-"calibration_$(date +%Y%m%d_%H%M%S)"}
BAG_PATH="$BAG_DIR/$BAG_NAME"

echo "================================"
echo "캘리브레이션 bag 녹화"
echo "================================"
echo "저장: $BAG_PATH"
echo "토픽: /pointcloud, /imu, /LxCamera_Rgb"
echo "================================"

# 라이다 실행
echo "[1/2] 라이다 실행..."
ros2 launch pacecat_m300_driver LDS-M300-E.launch > /dev/null 2>&1 &
LIDAR_PID=$!
sleep 3

# 카메라 실행
echo "[2/2] 카메라 실행..."
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false > /dev/null 2>&1 &
CAMERA_PID=$!
sleep 3

# 토픽 확인
ros2 topic list

echo ""
echo "================================"
echo "캘리브레이션 녹화 시작!"
echo "================================"
echo "권장: 1-2분 녹화"
echo "체커보드를 다양한 각도/거리에서 촬영"
echo "Ctrl+C로 중지"
echo "================================"

# 캘리브레이션용 토픽만 녹화 (sqlite3 형식 - Humble 호환)
ros2 bag record -o $BAG_PATH \
  --storage sqlite3 \
  /pointcloud \
  /imu \
  /lx_camera_node/LxCamera_Rgb &

BAG_PID=$!

trap 'echo ""; echo "녹화 종료..."; kill $BAG_PID $LIDAR_PID $CAMERA_PID 2>/dev/null; wait; convert_metadata_to_humble; echo "완료: $BAG_PATH"; exit' SIGINT

wait $BAG_PID

# Humble 호환 metadata로 변환
convert_metadata_to_humble
