#!/bin/bash

# 프로젝션 결과 및 RGB bag 녹화
# 사용법: ./record_projection.sh [bag_이름]

WORKSPACE="/home/ubuntu/donkibot_ws"
BAG_DIR="$WORKSPACE/bag"

source $WORKSPACE/install/setup.bash

# Humble 호환 metadata로 변환하는 함수 (record_calibration.sh 참조)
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
}

BAG_NAME=${1:-"projection_$(date +%Y%m%d_%H%M%S)"}
BAG_PATH="$BAG_DIR/$BAG_NAME"

echo "================================"
echo "프로젝션 bag 녹화"
echo "================================"
echo "저장: $BAG_PATH"
echo "토픽: /projected_image, /lx_camera_node/LxCamera_Rgb"
echo "================================"

# 1. 라이다 실행
echo "[1/3] 라이다 실행..."
ros2 launch pacecat_m300_driver LDS-M300-E.launch > /dev/null 2>&1 &
LIDAR_PID=$!
sleep 2

# 2. 카메라 실행
echo "[2/3] 카메라 실행..."
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false > /dev/null 2>&1 &
CAMERA_PID=$!
sleep 5

# 3. 프로젝션 노드 실행
echo "[3/3] 프로젝션 알고리즘 실행 (lidar_projection.py)..."
python3 $WORKSPACE/lidar_projection.py > /dev/null 2>&1 &
PROJ_PID=$!
sleep 3

# 토픽 확인
echo "활성 토픽 확인 중..."
ros2 topic list | grep -E "projected_image|LxCamera_Rgb"

echo ""
echo "================================"
echo "녹화 시작! (Ctrl+C로 중지)"
echo "================================"

# 녹화 시작 (sqlite3 포맷, Humble 호환 메타데이터 변환을 위해)
ros2 bag record -o $BAG_PATH \
  --storage sqlite3 \
  /projected_image \
  /lx_camera_node/LxCamera_Rgb &

BAG_PID=$!

# 종료 트랩 설정
trap 'echo ""; echo "녹화 종료 중..."; kill $BAG_PID $PROJ_PID $CAMERA_PID $LIDAR_PID 2>/dev/null; wait; convert_metadata_to_humble; echo "완료: $BAG_PATH"; exit' SIGINT

wait $BAG_PID

# Humble 호환 metadata로 변환 (정상 종료 시)
convert_metadata_to_humble
