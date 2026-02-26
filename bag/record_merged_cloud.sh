#!/bin/bash

# 라이다 + 카메라 실행 후 /imu, /merged_cloud 녹화
# 사용법: ./record_merged_cloud.sh [bag_이름]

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

BAG_NAME=${1:-"merged_cloud_$(date +%Y%m%d_%H%M%S)"}
BAG_PATH="$BAG_DIR/$BAG_NAME"

echo "================================"
echo "Merged Cloud bag 녹화"
echo "================================"
echo "저장: $BAG_PATH"
echo "토픽: /imu, /merged_cloud"
echo "================================"

# 1. 라이다 실행
echo "[1/4] 라이다 실행..."
ros2 launch pacecat_m300_driver LDS-M300-E.launch > /dev/null 2>&1 &
LIDAR_PID=$!
sleep 3

# 2. 카메라 실행
echo "[2/4] 카메라 실행..."
ros2 launch lx_camera_ros lx_camera_ros.launch.py enable_rviz:=false > /dev/null 2>&1 &
CAMERA_PID=$!
sleep 5

# 3. Merge 노드 실행
echo "[3/4] Cloud merge 노드 실행..."
ros2 launch fast_lio cloud_merge.launch.py > /dev/null 2>&1 &
MERGE_PID=$!
sleep 3

# 4. FAST-LIO 노드 실행
echp "[4/4] FAST-LIO 노드 실행..."
ros2 launch fast_lio mapping.launch.py > /dev/null 2>&1 &
FASTLIO_PID=$!
sleep 3

# 토픽 확인
echo "활성 토픽 확인 중..."
ros2 topic list

echo ""
echo "================================"
echo "녹화 시작! (Ctrl+C로 중지)"
echo "================================"

ros2 bag record -o $BAG_PATH \
  --storage sqlite3 \
  /lx_camera_node/LxCamera_Rgb \
  /cloud_registered &

BAG_PID=$!

trap 'echo ""; echo "녹화 종료 중..."; kill $BAG_PID $FASTLIO_PID $MERGE_PID $CAMERA_PID $LIDAR_PID 2>/dev/null; wait; convert_metadata_to_humble; echo "완료: $BAG_PATH"; exit' SIGINT

wait $BAG_PID

convert_metadata_to_humble
