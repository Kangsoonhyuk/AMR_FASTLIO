#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import sensor_msgs_py.point_cloud2 as pc2
import cv2
from cv_bridge import CvBridge
import numpy as np
import tf2_ros
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud

class LidarCameraProjection(Node):
    def __init__(self):
        super().__init__('lidar_camera_projection_node')
        self.bridge = CvBridge()

        # --- Calibration Data ---
        # Intrinsic Matrix (RGB) - Updated from lx_camera log
        self.K = np.array([
            [418.338, 0, 660.554],
            [0, 418.187, 549.246],
            [0, 0, 1]
        ], dtype=np.float64)
        
        self.D = np.array([0, 0, 0, 0, 0], dtype=np.float64)

        # TF Buffer & Listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Target Frame (RGB Camera Optical Frame)
        self.target_frame = "mrdvs_rgb"
        
        self.max_dist = 6.0 # Color mapping max distance (In meters)

        self.latest_pc = None
        
        # QoS 설정: 센서 데이터 수신을 위해 표준 프로파일 사용
        from rclpy.qos import qos_profile_sensor_data
        
        self.lidar_sub = self.create_subscription(PointCloud2, '/lx_camera_node/LxCamera_Cloud', self.lidar_callback, qos_profile_sensor_data)
        self.image_sub = self.create_subscription(Image, '/lx_camera_node/LxCamera_Rgb', self.image_callback, qos_profile_sensor_data)
        self.pub_projected = self.create_publisher(Image, '/projected_image', 10)

        self.get_logger().info('LiDAR-Camera Projection Optimized Node Started.')
        self.get_logger().info('Mode: Sensors are subscribed with qos_profile_sensor_data.')

    def lidar_callback(self, msg):
        # self.get_logger().info('Received LiDAR msg!')
        self.latest_pc = msg

    def image_callback(self, image_msg):
        # self.get_logger().info('Received Image msg!')
        if self.latest_pc is None:
            # self.get_logger().warn('Waiting for first LiDAR message...')
            return
        
        self.process_projection(image_msg, self.latest_pc)

    def process_projection(self, image_msg, pc_msg):
        try:
            # 1. TF 변환 (Source Frame -> RGB Camera Frame)
            try:
                # lookup_transform(target, source, time)
                # 시간이 맞지 않을 수 있으므로 최신 변환(Time(0))을 가져오거나, 메시지 시간 사용
                # 여기서는 최신 변환 사용 (실시간성 우선)
                trans = self.tf_buffer.lookup_transform(self.target_frame, pc_msg.header.frame_id, rclpy.time.Time())
            except tf2_ros.TransformException as ex:
                self.get_logger().warn(f'Could not transform {pc_msg.header.frame_id} to {self.target_frame}: {ex}')
                return

            # PointCloud2를 타겟 프레임으로 변환
            pc_msg_transformed = do_transform_cloud(pc_msg, trans)

            # 2. 이미지 변환
            cv_image = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
            h, w = cv_image.shape[:2]

            # 3. 포인트클라우드 -> NumPy 변환 및 OpenCV 호환성 확보
            # 이제 좌표계는 이미 RGB Camera 기준임 (X: Right, Y: Down, Z: Forward)
            raw_xyz = pc2.read_points_numpy(pc_msg_transformed, skip_nans=True, field_names=("x", "y", "z"))
            if raw_xyz.shape[0] == 0: return

            xyz = np.array(raw_xyz, dtype=np.float32).copy().reshape(-1, 3)

            # 4. 투영 (3D -> 2D)
            # 회전/이동은 이미 TF로 적용되었으므로, Project에는 Identity(rvec=0, t=0) 사용
            rvec_zero = np.zeros((3, 1), dtype=np.float64)
            tvec_zero = np.zeros((3, 1), dtype=np.float64)
            
            img_pts, _ = cv2.projectPoints(xyz, rvec_zero, tvec_zero, self.K, self.D)
            img_pts = img_pts.reshape(-1, 2)

            # 5. 필터링 및 그리기
            # 카메라 좌표계로 변환된 상태이므로 Z > 0 이면 앞쪽
            mask = (img_pts[:, 0] >= 0) & (img_pts[:, 0] < w) & \
                   (img_pts[:, 1] >= 0) & (img_pts[:, 1] < h) & \
                   (xyz[:, 2] > 0)

            valid_pts = img_pts[mask]
            # 색상 매핑용 거리 (Z값이 거리임)
            valid_dists = xyz[mask][:, 2]

            # 점 개수 제한 (성능 최적화)
            if len(valid_pts) > 5000:
                indices = np.random.choice(len(valid_pts), 5000, replace=False)
                valid_pts = valid_pts[indices]
                valid_dists = valid_dists[indices]

            # 그리기
            for i in range(len(valid_pts)):
                pt = (int(valid_pts[i][0]), int(valid_pts[i][1]))
                d = valid_dists[i]

                # 거리별 색상 (HSV)
                # 0m = 300 (Purple), self.max_dist = 0 (Red)
                d = min(d, self.max_dist)
                hue = 300 - (d / self.max_dist) * 300
                
                # HSV to RGB (간단 구현)
                c = 1.0 # Chroma (채도 100%, 명도 100% 가정)
                x = c * (1 - abs((hue / 60.0) % 2 - 1))
                m = 0.0

                if 0 <= hue < 60:
                    r, g, b = c, x, 0
                elif 60 <= hue < 120:
                    r, g, b = x, c, 0
                elif 120 <= hue < 180:
                    r, g, b = 0, c, x
                elif 180 <= hue < 240:
                    r, g, b = 0, x, c
                elif 240 <= hue < 300:
                    r, g, b = x, 0, c
                else: # 300 ~ 360
                    r, g, b = c, 0, x

                color = (int((b+m)*255), int((g+m)*255), int((r+m)*255)) # BGR
                cv2.circle(cv_image, pt, 2, color, -1)

            # 6. 발행
            out_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
            out_msg.header = image_msg.header  # 이미지 헤더 그대로 사용 (mrdvs_rgb)
            self.pub_projected.publish(out_msg)

        except Exception as e:
            self.get_logger().error(f'Projection Error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = LidarCameraProjection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Crashed with error: {e}")
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
