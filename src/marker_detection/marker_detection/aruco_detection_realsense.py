import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Pose
from cv_bridge import CvBridge

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

class ArucoDetectorNode_Realsense(Node):
    def __init__(self):
        super().__init__('aruco_detector_node_realsense')
        self.bridge = CvBridge()

        # 카메라 파라미터 저장
        self.camera_matrix = None
        self.dist_coeffs = None

        # 아루코 설정
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create()
        self.marker_length = 0.06 # m
        # 추종할 마커 ID
        self.target_id = 0

        # Subscriber
        self.image_sub = self.create_subscription(Image, 'camera/camera/color/image_raw', self.image_callback, qos_profile_sensor_data, 10)
        self.cam_info_sub = self.create_subscription(CameraInfo, 'camera/camera/color/camera_info', self.camera_info_callback, qos_profile_sensor_data, 10)

        # Publisher
        self.image_pub = self.create_publisher(Image, 'aruco/image', 10)
        self.pose_pub = self.create_publisher(Pose, '/aruco/poses', 10)

        self.get_logger().info('ArucoDetectorNode start ~~ (Realsense)')

    def camera_info_callback(self, msg): # CameraInfo를 받으면 실행되는 callback 함수
        if self.camera_matrix is None:
            K = np.array(msg.k).reshape(3, 3)
            D = np.array(msg.d, dtype=np.float64)
            self.camera_matrix = K
            self.dist_coeffs = D
            self.get_logger().info('CameraInfo OK ~~')

    def image_callback(self, msg):

        # 카메라 내부 파라미터 수신 확인
        if self.camera_matrix is None or self.dist_coeffs is None:
            return

        # ROS Image -> OpenCV Image
        frame = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # 아루코 마커 검출
        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray,
            self.aruco_dict,
            parameters=self.aruco_params
        )

        if ids is not None and len(ids) > 0:

            # 검출된 마커의 경계 표시
            cv2.aruco.drawDetectedMarkers(
                frame, corners, ids
            )

            # 목표 마커 위치 및 자세 추정
            result = self.my_estimatePoseSingleMarkers(
                corners, ids
            )

            # 자세 추정에 성공한 경우에만 실행
            if result is not None:

                rvec, tvec, quaternion = result

                # 마커 좌표축 표시
                cv2.drawFrameAxes(
                    frame,
                    self.camera_matrix,
                    self.dist_coeffs,
                    rvec,
                    tvec,
                    self.marker_length * 0.5
                )

                tvec = tvec.flatten()

                # Pose 메시지 생성
                pose_msg = Pose()

                pose_msg.position.x = float(tvec[0])
                pose_msg.position.y = float(tvec[1])
                pose_msg.position.z = float(tvec[2])

                pose_msg.orientation.x = float(quaternion[0])
                pose_msg.orientation.y = float(quaternion[1])
                pose_msg.orientation.z = float(quaternion[2])
                pose_msg.orientation.w = float(quaternion[3])

                # 마커 위치 및 자세 발행
                self.pose_pub.publish(pose_msg)

        # OpenCV Image -> ROS Image
        out_msg = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )

        out_msg.header = msg.header

        # 결과 영상 발행
        self.image_pub.publish(out_msg)

    def my_estimatePoseSingleMarkers(self, corners, ids):

        # 마커의 실제 3차원 좌표
        object_points = np.array([
            [-self.marker_length / 2,  self.marker_length / 2, 0],
            [ self.marker_length / 2,  self.marker_length / 2, 0],
            [ self.marker_length / 2, -self.marker_length / 2, 0],
            [-self.marker_length / 2, -self.marker_length / 2, 0]
        ], dtype=np.float32)

        if ids is not None:
            for i in range(len(ids)):

                # 목표 마커 ID 확인
                if int(ids[i][0]) != self.target_id:
                    continue

                corner = corners[i][0]

                # 마커 위치 및 자세 추정
                success, rvec, tvec = cv2.solvePnP(
                    object_points,
                    corner,
                    self.camera_matrix,
                    self.dist_coeffs
                )

                # 자세 추정 실패 시 건너뛰기
                if not success:
                    continue

                # 계산 결과 유효성 확인
                if not np.all(np.isfinite(rvec)):
                    continue

                if not np.all(np.isfinite(tvec)):
                    continue

                # 카메라 뒤쪽으로 추정된 결과 제외
                if tvec.flatten()[2] <= 0:
                    continue

                # 회전벡터를 Quaternion으로 변환
                R = Rotation.from_rotvec(rvec.flatten())
                quaternion = R.as_quat()

                return rvec, tvec, quaternion

        # 유효한 목표 마커가 없을 경우
        return None


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode_Realsense()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

