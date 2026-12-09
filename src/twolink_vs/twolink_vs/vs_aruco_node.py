import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge, CvBridgeError

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


class VisualServoArucoNode(Node):
    def __init__(self):
        super().__init__('vs_aruco_node')
        self.bridge = CvBridge()

        # 파라미터 선언 (실행 시 --ros-args -p 로 변경 가능)
        self.declare_parameter('marker_length', 0.06)    # 마커 한 변 길이 (m)
        self.declare_parameter('target_id', 0)           # 추종할 마커 ID (-1이면 아무 마커나 추종)
        self.declare_parameter('ema_alpha', 0.6)        # 0~1: 작을수록 부드럽고, 클수록 반응 빠름
        self.declare_parameter('target_distance', 0.35)  # 목표 유지 거리 (m, 화면 표시용)

        self.declare_parameter('debug_fps', 30.0)  # 화면 출력만 제한, 인식에는 영향 없음
        self.debug_fps = self.get_parameter('debug_fps').value
        self.next_debug = 0.0

        self.marker_length = self.get_parameter('marker_length').value
        self.target_id = self.get_parameter('target_id').value
        self.alpha = self.get_parameter('ema_alpha').value
        self.target_distance = self.get_parameter('target_distance').value

        self.camera_matrix = None
        self.dist_coeffs = None
        self.filtered_tvec = None

        # OpenCV 버전에 따른 ArUco 파라미터 호환 처리
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        try:
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        except AttributeError:
            self.aruco_params = cv2.aruco.DetectorParameters()

        # 기존 검출 파라미터 유지, 코너 정밀화만 추가
        if hasattr(cv2.aruco, 'CORNER_REFINE_SUBPIX'):
            self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        # 신/구 OpenCV API 지원
        self.detector = (cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
                         if hasattr(cv2.aruco, 'ArucoDetector') else None)

        # 최신 프레임 1장만 유지하여 영상 버벅임/지연 방지
        latest_sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )
        latest_pub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # RealSense 토픽 구독
        self.image_sub = self.create_subscription(
            Image, '/camera/camera/color/image_raw', self.image_callback, latest_sub_qos
        )
        self.cam_info_sub = self.create_subscription(
            CameraInfo, '/camera/camera/color/camera_info', self.camera_info_callback, 10
        )

        # 텀프로젝트 전용 토픽 발행
        self.pose_pub = self.create_publisher(PoseStamped, '/vs/aruco_pose', 1)
        self.image_pub = self.create_publisher(Image, '/vs/debug_image', latest_pub_qos)

        self.get_logger().info(
            f'vs_aruco_node started (DICT_4X4_50, length={self.marker_length}m, target_id={self.target_id})'
        )

    def camera_info_callback(self, msg: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d, dtype=np.float64)
            self.get_logger().info('CameraInfo received.')

    def image_callback(self, msg: Image):
        if self.camera_matrix is None or self.dist_coeffs is None:
            return

        # 실제 영상/변환 오류가 발생한 프레임만 건너뛰고 다음 프레임을 처리.
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if self.detector is not None:
                corners, ids, _ = self.detector.detectMarkers(gray)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(
                    gray, self.aruco_dict, parameters=self.aruco_params
                )
        except (CvBridgeError, cv2.error):
            self.filtered_tvec = None
            return

        detected = False
        if ids is not None and len(ids) > 0:
            ids_flat = ids.flatten()
            idx = None
            if self.target_id < 0:
                idx = 0
            else:
                matches = np.where(ids_flat == self.target_id)[0]
                if len(matches) > 0:
                    idx = int(matches[0])

            if idx is not None:
                corner = corners[idx][0]
                rvec, tvec, quat = self.estimate_pose(corner)
                if rvec is not None:
                    detected = True
                    tvec_flat = tvec.flatten()

                    # EMA 저역통과 필터 적용
                    # 원본과 동일: 미검출 후 첫 관측은 새 실측값으로 시작.
                    if self.filtered_tvec is None:
                        self.filtered_tvec = tvec_flat
                    else:
                        self.filtered_tvec = (
                            self.alpha * tvec_flat + (1.0 - self.alpha) * self.filtered_tvec
                        )

                    # PoseStamped 발행 (camera_color_optical_frame 기준)
                    pose_msg = PoseStamped()
                    pose_msg.header = msg.header
                    pose_msg.pose.position.x = float(self.filtered_tvec[0])
                    pose_msg.pose.position.y = float(self.filtered_tvec[1])
                    pose_msg.pose.position.z = float(self.filtered_tvec[2])
                    pose_msg.pose.orientation.x = float(quat[0])
                    pose_msg.pose.orientation.y = float(quat[1])
                    pose_msg.pose.orientation.z = float(quat[2])
                    pose_msg.pose.orientation.w = float(quat[3])
                    self.pose_pub.publish(pose_msg)

        # 원본의 미검출 시 EMA 초기화 복원. 화면 출력 여부와 무관.
        if not detected:
            self.filtered_tvec = None

        # 발행 이후 화면 처리. 화면 출력 속도는 마커 검출과 독립.
        now = time.monotonic()
        if self.image_pub.get_subscription_count() == 0 or self.debug_fps <= 0:
            return
        if now < self.next_debug:
            return
        period = 1.0 / self.debug_fps
        self.next_debug = max(self.next_debug + period, now)
        if self.next_debug <= now:
            self.next_debug = now + period
        try:
            frame = frame.copy()
            h, w = frame.shape[:2]
            cx, cy = w // 2, h // 2
            cv2.line(frame, (cx - 20, cy), (cx + 20, cy), (0, 255, 255), 1)
            cv2.line(frame, (cx, cy - 20), (cx, cy + 20), (0, 255, 255), 1)
            if detected:
                cv2.aruco.drawDetectedMarkers(
                    frame, [corners[idx]], np.array([[ids_flat[idx]]], dtype=np.int32)
                )
                cv2.drawFrameAxes(
                    frame, self.camera_matrix, self.dist_coeffs,
                    rvec, tvec, self.marker_length * 0.7, 3
                )
                err_x = self.filtered_tvec[0]
                err_z = self.filtered_tvec[2] - self.target_distance
                aligned = abs(err_x) < 0.02 and abs(err_z) < 0.02
                status = 'LOCKED' if aligned else 'TRACKING'
                color = (0, 255, 0) if aligned else (0, 165, 255)
                cv2.putText(frame, f'ID:{ids_flat[idx]} | {status}',
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
                cv2.putText(frame,
                            f'X:{self.filtered_tvec[0]:+.3f}m  Z:{self.filtered_tvec[2]:.3f}m (errZ:{err_z:+.3f}m)',
                            (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
            else:
                # 원본과 동일: 미검출 시 새 위치를 발행하지 않음.
                cv2.putText(frame, 'SEARCHING MARKER...',
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            out_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            out_msg.header = msg.header
            self.image_pub.publish(out_msg)
        except (CvBridgeError, cv2.error):
            # 화면 그리기 실패가 이미 발행된 위치/추종에 영향을 주지 않음.
            pass

    def estimate_pose(self, corner):
        half = self.marker_length / 2.0
        object_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float32)

        try:
            success, rvec, tvec = cv2.solvePnP(
                object_points, corner, self.camera_matrix, self.dist_coeffs
            )
        except cv2.error:
            return None, None, None
        if not success or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            return None, None, None

        quat = Rotation.from_rotvec(rvec.flatten()).as_quat()  # xyzw
        return rvec, tvec, quat


def main(args=None):
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = VisualServoArucoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
