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

        self.camera_matrix = None
        self.dist_coeffs = None

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, params)
        else:
            self.detector = None
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.marker_length = self.declare_parameter("marker_length", 0.06).value
        self.marker_id = self.declare_parameter("marker_id", -1).value

        self.image_sub = self.create_subscription(
            Image, '/camera/camera/color/image_raw',
            self.image_callback, qos_profile_sensor_data,
        )
        self.cam_info_sub = self.create_subscription(
            CameraInfo, '/camera/camera/color/camera_info',
            self.camera_info_callback, qos_profile_sensor_data,
        )

        self.image_pub = self.create_publisher(Image, '/aruco/image', 1)
        self.pose_pub = self.create_publisher(Pose, '/aruco/pose', 1)

        self.get_logger().info('ArucoDetectorNode start ~~ (Realsense)')

    def camera_info_callback(self, msg):
        if self.camera_matrix is None:
            K = np.array(msg.k).reshape(3, 3)
            D = np.array(msg.d, dtype=np.float64)
            self.camera_matrix = K
            self.dist_coeffs = D
            self.get_logger().info('CameraInfo OK ~~')

    def image_callback(self, msg):
        if self.camera_matrix is None or self.dist_coeffs is None:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params)
        else:
            corners, ids, _ = self.detector.detectMarkers(gray)

        height, width = frame.shape[:2]
        center = (width // 2, height // 2)
        cv2.drawMarker(frame, center, (255, 160, 0))

        if ids is not None and len(ids) > 0:
            estimate = self.my_estimatePoseSingleMarkers(corners, ids)
            if estimate is None:
                self.publish_image(frame, msg.header)
                return
            rvec, tvec, quaternion = estimate

            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.marker_length * 0.5)

            tvec = tvec.flatten()       

            pose_msg = Pose()
            pose_msg.position.x = tvec[0]
            pose_msg.position.y = tvec[1]
            pose_msg.position.z = tvec[2]
            pose_msg.orientation.x = quaternion[0]
            pose_msg.orientation.y = quaternion[1]
            pose_msg.orientation.z = quaternion[2]
            pose_msg.orientation.w = quaternion[3]
            self.pose_pub.publish(pose_msg)

            projected, _ = cv2.projectPoints(
                np.zeros((1, 3)), rvec, tvec, self.camera_matrix, self.dist_coeffs)
            marker_center = tuple(np.rint(projected.ravel()).astype(int))
            cv2.line(frame, center, marker_center, (255, 160, 0), 2)
            normal_z = Rotation.from_quat(quaternion).as_matrix()[2, 2]
            tilt = np.degrees(np.arccos(np.clip(abs(normal_z), 0., 1.)))
            offset = np.linalg.norm(np.subtract(marker_center, center))
            label = f'Center {offset:.0f} px   Depth {tvec[2]:.3f} m   Tilt {tilt:.1f} deg'
            cv2.putText(frame, label, (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.56, (160, 70, 0), 2)

        self.publish_image(frame, msg.header)

    def publish_image(self, frame, header):
        if self.image_pub.get_subscription_count() == 0:
            return
        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out_msg.header = header
        self.image_pub.publish(out_msg)

    def my_estimatePoseSingleMarkers(self, corners, ids):
        object_points = np.array([
            [-self.marker_length / 2, self.marker_length / 2, 0],
            [self.marker_length / 2, self.marker_length / 2, 0],
            [self.marker_length / 2, -self.marker_length / 2, 0],
            [-self.marker_length / 2, -self.marker_length / 2, 0]
        ], dtype=np.float32)

        if ids is not None:
            for i in range(len(ids)):
                if self.marker_id >= 0 and ids[i, 0] != self.marker_id:
                    continue
                corner = corners[i][0]

                success, rvec, tvec = cv2.solvePnP(object_points, corner, self.camera_matrix , self.dist_coeffs)

                if success:
                    quaternion = Rotation.from_rotvec(rvec.flatten()).as_quat()
                    return rvec, tvec, quaternion
        return None

def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode_Realsense()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()

