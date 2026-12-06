import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from twolink_msgs.msg import CMD, XYpos

from .kinematics import camera_pose, wrap


class VirtualRobot(Node):
    def __init__(self):
        super().__init__('virtual_robot')
        self.width, self.height, self.focal = 640, 480, 480.
        self.mount = [0.10, 0., 0.]
        self.joints = np.array([0.25, -0.42])
        self.pending_command = self.joints.copy()
        self.command = self.joints.copy()
        self.start = self.get_clock().now()
        self.last_report = -1
        self.bridge = CvBridge()
        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        if hasattr(aruco, 'generateImageMarker'):
            self.marker = aruco.generateImageMarker(dictionary, 7, 180)
        else:
            self.marker = aruco.drawMarker(dictionary, 7, 180)
        self.source = np.float32([[0, 0], [179, 0], [179, 179], [0, 179]])
        self.state = self.create_publisher(XYpos, '/robot_state', 10)
        self.joint_state = self.create_publisher(JointState, '/joint_states', 10)
        prefix = '/camera/camera/color/'
        self.image = self.create_publisher(Image, prefix + 'image_raw', qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, prefix + 'camera_info', qos_profile_sensor_data)
        self.create_subscription(CMD, '/servo/command', self.receive, 1)
        self.show = self.declare_parameter('show_image', False).value
        if self.show:
            self.create_subscription(Image, '/aruco/image', self.display, qos_profile_sensor_data)
        self.plant_period = 0.01
        self.last_motion = self.get_clock().now()
        self.create_timer(self.plant_period, self.move)
        self.create_timer(0.10, self.exchange)
        self.create_timer(1. / 29.036, self.update)

    def receive(self, msg):
        self.pending_command = np.array([msg.q1des, msg.q2des])

    def move(self):
        now = self.get_clock().now()
        dt = np.clip((now - self.last_motion).nanoseconds * 1e-9, 0., self.plant_period)
        self.last_motion = now
        travel = 0.70 * dt
        self.joints += np.clip(self.command - self.joints, -travel, travel)

    def exchange(self):
        self.command = self.pending_command.copy()
        q1, q2 = map(float, self.joints)
        self.state.publish(XYpos(qpos1=q1, qpos2=q2))

    def display(self, msg):
        cv2.imshow('Two-link visual servo', self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
        cv2.waitKey(1)

    def update(self):
        now = self.get_clock().now()
        elapsed = (now - self.start).nanoseconds * 1e-9
        q1, q2 = map(float, self.joints)
        joint_msg = JointState(name=['joint1', 'joint2'], position=[q1, q2])
        joint_msg.header.stamp = now.to_msg()
        self.joint_state.publish(joint_msg)

        #phase = elapsed % 24.
        #travel = np.clip((phase - 6.) / 5., 0., 1.)
        goal = [0.25 + 0.08 * max(0., elapsed - 3.), -0.42]
        desired_center, desired_optical, desired_yaw = camera_pose(goal, self.mount)
        right, down, forward = desired_optical.T
        marker = desired_center + 0.28 * forward
        corners = np.array([marker + 0.03 * (sx * right + sy * down)
                            for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
        center, optical, yaw = camera_pose(self.joints, self.mount)
        points = (corners - center) @ optical
        u0, v0 = self.width / 2, self.height / 2
        #visible = not 9.5 <= phase < 13.5
        visible = True
        frame = np.full((self.height, self.width), 255, dtype=np.uint8)
        if visible and np.all(points[:, 2] > 0):
            projected = points[:, :2] / points[:, 2:] * self.focal + [u0, v0]
            transform = cv2.getPerspectiveTransform(self.source, projected.astype(np.float32))
            frame = cv2.warpPerspective(self.marker, transform, (self.width, self.height),
                                        flags=cv2.INTER_NEAREST, borderValue=255)
        header = joint_msg.header
        header.frame_id = 'virtual_color_optical_frame'
        info = CameraInfo(header=header, width=self.width, height=self.height,
                          distortion_model='plumb_bob', d=[0.] * 5,
                          k=[self.focal, 0., u0, 0., self.focal, v0, 0., 0., 1.])
        self.info.publish(info)
        image = self.bridge.cv2_to_imgmsg(frame, 'mono8')
        image.header = header
        self.image.publish(image)

        if int(elapsed) != self.last_report:
            self.last_report = int(elapsed)
            x, y, z = (marker - center) @ optical
            if visible and z > 0:
                pixels = self.focal * np.hypot(x, y) / z
                angle = abs(np.degrees(wrap(desired_yaw - yaw)))
                self.get_logger().info(f't={elapsed:.0f}s center={pixels:.1f}px '
                                       f'depth_error={abs(z - 0.28) * 100:.1f}cm '
                                       f'angle={angle:.1f}deg')
            else:
                self.get_logger().info(f't={elapsed:.0f}s marker hidden q=({q1:.3f}, {q2:.3f})')


def main():
    rclpy.init()
    node = VirtualRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
