import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from twolink_msgs.msg import CMD, XYpos

from .kinematics import camera_pose, inverse_step, wrap


class Servo(Node):
    def __init__(self):
        super().__init__('twolink_servo')
        self.mount = self.declare_parameter('camera_mount', [0.10, 0.0, 0.0]).value
        self.distance = self.declare_parameter('distance', 0.28).value
        self.minimum = np.array(self.declare_parameter('joint_min', [-1.6, -2.2]).value)
        self.maximum = np.array(self.declare_parameter('joint_max', [1.6, 2.2]).value)
        self.speed = np.array(self.declare_parameter('joint_max_velocity', [0.80, 0.80]).value)
        self.acceleration = np.array(
            self.declare_parameter('joint_max_acceleration', [1.5, 1.5]).value)

        #무한 회전 가능하도록 코드 추가
        self.continuous = self.declare_parameter(
            'continuous_rotation', False).value

        if self.continuous:
            self.minimum = np.full(2, -np.inf)
            self.maximum = np.full(2, np.inf)
        #여기까지
                
        self.filter_tau = self.declare_parameter('marker_filter_tau', 0.06).value
        self.pose_timeout = self.declare_parameter('marker_timeout', 0.15).value
        self.feedback_timeout = 0.25
        self.period = 0.025

        for values in (self.speed, self.acceleration):
            if values.shape != (2,) or not np.all(np.isfinite(values)):
                raise ValueError(
                    'Joint parameters must contain two finite values')

            if not self.continuous and any(
                    v.shape != (2,) or not np.all(np.isfinite(v))
                    for v in (self.minimum, self.maximum)):
                
                raise ValueError(
                    'Joint limits must contain two finite values')

        if (np.any(self.minimum >= self.maximum) or np.any(self.speed <= 0)
                or np.any(self.speed > 0.80) or np.any(self.acceleration <= 0)):
            raise ValueError('Invalid joint range, velocity or acceleration')
        if (not np.all(np.isfinite([self.filter_tau, self.pose_timeout]))
                or min(self.filter_tau, self.pose_timeout) <= 0):
            raise ValueError('Marker time constants must be finite and positive')

        command_topic = self.declare_parameter('command_topic', '/servo/command').value
        self.publisher = self.create_publisher(CMD, command_topic, 1)
        self.create_subscription(XYpos, '/robot_state', self.feedback, 1)
        self.create_subscription(Pose, '/aruco/pose', self.observe, 1)
        self.joints = self.last_feedback = self.last_pose = None
        self.marker = self.normal = None
        self.reference = None
        self.velocity = np.zeros(2)
        self.tracking = False
        self.last_update = time.monotonic()
        self.create_timer(self.period, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def feedback(self, msg):
        joints = np.array([msg.qpos1, msg.qpos2])
        if not np.all(np.isfinite(joints)):
            return
        if np.any(joints < self.minimum) or np.any(joints > self.maximum):
            self.last_feedback = self.last_pose = None
            self.get_logger().warning(
                'Joint feedback outside configured limits', throttle_duration_sec=2.)
            return
        now = time.monotonic()
        if self.last_feedback is None or now - self.last_feedback > self.feedback_timeout:
            self.last_pose = None
        self.joints = joints
        self.last_feedback = now

    def observe(self, msg):
        now = time.monotonic()
        if self.last_feedback is None or now - self.last_feedback > self.feedback_timeout:
            return
        p, q = msg.position, msg.orientation
        marker = np.array([p.x, p.y, p.z])
        quat = np.array([q.x, q.y, q.z, q.w])
        if not np.all(np.isfinite(np.r_[marker, quat])) or p.z <= 0 or np.linalg.norm(quat) < 1e-8:
            return
        camera, optical, _ = camera_pose(self.joints, self.mount)
        normal = optical @ Rotation.from_quat(quat).as_matrix()[:, 2]
        relative = optical @ marker
        if normal @ relative > 0:
            normal = -normal
        if np.linalg.norm(normal[:2]) < 0.25:
            return
        marker = camera + relative
        if self.last_pose is None or now - self.last_pose > self.pose_timeout:
            self.marker, self.normal = marker, normal
        else:
            alpha = -np.expm1(-(now - self.last_pose) / self.filter_tau)
            self.marker += alpha * (marker - self.marker)
            self.normal += alpha * (normal - self.normal)
        self.last_pose = now

    def update(self):
        now = time.monotonic()
        dt = min(now - self.last_update, self.period)
        self.last_update = now
        pose_fresh = self.last_pose is not None and now - self.last_pose <= self.pose_timeout
        feedback_fresh = (self.last_feedback is not None
                          and now - self.last_feedback <= self.feedback_timeout)
        normal_length = np.linalg.norm(self.normal) if pose_fresh else 0.0
        tracking = feedback_fresh and pose_fresh and normal_length >= 0.25
        if tracking != self.tracking:
            self.get_logger().info('Tracking marker' if tracking else 'Decelerating to hold')
            self.tracking = tracking

        if self.reference is None:
            if not tracking:
                return
            self.reference = self.joints.copy()

        desired_velocity = np.zeros(2)
        if tracking:
            normal = self.normal / normal_length
            position = self.marker + self.distance * normal
            yaw = wrap(np.arctan2(-normal[1], -normal[0]))
            desired_velocity = (0.22 / 0.05) * inverse_step(
                self.reference, self.mount, position, yaw)
            desired_velocity /= max(1., np.max(np.abs(desired_velocity) / self.speed))
            lead = self.speed * self.feedback_timeout
            lower = (self.joints - lead - self.reference) / self.period
            upper = (self.joints + lead - self.reference) / self.period
            desired_velocity = np.clip(desired_velocity, np.minimum(lower, 0.), np.maximum(upper, 0.))

#edit 무한
        if not self.continuous:
            braking = self.acceleration * self.period

            forward = np.sqrt(
                braking**2 + 2 * self.acceleration
                * (self.maximum - self.reference)
            ) - braking

            reverse = np.sqrt(
                braking**2 + 2 * self.acceleration
                * (self.reference - self.minimum)
            ) - braking

            desired_velocity = np.clip(
                desired_velocity,
                -np.minimum(reverse, self.speed),
                np.minimum(forward, self.speed))
            
            #여기까지
    
        change = self.acceleration * dt
        self.velocity += np.clip(desired_velocity - self.velocity, -change, change)
        self.reference = np.clip(self.reference + self.velocity * dt, self.minimum, self.maximum)
        self.publisher.publish(CMD(q1des=float(self.reference[0]), q2des=float(self.reference[1])))


def main():
    rclpy.init()
    node = Servo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
