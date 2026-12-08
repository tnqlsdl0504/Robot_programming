import math

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
from nav_msgs.msg import Path
from twolink_msgs.msg import CMD, XYpos


class VisualServoControllerNode(Node):
    def __init__(self):
        super().__init__('vs_controller_node')

        # ===== 로봇 기구학 & 제어 파라미터 (현장 실측/테스트에 맞게 조정) =====
        self.declare_parameter('L1', 0.143)              # 링크1 길이 (m) - 도면 기준 143mm
        self.declare_parameter('L2', 0.102)              # 링크2 길이 (m) - 카메라 중심까지 실측 후 수정 권장
        self.declare_parameter('target_distance', 0.35)  # 유지할 마커 거리 (m)
        self.declare_parameter('cam_yaw_offset', 0.0)    # link2 +X 대비 카메라 정면 각도 오프셋 (rad)
        self.declare_parameter('kp', 0.6)               # 비례 게인 (떨리면 0.4~0.5로 낮추기)
        self.declare_parameter('deadband', 0.008)        # 오차가 이 값(m) 이하면 정지 (떨림 방지)
        self.declare_parameter('yaw_weight', 0.25)       # yaw 오차 가중치 (m/rad), 0이면 위치 IK 사용
        self.declare_parameter('yaw_deadband_rad', math.radians(2.0))
        self.declare_parameter('ik_damping', 0.065)       # 감쇠 최소제곱 계수 (m/rad)
        self.declare_parameter('max_step_rad', 1.0)     # 1주기당 최대 관절 변화량 (rad, 안전 제한)
        self.declare_parameter('max_command_lead_rad', 0.9)  # 관절 피드백 대비 목표각 선행 한도
        self.declare_parameter('normal_command_lead_rad', 1.0)  # 안정적 추종 시 상한
        self.declare_parameter('reacquire_gap_sec', 0.15)     # 위치 메시지 공백 기준
        self.declare_parameter('reacquire_ramp_sec', 0.5)     # 재검출 보정량 복원 시간
        self.declare_parameter('reacquire_min_scale', 0.2)    # 재검출 첫 보정량 비율
        self.declare_parameter('marker_timeout', 0.5)    # 마커 미검출 시 유지 시간 (s)
        self.declare_parameter('q1_min', -3.14159)           # 관절1 최소 각도 (rad)
        self.declare_parameter('q1_max',  3.14159)           # 관절1 최대 각도 (rad)
        self.declare_parameter('q2_min', -3.14159)           # 관절2 최소 각도 (rad)
        self.declare_parameter('q2_max',  3.14159)           # 관절2 최대 각도 (rad)

        self.L1 = self.get_parameter('L1').value
        self.L2 = self.get_parameter('L2').value
        self.d_target = self.get_parameter('target_distance').value
        self.cam_yaw_offset = self.get_parameter('cam_yaw_offset').value
        self.kp = self.get_parameter('kp').value
        self.deadband = self.get_parameter('deadband').value
        self.yaw_weight = self.get_parameter('yaw_weight').value
        self.yaw_deadband = self.get_parameter('yaw_deadband_rad').value
        self.ik_damping = self.get_parameter('ik_damping').value
        if not (math.isfinite(self.yaw_weight) and self.yaw_weight >= 0.0
                and 0.0 <= self.yaw_deadband < math.pi
                and math.isfinite(self.ik_damping) and self.ik_damping > 0.0):
            raise ValueError('Invalid yaw weight, yaw deadband, or IK damping')
        self.max_step = self.get_parameter('max_step_rad').value
        self.marker_timeout = self.get_parameter('marker_timeout').value
        self.max_command_lead = float(self.get_parameter('max_command_lead_rad').value)
        self.normal_command_lead = float(self.get_parameter('normal_command_lead_rad').value)
        self.reacquire_gap = float(self.get_parameter('reacquire_gap_sec').value)
        self.reacquire_ramp = float(self.get_parameter('reacquire_ramp_sec').value)
        self.reacquire_min_scale = float(self.get_parameter('reacquire_min_scale').value)
        if not (math.isfinite(self.max_command_lead) and self.max_command_lead > 0
                and math.isfinite(self.normal_command_lead)
                and self.max_command_lead <= self.normal_command_lead
                and math.isfinite(self.reacquire_gap) and self.reacquire_gap > 0
                and math.isfinite(self.reacquire_ramp) and self.reacquire_ramp > 0
                and 0.0 < self.reacquire_min_scale <= 1.0):
            raise ValueError('Invalid command-lead or reacquisition parameters')
        self.q1_min = self.get_parameter('q1_min').value
        self.q1_max = self.get_parameter('q1_max').value
        self.q2_min = self.get_parameter('q2_min').value
        self.q2_max = self.get_parameter('q2_max').value

        # Bounds must be explicitly verified on the assembled robot. Never infer
        # continuous rotation from an encoder or a motor's nominal travel.
        if not (all(math.isfinite(v) for v in (self.q1_min, self.q1_max, self.q2_min, self.q2_max))
                and self.q1_min < self.q1_max and self.q2_min < self.q2_max):
            raise ValueError('Finite ordered joint travel bounds are required')
        # Opt in to periodic IK only when the feedback and command protocol are
        # confirmed to carry continuous, unwrapped radians. Default v9 behavior.
        self.declare_parameter('continuous_angle_protocol_verified', False)
        self.periodic_ik = bool(self.get_parameter('continuous_angle_protocol_verified').value)
        # if not self.periodic_ik and (self.q1_min < -math.pi or self.q1_max > math.pi
        #                              or self.q2_min < -math.pi or self.q2_max > math.pi):
        #     raise ValueError('Extended travel requires verified continuous angle protocol')

        # 상태 변수
        self.last_state_time = None
        self.has_robot_state = False
        self.q1_cur = 0.0
        self.q2_cur = math.pi / 2.0
        self.q1_cmd = 0.0
        self.q2_cmd = math.pi / 2.0

        self.latest_marker = None
        self.last_marker_time = None
        self.reacquire_start = None

        # 구독자
        self.state_sub = self.create_subscription(
            XYpos, '/robot_state', self.state_callback, 10
        )
        self.marker_sub = self.create_subscription(
            PoseStamped, '/vs/aruco_pose', self.marker_callback, 10
        )

        # 발행자
        self.cmd_pub = self.create_publisher(CMD, '/des_value', 10)
        self.viz_marker_pub = self.create_publisher(Marker, '/vs/marker_viz', 10)
        self.path_pub = self.create_publisher(Path, '/vs/ee_path', 10)

        self.ee_path = Path()
        self.ee_path.header.frame_id = 'base_link'

        # 약 33Hz 제어 루프 (0.03초 주기)
        self.timer = self.create_timer(0.03, self.control_loop)
        self.get_logger().info(
            f'vs_controller_node started (L1={self.L1}m, L2={self.L2}m, target_dist={self.d_target}m, kp={self.kp})'
        )

    def state_callback(self, msg: XYpos):
        self.last_state_time = self.get_clock().now()
        self.q1_cur = float(msg.qpos1)
        self.q2_cur = float(msg.qpos2)
        if not self.has_robot_state:
            # 최초 수신 시 현재 위치를 초기 명령으로 동기화 (급발진 방지)
            self.q1_cmd = self.q1_cur
            self.q2_cmd = self.q2_cur
            self.has_robot_state = True
            self.get_logger().info(
                f'First robot_state synced: q1={self.q1_cur:.3f} rad, q2={self.q2_cur:.3f} rad'
            )

    def marker_callback(self, msg: PoseStamped):
        now = self.get_clock().now()
        if self.last_marker_time is None or (now - self.last_marker_time).nanoseconds * 1e-9 >= self.reacquire_gap:
            self.reacquire_start = now
        self.latest_marker = msg
        self.last_marker_time = now

    def reacquire_scale(self):
        # 최신 실제 수신 시각 기준: 미검출 중에는 보정 비율을 추가로 높이지 않는다.
        if self.reacquire_start is None or self.last_marker_time is None:
            return 1.0
        elapsed = (self.last_marker_time - self.reacquire_start).nanoseconds * 1e-9
        fraction = self.clamp(elapsed / self.reacquire_ramp, 0.0, 1.0)
        return self.reacquire_min_scale + (1.0 - self.reacquire_min_scale) * fraction

    def smooth_fraction(self, value, low, high):
        t = self.clamp((value - low) / (high - low), 0.0, 1.0)
        return t * t * (3.0 - 2.0 * t)

    def command_lead_limit(self, now, depth):
        # v8의 보수적 한도는 근거리/재검출/오래된 피드백에서 그대로 유지.
        if (self.last_state_time is None or self.last_marker_time is None
                or self.reacquire_start is None or not math.isfinite(depth)):
            return self.max_command_lead
        state_age = (now - self.last_state_time).nanoseconds * 1e-9
        marker_age = (now - self.last_marker_time).nanoseconds * 1e-9
        tracked = (self.last_marker_time - self.reacquire_start).nanoseconds * 1e-9
        if state_age < 0 or marker_age < 0 or tracked < 0:
            return self.max_command_lead
        depth_factor = self.smooth_fraction(depth, 0.25, 0.30)
        state_factor = 1.0 - self.smooth_fraction(state_age, 0.10, 0.15)
        marker_factor = 1.0 - self.smooth_fraction(marker_age, 0.06, 0.15)
        # 기존 Kp 램프가 끝난 뒤 0.2초간 선행 허용량을 서서히 확대.
        track_factor = self.smooth_fraction(tracked, self.reacquire_ramp,
                                            self.reacquire_ramp + 0.20)
        factor = min(depth_factor, state_factor, marker_factor, track_factor)
        return self.max_command_lead + (self.normal_command_lead - self.max_command_lead) * factor

    def limited_command(self, previous, target, measured, lo, hi, lead=None):
        # IK 목표를 실제 피드백 주변으로 제한하되, 원본 1주기 최대 변화량은 보존한다.
        # 피드백이 급변해 이전 명령이 범위 밖이면 최대 변화량 내에서 범위로 복귀한다.
        lead = self.max_command_lead if lead is None else lead
        lower = max(lo, measured - lead)
        upper = min(hi, measured + lead)
        if lower > upper:
            bounded = self.clamp(measured, lo, hi)
        else:
            bounded = self.clamp(target, lower, upper)
        return self.step_limit(previous, bounded, self.max_step)

    def forward_kinematics(self, q1: float, q2: float):
        x = self.L1 * math.cos(q1) + self.L2 * math.cos(q1 + q2)
        y = self.L1 * math.sin(q1) + self.L2 * math.sin(q1 + q2)
        return x, y

    @staticmethod
    def nearest_equivalent(angle, reference):
        # For continuous radian feedback, lift an IK angle to the nearest turn.
        return angle + 2.0 * math.pi * round((reference - angle) / (2.0 * math.pi))

    def inverse_kinematics(self, x: float, y: float, q1_ref: float, q2_ref: float):
        # 작업공간 반경 클램핑 (특이점 방지 여유 5mm)
        r = math.hypot(x, y)
        r_max = (self.L1 + self.L2) - 0.005
        r_min = abs(self.L1 - self.L2) + 0.005

        if r > r_max and r > 1e-6:
            scale = r_max / r
            x *= scale
            y *= scale
        elif r < r_min and r > 1e-6:
            scale = r_min / r
            x *= scale
            y *= scale

        cos_q2 = (x * x + y * y - self.L1 ** 2 - self.L2 ** 2) / (2.0 * self.L1 * self.L2)
        cos_q2 = max(-1.0, min(1.0, cos_q2))

        # Elbow-up / Elbow-down 두 해 중 현재 자세와 가까운 해 선택
        candidates = []
        for sign in (1.0, -1.0):
            q2 = sign * math.acos(cos_q2)
            theta_goal = math.atan2(y, x)
            alpha = math.atan2(self.L2 * math.sin(q2), self.L1 + self.L2 * math.cos(q2))
            q1 = theta_goal - alpha
            # 각도 정규화 (-pi ~ pi)
            q1 = math.atan2(math.sin(q1), math.cos(q1))
            q2 = math.atan2(math.sin(q2), math.cos(q2))
            if self.periodic_ik:
                q1 = self.nearest_equivalent(q1, q1_ref)
                q2 = self.nearest_equivalent(q2, q2_ref)
            dist = abs(q1 - q1_ref) + abs(q2 - q2_ref)
            candidates.append((dist, q1, q2))

        candidates.sort(key=lambda item: item[0])
        _, best_q1, best_q2 = candidates[0]
        return best_q1, best_q2

    @staticmethod
    def marker_yaw_error(orientation):
        qx, qy, qz, qw = orientation.x, orientation.y, orientation.z, orientation.w
        norm = math.hypot(qx, qy, qz, qw)
        if not math.isfinite(norm) or norm < 1e-6:
            return None
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

        # 마커 +Z를 optical 좌표계로 회전한 뒤 수평면(XZ)에 투영한다.
        nx = 2.0 * (qx * qz + qw * qy)
        nz = 1.0 - 2.0 * (qx * qx + qy * qy)
        if math.hypot(nx, nz) < 1e-3:
            return None
        # 카메라 +Z가 마커 법선과 반대 방향이면 정렬된다. 좌측 회전이 양수.
        return math.atan2(nx, -nz)

    def pose_joint_step(self, theta_cam, xc, zc, e_fwd, e_lat, e_yaw):
        q1 = self.q1_cur
        q12 = q1 + self.q2_cur
        c, s = math.cos(theta_cam), math.sin(theta_cam)
        jx2 = -self.L2 * math.sin(q12)
        jy2 = self.L2 * math.cos(q12)
        jx = np.array([-self.L1 * math.sin(q1) + jx2, jx2])
        jy = np.array([self.L1 * math.cos(q1) + jy2, jy2])
        j_yaw = np.ones(2)

        # 카메라 회전에 따른 마커 좌표 변화에는 deadband 이전의 xc, zc를 쓴다.
        j_fwd = c * jx + s * jy + xc * j_yaw
        j_lat = -s * jx + c * jy + zc * j_yaw
        jacobian = np.vstack((j_fwd, j_lat, self.yaw_weight * j_yaw))
        error = np.array([e_fwd, e_lat, self.yaw_weight * e_yaw])
        return np.linalg.solve(
            jacobian.T @ jacobian + self.ik_damping**2 * np.eye(2),
            jacobian.T @ error,
        )

    def clamp(self, val: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, val))

    def step_limit(self, cur: float, target: float, max_delta: float) -> float:
        diff = target - cur
        if diff > max_delta:
            return cur + max_delta
        if diff < -max_delta:
            return cur - max_delta
        return target

    def control_loop(self):
        if not self.has_robot_state:
            return

        now = self.get_clock().now()
        x_ee, y_ee = self.forward_kinematics(self.q1_cur, self.q2_cur)
        theta_cam = self.q1_cur + self.q2_cur + self.cam_yaw_offset

        # RViz 말단 궤적 업데이트
        self.publish_ee_path(x_ee, y_ee, now)

        # 마커가 최근에 검출된 경우에만 목표각 업데이트
        marker_valid = (
            self.latest_marker is not None
            and self.last_marker_time is not None
            and (now - self.last_marker_time).nanoseconds * 1e-9 < self.marker_timeout
        )

        if marker_valid:
            xc = self.latest_marker.pose.position.x  # 카메라 우측 (+)
            zc = self.latest_marker.pose.position.z  # 카메라 정면 (+)

            # RViz에 베이스 좌표계 기준 마커 위치 시각화
            mx_base = x_ee + math.cos(theta_cam) * zc - math.sin(theta_cam) * (-xc)
            my_base = y_ee + math.sin(theta_cam) * zc + math.cos(theta_cam) * (-xc)
            self.publish_marker_viz(mx_base, my_base, now)

            # 카메라 평면 오차 (전방 오차, 좌우 오차)
            e_fwd = zc - self.d_target
            e_lat = -xc

            if abs(e_fwd) < self.deadband:
                e_fwd = 0.0
            if abs(e_lat) < self.deadband:
                e_lat = 0.0

            kp_effective = self.kp * self.reacquire_scale()
            e_yaw = None
            if self.yaw_weight > 0.0:
                e_yaw = self.marker_yaw_error(self.latest_marker.pose.orientation)

            if e_yaw is None:
                dx_base = math.cos(theta_cam) * e_fwd - math.sin(theta_cam) * e_lat
                dy_base = math.sin(theta_cam) * e_fwd + math.cos(theta_cam) * e_lat
                x_des = x_ee + kp_effective * dx_base
                y_des = y_ee + kp_effective * dy_base
                q1_ik, q2_ik = self.inverse_kinematics(x_des, y_des, self.q1_cmd, self.q2_cmd)
            else:
                if abs(e_yaw) < self.yaw_deadband:
                    e_yaw = 0.0
                dq1, dq2 = self.pose_joint_step(theta_cam, xc, zc, e_fwd, e_lat, e_yaw)
                q1_ik = self.q1_cur + kp_effective * dq1
                q2_ik = self.q2_cur + kp_effective * dq2

            # 관절 한계 및 1주기당 변화량 제한 적용
            q1_ik = self.clamp(q1_ik, self.q1_min, self.q1_max)
            q2_ik = self.clamp(q2_ik, self.q2_min, self.q2_max)

            lead = self.command_lead_limit(now, zc)
            self.q1_cmd = self.limited_command(self.q1_cmd, q1_ik, self.q1_cur, self.q1_min, self.q1_max, lead)
            self.q2_cmd = self.limited_command(self.q2_cmd, q2_ik, self.q2_cur, self.q2_min, self.q2_max, lead)

        # /des_value 발행 (관절각 rad 단위)
        cmd_msg = CMD()
        cmd_msg.xdes = float(x_ee)
        cmd_msg.ydes = float(y_ee)
        cmd_msg.q1des = float(self.q1_cmd)
        cmd_msg.q2des = float(self.q2_cmd)
        self.cmd_pub.publish(cmd_msg)

    def publish_marker_viz(self, mx: float, my: float, now):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = now.to_msg()
        m.ns = 'aruco_target'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = float(mx)
        m.pose.position.y = float(my)
        m.pose.position.z = 0.18
        m.pose.orientation.w = 1.0
        m.scale.x = 0.06
        m.scale.y = 0.06
        m.scale.z = 0.06
        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 0.2
        m.color.a = 0.9
        self.viz_marker_pub.publish(m)

    def publish_ee_path(self, x: float, y: float, now):
        ps = PoseStamped()
        ps.header.frame_id = 'base_link'
        ps.header.stamp = now.to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.position.z = 0.18
        ps.pose.orientation.w = 1.0

        self.ee_path.header.stamp = now.to_msg()
        self.ee_path.poses.append(ps)
        if len(self.ee_path.poses) > 200:
            self.ee_path.poses.pop(0)
        self.path_pub.publish(self.ee_path)


def main(args=None):
    rclpy.init(args=args)
    node = VisualServoControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
