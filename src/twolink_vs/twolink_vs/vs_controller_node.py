import math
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
        self.declare_parameter('kp', 0.65)               # 비례 게인 (떨리면 0.4~0.5로 낮추기)
        self.declare_parameter('deadband', 0.008)        # 오차가 이 값(m) 이하면 정지 (떨림 방지)
        self.declare_parameter('max_step_rad', 0.07)     # 1주기당 최대 관절 변화량 (rad, 안전 제한)
        self.declare_parameter('marker_timeout', 0.5)    # 마커 미검출 시 유지 시간 (s)
        self.declare_parameter('q1_min', -2.6)           # 관절1 최소 각도 (rad)
        self.declare_parameter('q1_max',  2.6)           # 관절1 최대 각도 (rad)
        self.declare_parameter('q2_min', -2.4)           # 관절2 최소 각도 (rad)
        self.declare_parameter('q2_max',  2.4)           # 관절2 최대 각도 (rad)

        self.L1 = self.get_parameter('L1').value
        self.L2 = self.get_parameter('L2').value
        self.d_target = self.get_parameter('target_distance').value
        self.cam_yaw_offset = self.get_parameter('cam_yaw_offset').value
        self.kp = self.get_parameter('kp').value
        self.deadband = self.get_parameter('deadband').value
        self.max_step = self.get_parameter('max_step_rad').value
        self.marker_timeout = self.get_parameter('marker_timeout').value
        self.q1_min = self.get_parameter('q1_min').value
        self.q1_max = self.get_parameter('q1_max').value
        self.q2_min = self.get_parameter('q2_min').value
        self.q2_max = self.get_parameter('q2_max').value

        # 상태 변수
        self.has_robot_state = False
        self.q1_cur = 0.0
        self.q2_cur = math.pi / 2.0
        self.q1_cmd = 0.0
        self.q2_cmd = math.pi / 2.0

        self.latest_marker = None
        self.last_marker_time = None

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
        self.latest_marker = msg
        self.last_marker_time = self.get_clock().now()

    def forward_kinematics(self, q1: float, q2: float):
        x = self.L1 * math.cos(q1) + self.L2 * math.cos(q1 + q2)
        y = self.L1 * math.sin(q1) + self.L2 * math.sin(q1 + q2)
        return x, y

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
            dist = abs(q1 - q1_ref) + abs(q2 - q2_ref)
            candidates.append((dist, q1, q2))

        candidates.sort(key=lambda item: item[0])
        _, best_q1, best_q2 = candidates[0]
        return best_q1, best_q2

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

            # 베이스 좌표계로 오차 변환
            dx_base = math.cos(theta_cam) * e_fwd - math.sin(theta_cam) * e_lat
            dy_base = math.sin(theta_cam) * e_fwd + math.cos(theta_cam) * e_lat

            x_des = x_ee + self.kp * dx_base
            y_des = y_ee + self.kp * dy_base

            # 역기구학 계산
            q1_ik, q2_ik = self.inverse_kinematics(x_des, y_des, self.q1_cmd, self.q2_cmd)

            # 관절 한계 및 1주기당 변화량 제한 적용
            q1_ik = self.clamp(q1_ik, self.q1_min, self.q1_max)
            q2_ik = self.clamp(q2_ik, self.q2_min, self.q2_max)

            self.q1_cmd = self.step_limit(self.q1_cmd, q1_ik, self.max_step)
            self.q2_cmd = self.step_limit(self.q2_cmd, q2_ik, self.max_step)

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
