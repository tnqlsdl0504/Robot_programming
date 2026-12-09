import math


# 로봇 링크 길이 (m)
L1 = 0.143
L2 = 0.100


# 정기구학 (Forward Kinematics)
def forward_kinematics(q1, q2):

    x = L1 * math.cos(q1) + L2 * math.cos(q1 + q2)

    y = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)

    phi = q1 + q2

    return x, y, phi


# 역기구학 (Inverse Kinematics)
def inverse_kinematics(x, y):

    # 코사인 법칙
    D = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)

    # 작업공간 검사
    if D < -1.0 - 1e-9 or D > 1.0 + 1e-9:
        return []

    # 부동소수점 오차 보정
    D = max(-1.0, min(1.0, D))

    # 두 번째 관절각의 두 가지 해
    q2_1 = math.acos(D)
    q2_2 = -math.acos(D)

    solutions = []

    # 각각의 q2에 대응하는 q1 계산
    for q2 in [q2_1, q2_2]:

        q1 = math.atan2(y, x) - math.atan2(
            L2 * math.sin(q2),
            L1 + L2 * math.cos(q2)
        )

        solutions.append((q1, q2))

    return solutions


# 단독 실행 시 테스트
if __name__ == '__main__':

    q1 = math.radians(30)
    q2 = math.radians(60)

    # 정기구학 테스트
    x, y, phi = forward_kinematics(q1, q2)

    print("Forward Kinematics")
    print(f"x = {x:.4f} m")
    print(f"y = {y:.4f} m")
    print(f"phi = {math.degrees(phi):.2f} deg")

    # 역기구학 테스트
    solutions = inverse_kinematics(x, y)

    print("\nInverse Kinematics")

    for q1, q2 in solutions:
        print(
            f"q1 = {math.degrees(q1):.2f} deg, "
            f"q2 = {math.degrees(q2):.2f} deg"
        )