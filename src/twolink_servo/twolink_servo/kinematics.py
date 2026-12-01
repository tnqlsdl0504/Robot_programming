import numpy as np

FIRST_LINK = 0.143


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def camera_pose(joints, mount):
    """Camera center and optical-to-base rotation for a horizontal camera."""
    q1, q2 = joints
    yaw = q1 + q2 + mount[2]
    forward = np.array([np.cos(yaw), np.sin(yaw), 0.])
    right = np.array([np.sin(yaw), -np.cos(yaw), 0.])
    down = np.array([0., 0., -1.])
    origin = np.array([FIRST_LINK * np.cos(q1), FIRST_LINK * np.sin(q1), 0.])
    center = origin + mount[0] * forward + mount[1] * right
    return center, np.column_stack((right, down, forward)), yaw


def inverse_step(joints, mount, target, target_yaw):
    center, rotation, yaw = camera_pose(joints, mount)
    q1 = joints[0]
    first = FIRST_LINK * np.array([-np.sin(q1), np.cos(q1)])
    offset = mount[0] * rotation[:2, 2] + mount[1] * rotation[:2, 0]
    second = np.array([-offset[1], offset[0]])
    yaw_weight = 0.12
    jacobian = np.vstack((np.column_stack((first + second, second)),
                         [yaw_weight, yaw_weight]))
    error = np.r_[target[:2] - center[:2], yaw_weight * wrap(target_yaw - yaw)]
    damping = 0.035
    return np.linalg.solve(jacobian.T @ jacobian + damping**2 * np.eye(2),
                           jacobian.T @ error)
