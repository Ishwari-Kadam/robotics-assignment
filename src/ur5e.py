"""UR5e kinematic simulation: standard UR5e DH parameters, forward kinematics and a small
damped-least-squares numeric IK (tool pointing straight down). IK success doubles as the
reachability test."""
import time
import numpy as np

D = [0.1625, 0, 0, 0.1333, 0.0997, 0.0996]
A = [0, -0.4250, -0.3922, 0, 0, 0]
AL = [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]
HOME_Q = np.array([0, -1.57, 1.57, -1.57, -1.57, 0.0])
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
TCP = 0.15                      # gripper length: flange -> finger tips (m)
R_DOWN = np.diag([1.0, -1.0, -1.0])  # tool z axis = -z of base_link


class Unreachable(Exception):
    pass


def fk(q):
    T = np.eye(4)
    for t, d, a, al in zip(q, D, A, AL):
        ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(al), np.sin(al)
        T = T @ np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
                          [0, sa, ca, d], [0, 0, 0, 1]])
    return T


_RZ_PI = np.diag([-1.0, -1.0, 1.0, 1.0])  # UR's DH "base" frame is base_link rotated 180 deg about z


def fk_ros(q):
    """Flange pose in base_link (ROS convention)."""
    return _RZ_PI @ fk(q)


def tcp_of(q):
    return (fk_ros(q) @ [0, 0, TCP, 1])[:3]


def _resid(q, p_t):
    R = fk_ros(q)[:3, :3]
    rot = 0.5 * sum(np.cross(R[:, i], R_DOWN[:, i]) for i in range(3))  # rotation cur -> target
    return np.r_[tcp_of(q) - p_t, -rot]


def ik(xyz, q0):
    """Joint solution for TCP at xyz, tool down, or None."""
    p_t, q = np.asarray(xyz, float), np.array(q0, float)
    for _ in range(300):
        f = _resid(q, p_t)
        if np.linalg.norm(f[:3]) < 1e-4 and np.linalg.norm(f[3:]) < 1e-3:
            return q if np.all(np.abs(q) <= 2 * np.pi) else None
        J = np.empty((6, 6))
        for k in range(6):
            dq = np.zeros(6)
            dq[k] = 1e-6
            J[:, k] = (_resid(q + dq, p_t) - f) / 1e-6
        q = q - np.clip(J.T @ np.linalg.solve(J @ J.T + 0.01 * np.eye(6), f), -0.3, 0.3)
    return None


MIN_R, MAX_R = 0.20, 0.85  # UR5e: 850 mm reach; keep clear of the base column


def reachable(xyz):
    r = float(np.hypot(xyz[0], xyz[1]))
    return MIN_R <= r <= MAX_R and ik(xyz, HOME_Q) is not None


class SimArm:
    def __init__(self, publish=lambda q: None, dt=0.05, speed=1.0, sleep=time.sleep):
        self.q, self.publish, self.dt, self.speed, self.sleep = HOME_Q.copy(), publish, dt, speed, sleep
        publish(self.q)

    @property
    def tcp(self):
        return tuple(tcp_of(self.q))

    def reachable(self, xyz):
        return reachable(xyz)

    def move(self, target, guard=None):
        """Joint-space move to a TCP xyz (or "home"). guard() is called every step and may raise."""
        q1 = HOME_Q if isinstance(target, str) else ik(target, self.q)
        if q1 is None:
            raise Unreachable(f"no IK solution for {target}")
        q0 = self.q.copy()
        n = max(2, int(np.max(np.abs(q1 - q0)) / (self.speed * self.dt)))
        for i in range(1, n + 1):
            s = i / n
            self.q = q0 + (q1 - q0) * (3 * s * s - 2 * s ** 3)  # smoothstep
            self.publish(self.q)
            if guard:
                guard()
            self.sleep(self.dt)


def rot_to_quat(R):
    """3x3 rotation matrix -> (x, y, z, w)."""
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w > 1e-6:
        return ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2  # 180 deg rotation (our tool-down case)
    if x > 1e-6:
        return (x, R[0, 1] / (2 * x), R[0, 2] / (2 * x), 0.0)
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    return (R[0, 1] / (2 * y), y, R[1, 2] / (2 * y), 0.0) if y > 1e-6 else (0.0, 0.0, 1.0, 0.0)
