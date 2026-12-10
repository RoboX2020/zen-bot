"""UR5e forward and inverse kinematics for the simulator backend.

Forward kinematics use the standard Denavit-Hartenberg parameters published by
Universal Robots ("DH Parameters for calculations of kinematics and dynamics",
universal-robots.com). Inverse kinematics are numeric (damped least squares on
the 6D pose error), seeded from the arm's current joints so motion stays
continuous between waypoints.

Poses are 4x4 homogeneous matrices (list of 4 lists of 4 floats, row-major).
Vectors are plain tuples/lists of floats. No third-party dependencies.
"""

import math
from typing import List, Sequence, Tuple

# Official UR5e DH parameters (a [m], d [m], alpha [rad]) from Universal Robots:
# https://www.universal-robots.com/articles/UR/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
UR5E_DH: Tuple[Tuple[float, float, float], ...] = (
    (0.0, 0.1625, math.pi / 2),    # Joint 1
    (-0.425, 0.0, 0.0),            # Joint 2
    (-0.3922, 0.0, 0.0),           # Joint 3
    (0.0, 0.1333, math.pi / 2),    # Joint 4
    (0.0, 0.0997, -math.pi / 2),   # Joint 5
    (0.0, 0.0996, 0.0),            # Joint 6
)

Mat4 = List[List[float]]


def _dh_transform(a: float, d: float, alpha: float, theta: float) -> Mat4:
    """Standard DH homogeneous transform for one joint."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat_mul(m1: Mat4, m2: Mat4) -> Mat4:
    return [
        [sum(m1[r][k] * m2[k][c] for k in range(4)) for c in range(4)]
        for r in range(4)
    ]


def fk_all(q: Sequence[float]) -> List[Mat4]:
    """Transforms from base to each joint frame (index 0 = base, 6 = flange)."""
    transforms = [
        [list(row) for row in ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))]
    ]
    for (a, d, alpha), theta in zip(UR5E_DH, q):
        transforms.append(mat_mul(transforms[-1], _dh_transform(a, d, alpha, theta)))
    return transforms


def fk(q: Sequence[float]) -> Mat4:
    """Base-to-flange transform for joint angles q (radians)."""
    return fk_all(q)[-1]


def mat_to_rotvec(m: Mat4) -> Tuple[float, float, float]:
    """Rotation matrix to axis-angle vector (UR orientation format)."""
    trace = m[0][0] + m[1][1] + m[2][2]
    cos_angle = max(-1.0, min(1.0, (trace - 1.0) / 2.0))
    angle = math.acos(cos_angle)
    if angle < 1e-9:
        return (0.0, 0.0, 0.0)
    if abs(angle - math.pi) < 1e-6:
        # Near 180 degrees: pick the axis from the diagonal
        xx = max(0.0, (m[0][0] + 1.0) / 2.0)
        yy = max(0.0, (m[1][1] + 1.0) / 2.0)
        zz = max(0.0, (m[2][2] + 1.0) / 2.0)
        x = math.sqrt(xx)
        y = math.sqrt(yy)
        z = math.sqrt(zz)
        if m[0][1] < 0.0:
            y = -y
        if m[0][2] < 0.0:
            z = -z
        norm = math.sqrt(x * x + y * y + z * z) or 1.0
        return (angle * x / norm, angle * y / norm, angle * z / norm)
    s = 2.0 * math.sin(angle)
    return (
        angle * (m[2][1] - m[1][2]) / s,
        angle * (m[0][2] - m[2][0]) / s,
        angle * (m[1][0] - m[0][1]) / s,
    )


def rotvec_to_mat(rv: Sequence[float]) -> Mat4:
    """Axis-angle vector (UR format) to rotation matrix."""
    rx, ry, rz = rv
    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle < 1e-12:
        return [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
    x, y, z = rx / angle, ry / angle, rz / angle
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return [
        [c + x * x * v, x * y * v - z * s, x * z * v + y * s, 0.0],
        [y * x * v + z * s, c + y * y * v, y * z * v - x * s, 0.0],
        [z * x * v - y * s, z * y * v + x * s, c + z * z * v, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def pose_to_mat(pose: Sequence[float]) -> Mat4:
    """[x, y, z, rx, ry, rz] (meters, rotvec) to homogeneous transform."""
    m = rotvec_to_mat(pose[3:6])
    m[0][3], m[1][3], m[2][3] = pose[0], pose[1], pose[2]
    return m


def mat_to_pose(m: Mat4) -> Tuple[float, float, float, float, float, float]:
    """Homogeneous transform to [x, y, z, rx, ry, rz] (meters, rotvec)."""
    rv = mat_to_rotvec(m)
    return (m[0][3], m[1][3], m[2][3], rv[0], rv[1], rv[2])


def _pose_error(target: Mat4, current: Mat4) -> List[float]:
    """6D error (position + orientation) from current to target."""
    ep = [target[i][3] - current[i][3] for i in range(3)]
    # Orientation error as rotvec of target * current^T
    rc = [[current[r][c] for c in range(3)] for r in range(3)]
    rt = [[target[r][c] for c in range(3)] for r in range(3)]
    rc_t = [[rc[c][r] for c in range(3)] for r in range(3)]
    r_err = [[sum(rt[r][k] * rc_t[k][c] for k in range(3)) for c in range(3)] for r in range(3)]
    m_err = [[r_err[r][c] for c in range(3)] + [0.0] for r in range(3)] + [[0.0, 0.0, 0.0, 1.0]]
    eo = mat_to_rotvec(m_err)
    return ep + list(eo)


def _jacobian(q: Sequence[float]) -> List[List[float]]:
    """Geometric Jacobian (6x6) at joint configuration q."""
    transforms = fk_all(q)
    o_n = [transforms[-1][i][3] for i in range(3)]
    jac = [[0.0] * 6 for _ in range(6)]
    z0 = (0.0, 0.0, 1.0)
    o0 = (0.0, 0.0, 0.0)
    for i in range(6):
        if i == 0:
            z, o = z0, o0
        else:
            t = transforms[i]
            z = (t[0][2], t[1][2], t[2][2])
            o = (t[0][3], t[1][3], t[2][3])
        diff = [o_n[k] - o[k] for k in range(3)]
        cross = [
            z[1] * diff[2] - z[2] * diff[1],
            z[2] * diff[0] - z[0] * diff[2],
            z[0] * diff[1] - z[1] * diff[0],
        ]
        for r in range(3):
            jac[r][i] = cross[r]
            jac[3 + r][i] = z[r]
    return jac


def ik(target: Mat4, q_seed: Sequence[float], max_iter: int = 60, tol: float = 1e-7,
       damping: float = 0.05) -> List[float]:
    """Damped least-squares IK for the UR5e.

    Solves for joints reaching the target flange pose, starting from q_seed so
    the solution stays on the same branch (smooth motion between waypoints).
    Returns the seed unchanged if it cannot improve (unreachable target).
    """
    q = [float(v) for v in q_seed]
    lam2 = damping * damping
    best_q = list(q)
    best_err = float("inf")
    for _ in range(max_iter):
        cur = fk(q)
        err = _pose_error(target, cur)
        err_norm = math.sqrt(sum(e * e for e in err))
        if err_norm < best_err:
            best_err = err_norm
            best_q = list(q)
        if err_norm < tol:
            break
        jac = _jacobian(q)
        # dq = J^T (J J^T + lambda^2 I)^-1 err   (solve the 6x6 system)
        jjt = [[sum(jac[r][k] * jac[c][k] for k in range(6)) for c in range(6)] for r in range(6)]
        for i in range(6):
            jjt[i][i] += lam2
        y = _solve6(jjt, err)
        if y is None:
            break
        dq = [sum(jac[r][i] * y[r] for r in range(6)) for i in range(6)]
        step = max(abs(v) for v in dq)
        if step > 0.5:  # clamp each iteration for stability
            dq = [v * 0.5 / step for v in dq]
        q = [q[i] + dq[i] for i in range(6)]
    return best_q


def _solve6(a: List[List[float]], b: Sequence[float]) -> List[float] | None:
    """Gaussian elimination with partial pivoting for a 6x6 system."""
    n = 6
    m = [row[:] + [float(bi)] for row, bi in zip(a, b)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            return None
        m[col], m[piv] = m[piv], m[col]
        for r in range(col + 1, n):
            f = m[r][col] / m[col][col]
            for c in range(col, n + 1):
                m[r][c] -= f * m[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][c] * x[c] for c in range(r + 1, n))) / m[r][r]
    return x
