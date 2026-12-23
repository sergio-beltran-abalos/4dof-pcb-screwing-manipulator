import numpy as np

cos = np.cos
sin = np.sin
pi  = np.pi

# ─────────────────────────────────────────────────────────────
# Robot physical parameters (metres)
# ─────────────────────────────────────────────────────────────
L1 = 0.01317   # a1 – base horizontal offset
L2 = 0.120     # a2 – upper-arm
L3 = 0.08251   # a3 – forearm
L4 = 0.08      # a4 – wrist / end-effector
D1 = 0.06228   # d1 – base height

OFFSET2 = 1.745   # rad (~100°) mechanical zero offset joint 2
OFFSET3 = 0.436   # rad (~25°)  mechanical zero offset joint 3

# Max 3-D reach from base origin
MAX_REACH_M = D1 + L1 + L2 + L3 + L4   # ≈ 0.358 m


def dh(d, theta, a, alpha):
    """Standard DH homogeneous transformation matrix."""
    sth = sin(theta); cth = cos(theta)
    sa  = sin(alpha); ca  = cos(alpha)
    return np.array([
        [cth, -ca*sth,  sa*sth, a*cth],
        [sth,  ca*cth, -sa*cth, a*sth],
        [0.0,      sa,      ca,     d],
        [0.0,     0.0,     0.0,   1.0]
    ])


def fkine_robot(q):

    # DH CON SERVOS GRANDES
    #T1 = dh(0.127, q[0], -0.0139, -pi/2)
    #T2 = dh(0.0,     q[1] -pi/2 + 0.2, 0.120, 0.0)
    #T3 = dh(0.0,     q[2], 0.0828,  0.0)
    #T4 = dh(0.0,     q[3] + 0.09, 0.140,  0.0)

    T1 = dh(0.127, q[0], -0.0139, -pi/2)
    T2 = dh(0.0,     q[1] -pi/2 + 0.1, 0.120, 0.0)
    T3 = dh(0.0,     q[2] + 0.08, 0.0828,  0.0)
    T4 = dh(0.0,     q[3] + 0.09, 0.135,  0.0)

    #T1 = dh(0.127,  q[0] + pi, -0.0139, -pi/2)
    #T2 = dh(0.0,     q[1] - pi/2, 0.120, 0.0)
    #T3 = dh(0.0,     q[2], 0.0828,  0.0)
    #T4 = dh(0.0,     q[3] + 0.18, 0.125,  0.0)

    T = T1 @ T2 @ T3 @ T4
    return T


def jacobian_position(q, delta=1e-5):
    """3×4 numerical position Jacobian (forward-difference)."""
    q  = np.asarray(q, dtype=float)
    J  = np.zeros((3, 4))
    T0 = fkine_robot(q)
    for i in range(4):
        dq    = q.copy()
        dq[i] += delta
        J[:, i] = (fkine_robot(dq)[:3, 3] - T0[:3, 3]) / delta
    return J

# ─────────────────────────────────────────────────────────────
# Joint limits [min, max] en radianes para cada joint
# ─────────────────────────────────────────────────────────────
JOINT_LIMITS = np.array([
    [-np.pi/2,  np.pi/2],   # q1: ±90°
    [-np.pi/2,  np.pi/2],   # q2: ±90°
    [-np.pi/2,  np.pi/2],   # q3: ±90°
    [-np.pi/2,  np.pi/2],   # q4: ±90°
])

def ikine(xdes, q0, lambda_damp=0.03, epsilon=0.001, max_iter=2000):
    xdes = np.asarray(xdes, dtype=float)
    q    = np.asarray(q0,   dtype=float).copy()

    # Clip inicial: el q0 ya debe estar dentro de los límites
    q = np.clip(q, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

    for _ in range(max_iter):
        xcurrent = fkine_robot(q)[:3, 3]
        e        = xdes - xcurrent

        if np.linalg.norm(e) < epsilon:
            break

        J     = jacobian_position(q)
        JJT   = J @ J.T + (lambda_damp ** 2) * np.eye(3)
        J_dls = J.T @ np.linalg.inv(JJT)

        q = q + J_dls @ e

        # ── Aplicar joint limits ──────────────────────────────
        q = np.clip(q, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

    else:
        residual = np.linalg.norm(xdes - fkine_robot(q)[:3, 3]) * 1000
        print(f"[ikine] Warning: max iterations reached. Residual = {residual:.2f} mm")

    return q



def TF2xyzquat(T):
    """Extract [x, y, z, qx, qy, qz, qw] from a 4×4 transform."""
    from pinocchio import Quaternion

    T = np.asarray(T, dtype=float)
    return np.concatenate((T[:3, 3], Quaternion(T[:3, :3]).coeffs()))
