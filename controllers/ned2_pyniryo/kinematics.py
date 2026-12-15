"""Where is the gripper for given joint angles, and the other way round. Metres and radians.

Arm lengths, limits and speeds come from Niryo's ned_ros v5.9.0. A pose is x, y, z, roll, pitch, yaw
of the fingertips; with the gripper straight down, roll is 0 and pitch is 1.57, as on the real Ned2.
"""
from math import atan2, cos, hypot, pi, radians, sin

import numpy as np

H = pi / 2
# Position and rotation of each joint, seen from the joint before it
JOINTS = [((0, 0, 0.1013), (0, 0, 0)), ((0, 0, 0.065), (H, 0, 0)), ((0.012, 0.221, 0), (0, 0, H)),
          ((0.0325, -0.065, 0), (H, 0, 0)), ((0, 0, 0.17), (-H, 0, 0)), ((0.00925, -0.0197, 0), (H, 0, 0))]
FLANGE = ((0, 0, 0.0285), (pi, -H, 0))
GRIPPER_TCP = [0.085, 0.0, 0.0, 0.0, 0.0, 0.0]      # fingertips, seen from the flange

LIMITS = np.radians([(-171.88, 171.88), (-105.0, 34.96), (-76.78, 85.5), (-119.75, 119.75), (-110.01, 110.17),
                     (-144.96, 144.96)])
MAX_SPEED = np.array([1.57, 1.047, 1.57, 3.14, 3.14, 3.14])       # rad/s
MAX_ACCELERATION = np.array([2.0, 0.8, 2.0, 3.0, 3.0, 3.0])       # rad/s^2
BOX = {"x": (-0.50, 0.50), "y": (-0.50, 0.50), "z": (-0.15, 0.60)}  # positions the robot accepts at all


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = cos(roll), sin(roll), cos(pitch), sin(pitch), cos(yaw), sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def matrix(x, y, z, roll, pitch, yaw):
    m = np.eye(4)
    m[:3, :3] = rotation(roll, pitch, yaw)
    m[:3, 3] = x, y, z
    return m


def pose(m):
    """The six numbers of a pose. Straight up or down, roll and yaw mean the same turn: all of it goes into yaw."""
    r = m[:3, :3]
    flat = hypot(r[0, 0], r[1, 0])
    pitch = atan2(-r[2, 0], flat)
    if flat > 0.003:
        roll, yaw = atan2(r[2, 1], r[2, 2]), atan2(r[1, 0], r[0, 0])
    else:
        roll, yaw = 0.0, atan2(-r[0, 1], r[1, 1])
    return [float(v) for v in (*m[:3, 3], roll, pitch, yaw)]


_FIXED = [matrix(*xyz, *rpy) for xyz, rpy in JOINTS]
_FLANGE = matrix(*FLANGE[0], *FLANGE[1])


def _chain(q):
    m, axes = np.eye(4), []
    for fixed, angle in zip(_FIXED, q):
        m = m @ fixed
        axes.append((m[:3, 3].copy(), m[:3, 2].copy()))
        c, s = cos(angle), sin(angle)
        x, y = m[:3, 0].copy(), m[:3, 1].copy()
        m[:3, 0], m[:3, 1] = c * x + s * y, c * y - s * x
    return m @ _FLANGE, axes


def forward(q, tcp):
    return _chain(q)[0] @ tcp


def _turn(r):
    """Rotation matrix -> axis times angle."""
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / 2
    s, c = np.linalg.norm(v), (np.trace(r) - 1) / 2
    if s > 1e-9:
        return v * (atan2(s, c) / s)
    if c > 0:
        return np.zeros(3)
    d = np.argmax(np.diag(r))                       # exactly half a turn
    axis = (r[:, d] + np.eye(3)[d]) / np.sqrt(2 * (1 + r[d, d]))
    return axis * pi


def _solve(target, start, tcp, rounds=80):
    q = np.clip(np.array(start, float), LIMITS[:, 0], LIMITS[:, 1])
    for _ in range(rounds):
        flange, axes = _chain(q)
        now = flange @ tcp
        error = np.concatenate([target[:3, 3] - now[:3, 3], _turn(target[:3, :3] @ now[:3, :3].T)])
        if np.linalg.norm(error[:3]) < 1e-5 and np.linalg.norm(error[3:]) < 1e-4:
            return q
        j = np.array([np.concatenate([np.cross(axis, now[:3, 3] - at), axis]) for at, axis in axes]).T
        j[3:] *= 0.2                                # 0.2 rad counts as much as 4 cm
        error[3:] *= 0.2
        step = j.T @ np.linalg.solve(j @ j.T + 1e-6 * np.eye(6), error)
        q = np.clip(q + step * min(1.0, 0.5 / max(1e-9, np.abs(step).max())), LIMITS[:, 0], LIMITS[:, 1])
    return None


def inverse(target, start, tcp, only_near=False):
    """Joint angles for a target, as close to `start` as possible. None when the arm can't reach it."""
    q = _solve(target, start, tcp)
    if only_near:
        return q
    if q is not None and np.abs(q - start).max() < 2.5:
        return q
    found = [] if q is None else [q]
    turn = atan2(target[1, 3], target[0, 3])
    tries = [np.array([turn, a, b, 0, c, d]) for a in (0.0, -0.6) for b in (-0.4, 0.4) for c in (-1.3, 0.3)
             for d in (0.0, 1.5, -1.5)]
    random = np.random.default_rng(1)
    tries += [random.uniform(LIMITS[:, 0], LIMITS[:, 1]) for _ in range(20)]
    for guess in tries:
        q = _solve(target, guess, tcp, 40)
        if q is not None:
            found.append(q)
        if len(found) >= 6:
            break
    return min(found, key=lambda option: np.abs(option - start).max()) if found else None


def timed_path(points, speed):
    """Turn a list of joint positions into (duration, function of time). All joints start and stop together.

    `speed` is the percentage from set_arm_max_velocity. As on the robot, 100 % is half of the joint limits,
    and the acceleration never goes below the value for 40 %.
    """
    points = np.array(points, float)
    v = MAX_SPEED * 0.5 * speed / 100
    a = MAX_ACCELERATION * 0.5 * max(40, speed) / 100
    moves = np.abs(np.diff(points, axis=0))
    times = (moves / v).max(axis=1)                 # each piece at full speed
    keep = times > 1e-9
    if not keep.any():
        return 0.0, lambda t: points[-1]
    points = np.concatenate([points[:1], points[1:][keep]])
    moves, times = moves[keep], times[keep]
    limit = (a / np.maximum(moves / times[:, None], 1e-9)).min()
    marks = np.concatenate([[0.0], np.cumsum(times)])
    length = marks[-1]
    ramp = min(1 / limit, (length / limit) ** 0.5)  # seconds of speeding up
    top = limit * ramp
    total = length / top + ramp

    def at(t):
        t = min(max(t, 0.0), total)
        if t < ramp:
            s = limit * t * t / 2
        elif t < total - ramp:
            s = top * (t - ramp / 2)
        else:
            s = length - limit * (total - t) ** 2 / 2
        return np.array([np.interp(s, marks, points[:, i]) for i in range(points.shape[1])])

    return total, at
