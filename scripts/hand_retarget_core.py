"""Quest hand tracking -> robot hand joints, without ROS (unit-testable).

Input: 26 joint poses in Unity XR Hands order (XRHandJointID - 1), positions in metres, any
common frame. Sources give a closure in [0, 1] (0 = open hand, 1 = closed); each robot joint maps
it linearly between its open and close values. EN02-OP: per-finger flexion angles; YUBI:
thumb-index pinch distance.
"""

import math

import numpy as np

# XR Hands joint order (Wrist = 0, Palm = 1, then 4-5 joints per finger, metacarpal to tip)
WRIST, PALM = 0, 1
THUMB = (2, 3, 4, 5)  # metacarpal, proximal, distal, tip
INDEX = (6, 7, 8, 9, 10)  # metacarpal, proximal, intermediate, distal, tip
MIDDLE = (11, 12, 13, 14, 15)
RING = (16, 17, 18, 19, 20)
LITTLE = (21, 22, 23, 24, 25)
N_JOINTS = 26


def bend(p, a, b, c):
    """Unsigned angle [deg] between bones a->b and b->c (0 = straight)."""
    u, v = p[b] - p[a], p[c] - p[b]
    nu, nv = np.linalg.norm(u), np.linalg.norm(v)
    if nu < 1e-6 or nv < 1e-6:
        return 0.0
    return math.degrees(math.acos(float(np.clip(np.dot(u, v) / (nu * nv), -1.0, 1.0))))


def human_features(p):
    """Flexion angles [deg] and pinch distance [m] from a (26, 3) position array."""
    p = np.asarray(p, dtype=float)
    f = {'pinch': float(np.linalg.norm(p[THUMB[3]] - p[INDEX[4]]))}
    f['thumb_mcp'] = bend(p, *THUMB[0:3])
    f['thumb_ip'] = bend(p, *THUMB[1:4])
    for name, j in (('index', INDEX), ('middle', MIDDLE), ('ring', RING), ('little', LITTLE)):
        f[f'{name}_mcp'] = bend(p, *j[0:3])
        f[f'{name}_pip'] = bend(p, *j[1:4])
        f[f'{name}_dip'] = bend(p, *j[2:5])
    return f


def closure(features, source, lo, hi):
    """Closure in [0, 1]: angles close as they grow, the pinch distance closes as it shrinks."""
    x = features[source]
    c = (x - lo) / (hi - lo) if hi != lo else 0.0
    if source == 'pinch':
        c = 1.0 - c
    return min(1.0, max(0.0, c))


def per_side(value, side):
    """Config values are a number or {left: x, right: y}."""
    return value[side] if isinstance(value, dict) else value


class HandRetargeter:
    """Joint targets for one robot hand from XR hand joint positions.

    cfg: one entry of config/hands/<hand>.yaml (joint_prefix, joints, optional modes).
    """

    def __init__(self, cfg, side, mode=None, overrides=None):
        self.side = side
        self.prefix = cfg['joint_prefix'].format(side=side)
        self.joints = cfg['joints']
        self.modes = cfg.get('modes', {})
        self.mode = mode or (next(iter(self.modes)) if self.modes else None)
        for joint, values in (overrides or {}).items():
            self.joints[joint].update(values)

    def set_mode(self, mode):
        if mode not in self.modes:
            raise ValueError(f'unknown mode {mode!r}, have {list(self.modes)}')
        self.mode = mode

    def names(self):
        fixed = list(self.modes[self.mode]) if self.mode else []
        return [self.prefix + j for j in fixed + list(self.joints)]

    def __call__(self, positions):
        """Return (joint names, positions [rad], features)."""
        f = human_features(positions)
        q = [per_side(v, self.side) for v in (self.modes[self.mode].values() if self.mode else [])]
        for spec in self.joints.values():
            c = closure(f, spec['source'], *spec['range'])
            q_open, q_close = per_side(spec['open'], self.side), per_side(spec['close'], self.side)
            q.append(q_open + c * (q_close - q_open))
        return self.names(), q, f

    def grip(self, closure):
        """Return (joint names, positions [rad]): every joint at one closure (0 open, 1 closed)."""
        c = min(1.0, max(0.0, float(closure)))
        q = [per_side(v, self.side) for v in (self.modes[self.mode].values() if self.mode else [])]
        for spec in self.joints.values():
            q_open, q_close = per_side(spec['open'], self.side), per_side(spec['close'], self.side)
            q.append(q_open + c * (q_close - q_open))
        return self.names(), q


class LowPass:
    """First-order filter per element; alpha = weight of the new sample (1 = no filtering)."""

    def __init__(self, alpha):
        self.alpha, self.y = alpha, None

    def __call__(self, x):
        x = np.asarray(x, dtype=float)
        self.y = (
            x if self.y is None or self.y.shape != x.shape else self.y + self.alpha * (x - self.y)
        )
        return self.y

    def reset(self):
        self.y = None


def quat_to_matrix(q):
    """(x, y, z, w) -> 3x3."""
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def rpy_to_matrix(r, p, y):
    """Fixed-axis roll-pitch-yaw (URDF): Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def transform(xyz, rot):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rot, xyz
    return t


def floating_joints(t, previous=None):
    """6 virtual joint values (x, y, z, roll, pitch, yaw) of the floating mount for pose t (4x4).

    The chain is Tx Ty Tz Rx(roll) Ry(pitch) Rz(yaw), i.e. intrinsic X-Y-Z. Angles are unwrapped
    toward
    previous so a target near +-pi does not jump by 2 pi.
    """
    r = t[:3, :3]
    pitch = math.asin(max(-1.0, min(1.0, r[0, 2])))
    if abs(r[0, 2]) < 0.999999:
        roll = math.atan2(-r[1, 2], r[2, 2])
        yaw = math.atan2(-r[0, 1], r[0, 0])
    else:  # gimbal lock: put all of it into roll
        roll, yaw = math.atan2(r[2, 1], r[1, 1]), 0.0
    ang = [roll, pitch, yaw]
    if previous is not None:
        ang = [a + 2 * math.pi * round((p - a) / (2 * math.pi)) for a, p in zip(ang, previous[3:])]
    return [float(t[0, 3]), float(t[1, 3]), float(t[2, 3])] + ang


class PoseFilter:
    """First-order filter of a 4x4 pose: position as LowPass, orientation by normalized lerp of quaternions."""

    def __init__(self, alpha):
        self.alpha, self.p, self.q = alpha, None, None

    def __call__(self, t):
        p, q = np.asarray(t[:3, 3], dtype=float), np.asarray(matrix_to_quat(t[:3, :3]), dtype=float)
        if self.p is None:
            self.p, self.q = p, q
        else:
            q = q if np.dot(q, self.q) >= 0.0 else -q  # same hemisphere
            self.p = self.p + self.alpha * (p - self.p)
            self.q = self.q + self.alpha * (q - self.q)
            self.q /= np.linalg.norm(self.q)
        return self.p, self.q

    def reset(self):
        self.p = self.q = None


def matrix_to_quat(r):
    """3x3 -> (x, y, z, w)."""
    w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    return [x, y, z, w]


def pose_msg(p, q, frame, stamp):
    """geometry_msgs/PoseStamped of position p and quaternion q (x, y, z, w)."""
    from geometry_msgs.msg import PoseStamped
    out = PoseStamped()
    out.header.frame_id, out.header.stamp = frame, stamp
    out.pose.position.x, out.pose.position.y, out.pose.position.z = (float(v) for v in p)
    o = out.pose.orientation
    o.x, o.y, o.z, o.w = (float(v) for v in q)
    return out


def intrinsic_xyz_matrix(roll, pitch, yaw):
    """Return Rx(roll) Ry(pitch) Rz(yaw), the rotation the floating mount builds.

    Inverse of floating_joints.
    """
    return rpy_to_matrix(roll, 0, 0) @ rpy_to_matrix(0, pitch, 0) @ rpy_to_matrix(0, 0, yaw)


def _rot(axis, angle):
    a = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def _chain(base, direction, axis, lengths, flex_deg):
    """Joint positions of a finger: bone i is turned by sum(flex[:i]) about axis."""
    pts, d, p = (
        [np.asarray(base, dtype=float)],
        np.asarray(direction, dtype=float),
        np.asarray(base, dtype=float),
    )
    d = d / np.linalg.norm(d)
    for length, flex in zip(lengths, flex_deg):
        d = _rot(axis, math.radians(flex)) @ d
        p = p + length * d
        pts.append(p)
    return pts


def synthetic_hand(grip, side='right'):
    """Return (26, 3) XR Hands joint positions in the wrist frame for grip 0 (flat) .. 1 (fist).

    Wrist frame: x forward, palm down (-z).

    A stand-in for Quest hand tracking in tests and demos; not an anatomical model.
    """
    s = 1.0 if side == 'right' else -1.0  # thumb on +y for the right hand
    p = np.zeros((N_JOINTS, 3))
    p[PALM] = [0.045, 0.0, 0.0]
    fingers = ((INDEX, 0.020), (MIDDLE, 0.0), (RING, -0.018), (LITTLE, -0.034))
    for joints, y in fingers:
        y *= s
        flex = [0.0, 85.0 * grip, 95.0 * grip, 60.0 * grip]  # meta straight, then MCP, PIP, DIP
        pts = _chain(
            [0.0, y * 0.4, 0.0], [0.07, y * 0.6, 0.0], [0, 1, 0], [0.07, 0.04, 0.025, 0.02], flex
        )
        p[list(joints)] = pts
    # thumb: from the wrist's thumb side toward the index, curling about the palm normal toward the
    # index tip
    flex = [0.0, 50.0 * grip, 65.0 * grip]
    axis = [0.25, 0.0, s * -1.0]
    thumb = np.array(
        _chain([0.015, s * 0.02, -0.01], [0.7, s * 0.7, -0.15], axis, [0.045, 0.035, 0.03], flex)
    )
    # slide the whole thumb toward the index tip as the grip closes: bend angles unchanged, pinch
    # shrinks
    p[list(THUMB)] = thumb + 0.9 * grip * (p[INDEX[4]] + [0.0, 0.0, -0.008] - thumb[-1])
    return p
