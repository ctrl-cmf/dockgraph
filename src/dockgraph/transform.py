"""Rigid transforms in 3D.

A transform is a pair (R, t): a 3x3 rotation matrix and a translation.
Applying it to a point p gives R @ p + t. Composing A @ B applies B first.
"""

import math

IDENTITY_R = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


class Transform:
    __slots__ = ("R", "t")

    def __init__(self, R=IDENTITY_R, t=(0.0, 0.0, 0.0)):
        self.R = tuple(tuple(float(x) for x in row) for row in R)
        self.t = tuple(float(x) for x in t)

    def __matmul__(self, other):
        return Transform(matmul(self.R, other.R), add(self.rotate(other.t), self.t))

    def rotate(self, v):
        return matvec(self.R, v)

    def apply(self, p):
        return add(self.rotate(p), self.t)

    def inverse(self):
        rt = transpose(self.R)
        t = matvec(rt, self.t)
        return Transform(rt, tuple(-x for x in t))


def matmul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def matvec(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def transpose(a):
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(v):
    return math.sqrt(dot(v, v))


def normalize(v):
    n = norm(v)
    if n == 0:
        raise ValueError("zero vector")
    return tuple(x / n for x in v)


def from_rpy(roll, pitch, yaw):
    """Rotation from fixed-axis roll, pitch, yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def rotation_angle(R):
    """Angle of a rotation matrix, in radians."""
    trace = R[0][0] + R[1][1] + R[2][2]
    c = max(-1.0, min(1.0, (trace - 1.0) / 2.0))
    return math.acos(c)


def frame_from_normal_up(normal, up):
    """Port frame: x along the outward normal, z along up (made perpendicular to x).

    Returns the rotation whose columns are the port axes in module coordinates.
    """
    x = normalize(normal)
    d = dot(up, x)
    z = tuple(u - d * xi for u, xi in zip(up, x))
    if norm(z) < 1e-9 * max(norm(up), 1e-300):
        raise ValueError("up is parallel to the normal")
    z = normalize(z)
    y = cross(z, x)
    return tuple((x[i], y[i], z[i]) for i in range(3))
