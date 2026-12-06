"""Small dependency-free 3D math helpers used by the Gazebo world generator."""

import math

IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def vec(x, y, z):
    return (float(x), float(y), float(z))


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(a):
    return math.sqrt(dot(a, a))


def normalize(a):
    n = norm(a)
    if n < 1e-12:
        raise ValueError("cannot normalize a zero vector")
    return mul(a, 1.0 / n)


def lerp(a, b, t):
    return (a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t)


def mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def mat_vec(m, v):
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def rot_x(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def rot_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def rot_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _skew(v):
    return (
        (0.0, -v[2], v[1]),
        (v[2], 0.0, -v[0]),
        (-v[1], v[0], 0.0),
    )


def rotation_from_z(direction):
    """Return the shortest-arc rotation matrix that maps +Z onto *direction*."""
    d = normalize(direction)
    c = max(-1.0, min(1.0, d[2]))
    if c > 1.0 - 1e-9:
        return IDENTITY
    if c < -1.0 + 1e-9:
        return rot_x(math.pi)
    axis = cross((0.0, 0.0, 1.0), d)
    s = norm(axis)
    axis = mul(axis, 1.0 / s)
    k = _skew(axis)
    k2 = mat_mul(k, k)
    return tuple(
        tuple(IDENTITY[i][j] + s * k[i][j] + (1.0 - c) * k2[i][j] for j in range(3))
        for i in range(3)
    )


def rpy_from_matrix(r):
    """Convert a rotation matrix to SDF-style fixed-axis roll/pitch/yaw."""
    sy = -r[2][0]
    sy = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-7:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:  # gimbal lock
        roll = math.atan2(-r[1][2], r[1][1])
        yaw = 0.0
    return (roll, pitch, yaw)


def rpy_from_z(direction):
    return rpy_from_matrix(rotation_from_z(direction))


def yaw_to(dx, dy):
    return math.atan2(dy, dx)


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def fmt(value):
    """Format a number for SDF: no exponents, no negative zero."""
    if abs(value) < 1e-12:
        value = 0.0
    text = "{:.6f}".format(value)
    text = text.rstrip("0").rstrip(".")
    return text if text not in ("", "-0") else "0"
