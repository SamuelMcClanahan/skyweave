"""Rotations, and the mapping between ArduPilot's frames and Isaac Sim's ([X5]).

ArduPilot: world NED (north, east, down), body FRD (forward, right, down).
Isaac Sim: world Z-up. This package fixes the Isaac world as ENU (x east,
y north, z up) and the Isaac body as FLU (x forward, y left, z up).

A quaternion here is ``(w, x, y, z)`` and rotates a body vector into the
world: ``v_world = R(q) v_body``. For ArduPilot that is the attitude of the
body in NED, which is what the JSON backend's ``quaternion`` field takes.
"""

from __future__ import annotations

import math

import numpy as np

# v_enu = NED_TO_ENU @ v_ned, and the same matrix maps back (it is its own inverse).
NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
# v_flu = FRD_TO_FLU @ v_frd, and the same matrix maps back.
FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])


def cross3(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Cross product of two 3-vectors (``numpy.cross`` is slow on single vectors)."""
    return np.array(
        [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    )


def skew(v: np.ndarray) -> np.ndarray:
    """The matrix ``S`` with ``S @ x == cross(v, x)``."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    """Rotation matrix of a unit quaternion ``(w, x, y, z)``."""
    w, x, y, z = (float(c) for c in q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def rot_to_quat(r: np.ndarray) -> np.ndarray:
    """Unit quaternion ``(w, x, y, z)`` with ``w >= 0`` of a rotation matrix."""
    t = float(r[0, 0] + r[1, 1] + r[2, 2])
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = [0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        q = [(r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s]
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        q = [(r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        q = [(r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s]
    out = np.array(q, dtype=float)
    out /= np.linalg.norm(out)
    return -out if out[0] < 0.0 else out


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def quat_integrate(q: np.ndarray, gyro_body: np.ndarray, dt: float) -> np.ndarray:
    """Turn ``q`` by the body rate ``gyro_body`` (rad/s) held for ``dt``."""
    angle = float(np.linalg.norm(gyro_body)) * dt
    if angle < 1e-12:
        dq = np.array([1.0, *(0.5 * dt * gyro_body)])
    else:
        axis = gyro_body / np.linalg.norm(gyro_body)
        dq = np.array([math.cos(angle / 2), *(math.sin(angle / 2) * axis)])
    out = quat_mul(q, dq)
    return out / np.linalg.norm(out)


def quat_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ArduPilot's 3-2-1 Euler angles (rad) to the body-in-NED quaternion."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    )


def euler_from_quat(q: np.ndarray) -> tuple[float, float, float]:
    """Roll, pitch, yaw (rad, 3-2-1) of a body-in-NED quaternion."""
    r = quat_to_rot(q)
    pitch = -math.asin(max(-1.0, min(1.0, float(r[2, 0]))))
    return (math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0]))


# -- ArduPilot (NED world, FRD body) <-> Isaac Sim (ENU world, FLU body) -------


def ned_to_enu(v: np.ndarray) -> np.ndarray:
    return NED_TO_ENU @ np.asarray(v, dtype=float)


def enu_to_ned(v: np.ndarray) -> np.ndarray:
    return NED_TO_ENU @ np.asarray(v, dtype=float)


def frd_to_flu(v: np.ndarray) -> np.ndarray:
    return FRD_TO_FLU @ np.asarray(v, dtype=float)


def flu_to_frd(v: np.ndarray) -> np.ndarray:
    return FRD_TO_FLU @ np.asarray(v, dtype=float)


def quat_ned_frd_to_enu_flu(q: np.ndarray) -> np.ndarray:
    """The same attitude, as the FLU body in the ENU world."""
    return rot_to_quat(NED_TO_ENU @ quat_to_rot(q) @ FRD_TO_FLU)


def quat_enu_flu_to_ned_frd(q: np.ndarray) -> np.ndarray:
    """The same attitude, as the FRD body in the NED world."""
    return rot_to_quat(NED_TO_ENU @ quat_to_rot(q) @ FRD_TO_FLU)


def inertia_frd_to_flu(inertia: np.ndarray) -> np.ndarray:
    """An inertia tensor about the CoM, moved from FRD axes to FLU axes."""
    return FRD_TO_FLU @ np.asarray(inertia, dtype=float) @ FRD_TO_FLU


# -- camera ---------------------------------------------------------------------

# The contract camera frame ([C3]) is x right, y down, z along the optical
# axis. A USD camera is x right, y up, and looks along -z.
CV_TO_USD_CAMERA = np.diag([1.0, -1.0, -1.0])


def usd_camera_rotation(r_body_cam: np.ndarray) -> np.ndarray:
    """Rotation of a USD camera in the FLU body, from the contract mount
    ``r_body_cam`` (camera vectors to body FRD)."""
    return FRD_TO_FLU @ np.asarray(r_body_cam, dtype=float) @ CV_TO_USD_CAMERA


def usd_camera_optics(
    f_px: float, width: int, height: int, *, horizontal_aperture: float = 20.955
) -> tuple[float, float, float]:
    """``(focalLength, horizontalAperture, verticalAperture)`` of a USD camera
    that has the pinhole focal length ``f_px`` on a ``width x height`` image
    with the principal point at the image centre."""
    return (
        f_px * horizontal_aperture / width,
        horizontal_aperture,
        horizontal_aperture * height / width,
    )
