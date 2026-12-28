"""The plant interface and the reference rigid body ([X3]).

A plant is the rigid-body engine: it takes one force and one torque per
step and returns the body's motion. Two plants exist:

- :class:`ReferencePlant` (this file): a small integrator with no GPU and no
  rendering. It lets the whole chain (ArduPilot, bridge, force model) run on
  any machine, and it is the yardstick for the Isaac Sim plant.
- ``isaac_plant.IsaacPlant``: PhysX in Isaac Sim, with contact and cameras.

Both use ArduPilot's frames at the interface: NED world, FRD body. Position
is the centre of mass relative to the start point. The start point is on the
ground, so ``pos_ned[2] = 0`` means "standing on the ground".

:class:`ReferencePlant` has a flat ground at ``down = 0`` and no other
contact. A vehicle that touches the ground with less lift than its weight
stays on it: friction stops its slide and the frame settles level, and the
reported body rates and accelerations go with that motion (a jump in
attitude with no gyro signal breaks ArduPilot's EKF; seen on a landing in
wind, 2026-12-18). There is no bounce and no tip-over. Isaac Sim's PhysX
replaces this with real contact.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from skyweave2.drone.fullsim.forces import GRAVITY_MSS
from skyweave2.drone.fullsim.frames import (
    cross3,
    euler_from_quat,
    quat_from_euler,
    quat_integrate,
    quat_to_rot,
)
from skyweave2.drone.fullsim.model import VehicleModel


@dataclass(frozen=True)
class PlantState:
    """The body's motion after a step. NED world, FRD body."""

    pos_ned: np.ndarray  # m, CoM from the start point
    vel_ned: np.ndarray  # m/s
    quat: np.ndarray  # (w, x, y, z), body in NED
    gyro_b: np.ndarray  # rad/s
    accel_b: np.ndarray  # m/s^2, specific force at the CoM (what an accelerometer there reads)
    ang_accel_b: np.ndarray  # rad/s^2
    on_ground: bool


GROUND_FRICTION = 1.0  # sliding friction coefficient of the reference ground; Provisional
GROUND_LEVEL_TAU_S = 0.05  # time constant of settling level on the ground; Provisional


class Plant(Protocol):
    def reset(self) -> PlantState: ...

    def step(self, force_b: np.ndarray, torque_b: np.ndarray, dt: float) -> PlantState: ...


class ReferencePlant:
    """Semi-implicit Euler rigid body with the full inertia tensor."""

    def __init__(
        self, model: VehicleModel, *, gravity: float = GRAVITY_MSS, yaw0_rad: float = 0.0
    ) -> None:
        self.mass = model.mass_kg
        self.inertia = np.array(model.inertia_kg_m2)
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.gravity = gravity
        self.yaw0 = yaw0_rad
        self.reset()

    def reset(self) -> PlantState:
        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.quat = quat_from_euler(0.0, 0.0, self.yaw0)
        self.gyro = np.zeros(3)
        return self._rest()

    def _rest(self) -> PlantState:
        """The start state: on the ground, level, still."""
        yaw = euler_from_quat(self.quat)[2]
        self.quat = quat_from_euler(0.0, 0.0, yaw)
        self.pos[2] = 0.0
        self.vel = np.zeros(3)
        self.gyro = np.zeros(3)
        accel = np.array([0.0, 0.0, -self.gravity])
        return PlantState(
            self.pos.copy(), self.vel.copy(), self.quat.copy(), self.gyro.copy(),
            accel, np.zeros(3), True,
        )  # fmt: skip

    def _ground_step(self, dt: float) -> PlantState:
        """One step in contact: no sinking, friction stops the slide, and the
        frame settles level. The reported rates and accelerations are the ones
        that go with that motion, so an estimator that reads them stays right."""
        self.pos[2] = 0.0
        self.vel[2] = 0.0
        slide = self.vel[:2]
        speed = float(np.hypot(slide[0], slide[1]))
        accel_ned = np.array([0.0, 0.0, -self.gravity])  # specific force: the ground's push
        if speed > 0.0:
            decel = min(speed / dt, GROUND_FRICTION * self.gravity)
            accel_ned[:2] = -decel * slide / speed
            self.vel[:2] = slide + accel_ned[:2] * dt
            self.pos[:2] = self.pos[:2] + self.vel[:2] * dt
        r_nb = quat_to_rot(self.quat)
        down_b = r_nb.T @ np.array([0.0, 0.0, 1.0])
        axis = cross3(np.array([0.0, 0.0, 1.0]), down_b)  # turn body z onto world down
        sine = float(np.linalg.norm(axis))
        gyro = np.zeros(3)
        if sine > 1e-12:
            angle = math.atan2(sine, float(down_b[2]))
            gyro = axis / sine * angle * (1.0 - math.exp(-dt / GROUND_LEVEL_TAU_S)) / dt
        ang_accel = (gyro - self.gyro) / dt
        self.gyro = gyro
        self.quat = quat_integrate(self.quat, gyro, dt)
        accel_b = quat_to_rot(self.quat).T @ accel_ned
        return PlantState(
            self.pos.copy(), self.vel.copy(), self.quat.copy(), self.gyro.copy(),
            accel_b, ang_accel, True,
        )  # fmt: skip

    def step(self, force_b: np.ndarray, torque_b: np.ndarray, dt: float) -> PlantState:
        r_nb = quat_to_rot(self.quat)
        f_ned = r_nb @ force_b
        f_ned[2] += self.mass * self.gravity
        if self.pos[2] >= 0.0 and f_ned[2] >= 0.0:
            return self._ground_step(dt)
        ang_accel = self.inertia_inv @ (torque_b - cross3(self.gyro, self.inertia @ self.gyro))
        self.vel = self.vel + f_ned / self.mass * dt
        self.pos = self.pos + self.vel * dt
        self.gyro = self.gyro + ang_accel * dt
        self.quat = quat_integrate(self.quat, self.gyro, dt)
        if self.pos[2] > 0.0:  # went through the ground this step: stop on it
            self.pos[2] = 0.0
            self.vel[2] = min(self.vel[2], 0.0)
        return PlantState(
            self.pos.copy(), self.vel.copy(), self.quat.copy(), self.gyro.copy(),
            np.asarray(force_b, dtype=float) / self.mass, ang_accel, False,
        )  # fmt: skip
