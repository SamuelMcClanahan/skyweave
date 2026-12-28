"""A free balloon as a second body: lift, drag and the air it moves ([X8]).

The rigid-body engine integrates the balloon as it does the vehicle. This
module gives the load. A balloon is so light that the air matters more than
its own mass:

- Net lift ``F``: buoyancy minus weight (N, up is positive). The engine's
  gravity is switched off for this body, because buoyancy and weight are one
  number here.
- Drag of a sphere: ``-0.5 rho Cd A |v_rel| v_rel``, with ``v_rel`` the
  balloon's velocity minus the air's.
- Added mass: a sphere that speeds up must also speed up half the air it
  displaces. The engine gets the body mass ``mass + 0.5 rho V``.
  (Simplification: the term belongs to the acceleration relative to the air.
  Here the air's own acceleration in a gust is left out.)

All vectors are NED. The default numbers are those of
``harness.targets.FreeBalloon`` and are assumptions, not records: a 0.28 m
balloon, 5 g with its helium, 0.09 N of net lift. With them the rise is
2.25 m/s and the time constant 0.30 s, as there.

Not modelled (finding SIM-F31): the rotor wash near the vehicle, a tether,
a balloon that is not round, and contact with the vehicle.

:class:`ReferenceBalloon` integrates the same load with no engine, so the
numbers can be checked on any machine.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

SPHERE_CD = 0.47  # a smooth sphere below its drag crisis (a textbook value)


@dataclass(frozen=True, kw_only=True)
class BalloonModel:
    diameter_m: float = 0.28
    mass_kg: float = 0.005
    net_lift_n: float = 0.09
    cd: float = SPHERE_CD

    def __post_init__(self) -> None:
        for name in ("diameter_m", "mass_kg", "cd"):
            v = getattr(self, name)
            if not (math.isfinite(v) and v > 0.0):
                raise ValueError(f"{name} must be a finite number > 0, got {v!r}")
        if not math.isfinite(self.net_lift_n):
            raise ValueError("net_lift_n must be finite")

    @property
    def area_m2(self) -> float:
        return math.pi * self.diameter_m**2 / 4.0

    @property
    def volume_m3(self) -> float:
        return math.pi * self.diameter_m**3 / 6.0

    def body_mass_kg(self, air_density: float) -> float:
        """The mass the engine integrates: the balloon and the air that moves with it."""
        return self.mass_kg + 0.5 * air_density * self.volume_m3

    def drag_factor(self, air_density: float) -> float:
        """``0.5 rho Cd A`` (N per (m/s)^2)."""
        return 0.5 * air_density * self.cd * self.area_m2

    def rise_mps(self, air_density: float) -> float:
        """End speed upward in still air (negative: it sinks)."""
        speed = math.sqrt(abs(self.net_lift_n) / self.drag_factor(air_density))
        return math.copysign(speed, self.net_lift_n)

    def force_ned(
        self, vel_ned: np.ndarray, wind_ned: np.ndarray, air_density: float
    ) -> np.ndarray:
        """The load on the balloon (N, NED), without gravity."""
        v_rel = np.asarray(vel_ned, dtype=float) - np.asarray(wind_ned, dtype=float)
        drag = -self.drag_factor(air_density) * float(np.linalg.norm(v_rel)) * v_rel
        return drag + np.array([0.0, 0.0, -self.net_lift_n])


class ReferenceBalloon:
    """The balloon with no engine: semi-implicit Euler at the physics rate.

    The drag is taken at the new speed (``v' = (v + a_free dt) / (1 + k |v_rel| dt / m)``
    about the air's velocity), so the step is stable for any step length.
    """

    def __init__(
        self,
        model: BalloonModel,
        *,
        pos_ned: tuple[float, float, float],
        vel_ned: tuple[float, float, float] = (0.0, 0.0, 0.0),
        air_density: float = 1.225,
    ) -> None:
        self.model = model
        self.air_density = air_density
        self._start = (np.asarray(pos_ned, dtype=float), np.asarray(vel_ned, dtype=float))
        self.reset()

    def reset(self) -> None:
        self.pos_ned = self._start[0].copy()
        self.vel_ned = self._start[1].copy()

    def step(self, wind_ned: np.ndarray, dt: float) -> np.ndarray:
        """Advance by ``dt``; returns the new position. Stops at the ground (down = 0)."""
        m = self.model.body_mass_kg(self.air_density)
        k = self.model.drag_factor(self.air_density)
        wind = np.asarray(wind_ned, dtype=float)
        v_rel = self.vel_ned - wind
        lift = np.array([0.0, 0.0, -self.model.net_lift_n])
        v_rel = (v_rel + lift / m * dt) / (1.0 + k * float(np.linalg.norm(v_rel)) * dt / m)
        self.vel_ned = v_rel + wind
        self.pos_ned = self.pos_ned + self.vel_ned * dt
        if self.pos_ned[2] > 0.0:
            self.pos_ned[2] = 0.0
            self.vel_ned = np.zeros(3)
        return self.pos_ned
