"""Provisional variations of a fullsim vehicle model ([X12])."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from skyweave2.drone.fullsim.model import VehicleModel

_SCALE_FIELDS = (
    "mass",
    "inertia",
    "thrust",
    "torque",
    "motor_lag",
    "body_drag",
    "rotor_drag",
)


@dataclass(frozen=True, kw_only=True)
class Variation:
    """Scale factors and a body-frame CoM offset for a fullsim vehicle sweep."""

    mass: float = 1.0
    inertia: float = 1.0
    thrust: float = 1.0
    torque: float = 1.0
    motor_lag: float = 1.0
    body_drag: float = 1.0
    rotor_drag: float = 1.0
    com_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        for name in _SCALE_FIELDS:
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be finite and > 0, got {value!r}")
            object.__setattr__(self, name, float(value))
        offset = self.com_offset_m
        if len(offset) != 3:
            raise ValueError(f"com_offset_m must have 3 components, got {offset!r}")
        for index, value in enumerate(offset):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(f"com_offset_m[{index}] must be finite, got {value!r}")
        object.__setattr__(self, "com_offset_m", tuple(float(value) for value in offset))


def _frozen(array: np.ndarray) -> np.ndarray:
    array.setflags(write=False)
    return array


def apply_variation(model: VehicleModel, variation: Variation) -> VehicleModel:
    """Apply a :class:`Variation` to ``model`` and return a new model."""
    if variation == Variation():
        return replace(model)

    mass_kg = model.mass_kg if variation.mass == 1.0 else model.mass_kg * variation.mass
    inertia_kg_m2 = model.inertia_kg_m2
    if variation.mass != 1.0 or variation.inertia != 1.0:
        inertia_kg_m2 = _frozen(
            np.asarray(model.inertia_kg_m2, dtype=float)
            * (variation.mass * variation.inertia)
        )

    motor_table = model.motor_table
    if variation.thrust != 1.0 or variation.torque != 1.0:
        table = np.array(model.motor_table, dtype=float, copy=True)
        table[:, 2] *= variation.thrust
        table[:, 3] *= variation.torque
        motor_table = _frozen(table)

    motor_tau_up_s = model.motor_tau_up_s
    motor_tau_down_s = model.motor_tau_down_s
    if variation.motor_lag != 1.0:
        motor_tau_up_s *= variation.motor_lag
        motor_tau_down_s *= variation.motor_lag

    body_cda_m2 = model.body_cda_m2
    if variation.body_drag != 1.0:
        body_cda_m2 = _frozen(
            np.asarray(model.body_cda_m2, dtype=float) * variation.body_drag
        )

    rotor_drag_coef = model.rotor_drag_coef
    if variation.rotor_drag != 1.0:
        rotor_drag_coef *= variation.rotor_drag

    com_m = model.com_m
    if any(offset != 0.0 for offset in variation.com_offset_m):
        com_m = _frozen(
            np.asarray(model.com_m, dtype=float)
            + np.asarray(variation.com_offset_m, dtype=float)
        )

    return replace(
        model,
        mass_kg=mass_kg,
        inertia_kg_m2=inertia_kg_m2,
        com_m=com_m,
        motor_table=motor_table,
        motor_tau_up_s=motor_tau_up_s,
        motor_tau_down_s=motor_tau_down_s,
        rotor_drag_coef=rotor_drag_coef,
        body_cda_m2=body_cda_m2,
    )
