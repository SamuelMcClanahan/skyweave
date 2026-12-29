"""The plant A/B check: does another plant move like the reference plant? ([X7])

The same scripted motor commands run open loop through the reference plant
and through the plant under test (Isaac Sim's PhysX). No autopilot is in the
loop, so a difference is a difference in the physics engine or in the
adapter: a wrong frame, a wrong unit, a force that lasts more than one step,
a wrong time step, damping the engine adds by itself.

Each script starts on the ground and lifts off hard, so the short ground
phase (where the two plants differ by design) does not matter. The scripts
excite one thing each: lift, yaw, pitch, roll.

The limits are Provisional. They are wide enough for two correct
integrators and tight enough to catch a 5 % mass error (a test holds this).
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass

import numpy as np

from skyweave2.drone.fullsim.bridge import Sample, Simulator, simulate_open_loop
from skyweave2.drone.fullsim.frames import euler_from_quat

BASE = 1700  # us: well above hover, so the vehicle leaves the ground at once


def _pulse(delta: Sequence[int]) -> Callable[[float], list[int]]:
    """BASE on every motor, plus ``delta`` between 0.5 s and 0.6 s."""

    def pwm(t: float) -> list[int]:
        on = 0.5 <= t < 0.6
        return [BASE + (d if on else 0) for d in delta]

    return pwm


# name -> (PWM script, duration s). Motor order: front right, rear left, front left, rear right.
SCRIPTS: dict[str, tuple[Callable[[float], list[int]], float]] = {
    "climb": (_pulse((0, 0, 0, 0)), 1.5),
    "yaw": (_pulse((40, 40, -40, -40)), 1.2),
    "pitch": (_pulse((-20, 20, -20, 20)), 1.2),
    "roll": (_pulse((-20, 20, 20, -20)), 1.2),
}

# quantity -> (absolute limit, relative limit); the limit is abs + rel x |reference|
LIMITS: dict[str, tuple[float, float]] = {
    "pos_m": (0.02, 0.02),
    "vel_mps": (0.02, 0.02),
    "gyro_rps": (0.02, 0.02),
    "angle_rad": (0.005, 0.02),
}


@dataclass(frozen=True)
class Row:
    script: str
    quantity: str
    reference: float  # largest magnitude the reference reached
    worst_diff: float  # largest difference over the run
    limit: float
    ok: bool


def _columns(samples: list[Sample]) -> dict[str, np.ndarray]:
    return {
        "pos_m": np.array([s.state.pos_ned for s in samples]),
        "vel_mps": np.array([s.state.vel_ned for s in samples]),
        "gyro_rps": np.array([s.state.gyro_b for s in samples]),
        "angle_rad": np.unwrap(np.array([euler_from_quat(s.state.quat) for s in samples]), axis=0),
    }


def run_scripts(sim: Simulator) -> dict[str, dict[str, np.ndarray]]:
    """Every script on one simulator: script name -> motion columns."""
    return {
        name: _columns(simulate_open_loop(sim, script, duration))
        for name, (script, duration) in SCRIPTS.items()
    }


def compare_runs(
    ref: dict[str, dict[str, np.ndarray]], got: dict[str, dict[str, np.ndarray]]
) -> list[Row]:
    rows = []
    for name in SCRIPTS:
        for quantity, (abs_lim, rel_lim) in LIMITS.items():
            scale = float(np.max(np.abs(ref[name][quantity])))
            diff = float(np.max(np.abs(ref[name][quantity] - got[name][quantity])))
            limit = abs_lim + rel_lim * scale
            ok = math.isfinite(diff) and diff <= limit
            rows.append(Row(name, quantity, scale, diff, limit, ok))
    return rows


def compare(reference: Simulator, other: Simulator) -> list[Row]:
    """Run every script on both simulators and compare the motion."""
    if reference.physics_hz != other.physics_hz:
        raise ValueError("both simulators must use the same physics rate")
    return compare_runs(run_scripts(reference), run_scripts(other))


def format_rows(rows: list[Row]) -> str:
    lines = [f"{'script':8} {'quantity':10} {'reference':>10} {'worst diff':>11} {'limit':>9}  ok"]
    for r in rows:
        lines.append(
            f"{r.script:8} {r.quantity:10} {r.reference:10.4f} {r.worst_diff:11.5f} "
            f"{r.limit:9.5f}  {'PASS' if r.ok else 'FAIL'}"
        )
    return "\n".join(lines)
