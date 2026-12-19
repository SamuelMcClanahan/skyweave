#!/usr/bin/env python3
"""Reduce a hand-written thrust test to the numbers the simulators use.

Contract findings SIM-F4 and SIM-F5 (DRONE_CONTRACTS_D0.md section 11.7); the
procedure is step SC-05 of ``v2/docs/SIM_DATA_CAPTURE_RUNBOOK.md``.

This tool reads a CSV file and prints numbers. It talks to no hardware and
sends nothing. The ground station's motor test turns the motor (fc README
section 7, step 9); a person reads the scale and types the readings.

Input, one row per reading (``#`` starts a comment line)::

    motor,throttle_pct,scale_g,volts
    A,0,2815,25.1
    A,10,2861,25.0
    A,20,2948,24.9

``throttle_pct`` is the percent of the motor test. A row with 0 is the tare:
the scale reading with the motor stopped. Each motor needs one, and more than
one is averaged. ``volts`` is the battery voltage in that step; leave it empty
if it was not read. ``--direction down`` (the default) means that the thrust
pushes on the scale, so the reading goes up; ``up`` means that it lifts.

The model is the one that ArduCopter and its SITL use (``MOT_THST_EXPO``,
``propExpo``; frames/README.md)::

    c      = (throttle_pct / 100 - spin_min) / (spin_max - spin_min), cut to 0..1
    thrust = t_max * ((1 - e) * c + e * c^2)

``spin_min`` and ``spin_max`` come from the FC parameter baseline
(``MOT_SPIN_MIN``, ``MOT_SPIN_MAX``). The fit is a linear least squares in the
two unknowns ``t_max * (1 - e)`` and ``t_max * e``.

Every number printed is a reading or a fit. None is a label: the tool does not
write Measured, and it changes no file but ``--json``.

Usage, from the repo root (standard library only)::

    python3 v2/deploy/bench/thrust_curve.py _local/bench/<date>/SC-05-thrust.csv \\
        --mass-kg 0.64 --json _local/bench/<date>/SC-05-thrust.json

Exit 0 when every motor has a fit; 2 when the file cannot be used.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_PARAM_FILE = HERE.parent / "fc" / "skyweave_cone_x.param"
G0 = 9.80665
MIN_POINTS = 3


class ThrustFileError(ValueError):
    """The readings file or the parameter file cannot be used."""


@dataclass(frozen=True)
class Reading:
    motor: str
    throttle_pct: float
    scale_g: float
    volts: float | None


@dataclass(frozen=True)
class Fit:
    t_max_g: float
    expo: float
    rms_g: float
    points: int
    top_pct: float


def read_spin_range(param_file: Path) -> tuple[float, float]:
    """``MOT_SPIN_MIN`` and ``MOT_SPIN_MAX`` from a ``NAME,VALUE`` parameter file."""
    found: dict[str, float] = {}
    for line in param_file.read_text(encoding="utf-8").splitlines():
        name, _, value = line.strip().partition(",")
        if name in ("MOT_SPIN_MIN", "MOT_SPIN_MAX"):
            found[name] = float(value)
    if len(found) != 2:
        raise ThrustFileError(f"{param_file}: MOT_SPIN_MIN and MOT_SPIN_MAX are not both there")
    return found["MOT_SPIN_MIN"], found["MOT_SPIN_MAX"]


def read_readings(path: Path) -> list[Reading]:
    lines = [
        ln for ln in path.read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.lstrip().startswith("#")
    ]
    rows = list(csv.DictReader(lines))
    need = {"motor", "throttle_pct", "scale_g"}
    if not rows or not need <= set(rows[0]):
        raise ThrustFileError(f"{path}: the header needs motor,throttle_pct,scale_g[,volts]")
    out: list[Reading] = []
    for n, row in enumerate(rows, start=2):
        try:
            volts = (row.get("volts") or "").strip()
            reading = Reading(
                motor=row["motor"].strip(),
                throttle_pct=float(row["throttle_pct"]),
                scale_g=float(row["scale_g"]),
                volts=float(volts) if volts else None,
            )
        except (ValueError, AttributeError) as exc:
            raise ThrustFileError(f"{path}: data row {n}: {exc}") from exc
        if not reading.motor or not 0.0 <= reading.throttle_pct <= 100.0:
            raise ThrustFileError(f"{path}: data row {n}: motor name or percent out of range")
        out.append(reading)
    return out


def thrust_points(
    readings: list[Reading], direction: str
) -> dict[str, list[tuple[float, float, float | None]]]:
    """Per motor: (throttle_pct, thrust_g, volts), tare removed, tare rows left out."""
    sign = 1.0 if direction == "down" else -1.0
    by_motor: dict[str, list[Reading]] = {}
    for r in readings:
        by_motor.setdefault(r.motor, []).append(r)
    out: dict[str, list[tuple[float, float, float | None]]] = {}
    for motor, rows in by_motor.items():
        tares = [r.scale_g for r in rows if r.throttle_pct == 0.0]
        if not tares:
            raise ThrustFileError(f"motor {motor}: no tare row (throttle_pct 0)")
        tare = sum(tares) / len(tares)
        out[motor] = sorted(
            (r.throttle_pct, sign * (r.scale_g - tare), r.volts)
            for r in rows
            if r.throttle_pct > 0.0
        )
    return out


def command(throttle_pct: float, spin_min: float, spin_max: float) -> float:
    return min(1.0, max(0.0, (throttle_pct / 100.0 - spin_min) / (spin_max - spin_min)))


def fit_curve(points: list[tuple[float, float]], spin_min: float, spin_max: float) -> Fit:
    """Least squares of thrust = a c + b c^2 over the points with c > 0."""
    used = [(command(p, spin_min, spin_max), t) for p, t in points]
    used = [(c, t) for c, t in used if c > 0.0]
    if len(used) < MIN_POINTS:
        raise ThrustFileError(
            f"{len(used)} readings above MOT_SPIN_MIN; the fit needs {MIN_POINTS} or more"
        )
    s2 = sum(c**2 for c, _ in used)
    s3 = sum(c**3 for c, _ in used)
    s4 = sum(c**4 for c, _ in used)
    y1 = sum(c * t for c, t in used)
    y2 = sum(c**2 * t for c, t in used)
    det = s2 * s4 - s3 * s3
    if abs(det) < 1e-12:
        raise ThrustFileError("the readings do not span enough throttle for a fit")
    a = (y1 * s4 - y2 * s3) / det
    b = (y2 * s2 - y1 * s3) / det
    t_max = a + b
    if t_max <= 0.0:
        raise ThrustFileError("the fit gives no thrust: check --direction and the tare row")
    rms = math.sqrt(sum((a * c + b * c**2 - t) ** 2 for c, t in used) / len(used))
    return Fit(t_max, b / t_max, rms, len(used), max(p for p, _ in points))


def hover_numbers(t_max_g: float, expo: float, mass_kg: float, motors: int) -> dict[str, float]:
    """Hover point of a vehicle of ``mass_kg`` on ``motors`` equal motors."""
    fraction = mass_kg * 1000.0 / (motors * t_max_g)
    if abs(expo) < 1e-9:
        cmd = fraction
    else:
        cmd = (-(1.0 - expo) + math.sqrt((1.0 - expo) ** 2 + 4.0 * expo * fraction)) / (2.0 * expo)
    return {
        "thrust_to_weight": 1.0 / fraction,
        "hover_thrust_fraction": fraction,
        "hover_command": cmd,
    }


def reduce(
    readings: list[Reading],
    direction: str,
    spin_min: float,
    spin_max: float,
    mass_kg: float,
    motors: int,
) -> dict[str, object]:
    points = thrust_points(readings, direction)
    per_motor: dict[str, object] = {}
    pooled: list[tuple[float, float]] = []
    for motor, rows in points.items():
        pairs = [(p, t) for p, t, _ in rows]
        fit = fit_curve(pairs, spin_min, spin_max)
        pooled += pairs
        volts = [v for _, _, v in rows if v is not None]
        per_motor[motor] = {
            "t_max_g": round(fit.t_max_g, 1),
            "t_max_n": round(fit.t_max_g * G0 / 1000.0, 3),
            "expo": round(fit.expo, 3),
            "rms_g": round(fit.rms_g, 1),
            "points": fit.points,
            "top_pct": fit.top_pct,
            "volts_min": min(volts) if volts else None,
            "volts_max": max(volts) if volts else None,
            "thrust_g": [[p, round(t, 1)] for p, t in pairs],
        }
    allfit = fit_curve(pooled, spin_min, spin_max)
    return {
        "direction": direction,
        "spin_min": spin_min,
        "spin_max": spin_max,
        "mass_kg": mass_kg,
        "motors": motors,
        "per_motor": per_motor,
        "all": {
            "t_max_g": round(allfit.t_max_g, 1),
            "expo": round(allfit.expo, 3),
            "rms_g": round(allfit.rms_g, 1),
            "points": allfit.points,
            **{
                k: round(v, 3)
                for k, v in hover_numbers(allfit.t_max_g, allfit.expo, mass_kg, motors).items()
            },
        },
    }


def print_report(result: dict[str, object]) -> None:
    per_motor: dict[str, dict[str, object]] = result["per_motor"]  # type: ignore[assignment]
    print(f"direction {result['direction']}; command range {result['spin_min']}"
          f" to {result['spin_max']} (MOT_SPIN_MIN, MOT_SPIN_MAX)")
    print(f"{'motor':<6}{'t_max g':>9}{'t_max N':>9}{'expo':>7}{'rms g':>7}{'pts':>5}"
          f"{'top %':>7}{'volts':>14}")
    for motor, m in per_motor.items():
        lo, hi = m["volts_min"], m["volts_max"]
        volts = "not read" if lo is None else f"{lo:.1f}-{hi:.1f}"
        print(f"{motor:<6}{m['t_max_g']:>9}{m['t_max_n']:>9}{m['expo']:>7}{m['rms_g']:>7}"
              f"{m['points']:>5}{m['top_pct']:>7}{volts:>14}")
        if m["top_pct"] < 100.0 * float(result["spin_max"]):  # type: ignore[arg-type]
            print(f"       note: highest reading at {m['top_pct']} %; t_max is the fit's"
                  " extension above it")
        if lo is not None and (hi - lo) / hi > 0.05:  # type: ignore[operator]
            print("       note: the voltage fell more than 5 % in the run; the curve"
                  " holds that sag")
    a: dict[str, float] = result["all"]  # type: ignore[assignment]
    print(f"all motors: t_max {a['t_max_g']} g per motor, expo {a['expo']},"
          f" rms {a['rms_g']} g over {a['points']} readings")
    print(f"at {result['mass_kg']} kg on {result['motors']} motors: thrust-to-weight"
          f" {a['thrust_to_weight']}, hover thrust fraction {a['hover_thrust_fraction']},"
          f" hover command {a['hover_command']}")
    print("These are readings and a fit. They set nothing. A label is Samuel's to give.")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    ap.add_argument("readings", type=Path, help="the CSV file of scale readings")
    ap.add_argument("--direction", choices=("down", "up"), default="down",
                    help="down: the thrust pushes on the scale (default); up: it lifts")
    ap.add_argument("--mass-kg", type=float, default=0.64,
                    help="all-up mass for the hover numbers (default 0.64, V-F6, Provisional)")
    ap.add_argument("--motors", type=int, default=4)
    ap.add_argument("--param-file", type=Path, default=DEFAULT_PARAM_FILE,
                    help="where MOT_SPIN_MIN and MOT_SPIN_MAX come from")
    ap.add_argument("--json", type=Path, default=None, help="also write the result here")
    args = ap.parse_args(argv)
    try:
        spin_min, spin_max = read_spin_range(args.param_file)
        result = reduce(read_readings(args.readings), args.direction, spin_min, spin_max,
                        args.mass_kg, args.motors)
    except (ThrustFileError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print_report(result)
    if args.json is not None:
        args.json.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
