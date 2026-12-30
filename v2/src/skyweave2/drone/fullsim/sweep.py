"""Deterministic fullsim assumption sweeps ([X12], Provisional; finding SIM-F48).

The sweep varies one axis at a time, the alternative camera timings, and then
seeded random cases drawn inside all numeric ranges at once. Probe seeds are
used exclusively; a sweep is a development result, never a gate run.
"""

from __future__ import annotations

import csv
import hashlib
import itertools
import json
import math
import multiprocessing
import subprocess
import traceback
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from skyweave2.drone.fullsim.faults import Fault
from skyweave2.drone.fullsim.loop import PlantSpec, Variation, run_fullsim
from skyweave2.drone.fullsim.model import known_sim_params
from skyweave2.drone.harness.batch import plan_seeds, versions
from skyweave2.drone.harness.camera_sim import (
    BENCH_TIMING_20261221,
    CameraSimConfig,
    with_bench_timing,
)
from skyweave2.drone.harness.environment import Wind as HarnessWind
from skyweave2.drone.harness.scorecard import END_LANDED, p95
from skyweave2.drone.harness.seeds import ALL_SCENARIOS, SeedSet
from skyweave2.drone.harness.sitl_loop import RunSpec
from skyweave2.drone.packets import canonical_json
from skyweave2.drone.sitl import SitlError, SitlPaths, free_instance

SCHEMA = "skyweave.fullsim.sweep/1"

_SCALE_FIELDS = (
    "mass",
    "inertia",
    "thrust",
    "torque",
    "motor_lag",
    "body_drag",
    "rotor_drag",
)
_COM_FIELDS = {
    "com_offset_x_m": 0,
    "com_offset_y_m": 1,
    "com_offset_z_m": 2,
}
NUMERIC_AXES = _SCALE_FIELDS + tuple(_COM_FIELDS) + ("wind_mps",)
CAMERA_AXES = ("camera_fps", "camera_latency_ms")
CAMERA_JITTER_AXES = (
    "camera_latency_jitter_ms",
    "camera_latency_jitter_max_ms",
)
GRID_AXES = NUMERIC_AXES + CAMERA_AXES + CAMERA_JITTER_AXES + ("wind_from_rel_deg",)
MAX_GRID_CASES = 256

# Provisional: the sweep assumes gusts are 10 % of steady wind and settle in 2 s.
WIND_GUST_FRACTION = 0.10
WIND_CHANGE_TIME_S = 2.0

_RANDOM_CASE_STREAM = 0x53574545  # fixed stream tag for random cases
_WIND_DIRECTION_STREAM = 0x57444952  # fixed stream tag for seeded wind direction
_RETRYABLE = ("error: SitlError", "error: StartupError")

CSV_COLUMNS = (
    "case",
    "scenario",
    "seed",
)
CSV_TAIL_COLUMNS = (
    "camera_timing",
    "end_reason",
    "replay_ok",
    "passed",
    "final_state",
    "miss_m",
    "closest_approach_m",
    "error",
)
PASS_CSV_COLUMNS = (
    "range_at_commit_m",
    "along_at_commit_m",
    "closest_run_m",
    "closest_minus_commit_ms",
)

_WORKER_INSTANCE: int | None = None


@dataclass(frozen=True, kw_only=True)
class AxisSpec:
    """One numeric sweep axis and its provenance."""

    name: str
    low: float
    high: float
    scale: str
    label: str
    source: str

    def to_obj(self) -> dict[str, Any]:
        return {
            "low": float(self.low),
            "high": float(self.high),
            "scale": self.scale,
            "label": self.label,
            "source": self.source,
        }


@dataclass(frozen=True, kw_only=True)
class GridSpec:
    """The camera/vehicle grid and its provenance, in file order."""

    label: str
    source: str
    values: tuple[tuple[str, tuple[float, ...]], ...]

    def to_obj(self) -> dict[str, Any]:
        return {
            "label": self.label,
            "source": self.source,
            "values": {
                name: [float(value) for value in values]
                for name, values in self.values
            },
        }


@dataclass(frozen=True, kw_only=True)
class SweepPlan:
    """A checked sweep plan. ``axes`` and ``camera_timing`` preserve file order."""

    schema: str
    name: str
    vehicle: str
    law: str
    scenarios: tuple[str, ...]
    seeds_per_case: int
    random_cases: int
    axes: tuple[AxisSpec, ...]
    camera_timing: tuple[str | None, ...]
    grid: GridSpec | None = None
    pictures: str | None = None
    detector: str | None = None
    sensor_step: bool | None = None
    wall_scale: float | None = None

    def to_obj(self) -> dict[str, Any]:
        out = {
            "schema": self.schema,
            "name": self.name,
            "vehicle": self.vehicle,
            "law": self.law,
            "scenarios": list(self.scenarios),
            "seeds_per_case": self.seeds_per_case,
            "random_cases": self.random_cases,
            "axes": {axis.name: axis.to_obj() for axis in self.axes},
            "camera_timing": list(self.camera_timing),
        }
        if self.grid is not None:
            out["grid"] = self.grid.to_obj()
        if self.pictures is not None:
            out["pictures"] = self.pictures
        if self.detector is not None:
            out["detector"] = self.detector
        if self.sensor_step is not None:
            out["sensor_step"] = self.sensor_step
        if self.wall_scale is not None:
            out["wall_scale"] = self.wall_scale
        return out


@dataclass(frozen=True, kw_only=True)
class Case:
    """One sweep case: its numeric axis values, camera timing and vehicle."""

    name: str
    values: Mapping[str, float | None]
    camera_timing: str | None
    vehicle: str
    pictures: str | None = None
    detector: str | None = None
    sensor_step: bool | None = None
    wall_scale: float | None = None
    faults: tuple[Fault, ...] = ()

    @property
    def axis_values(self) -> Mapping[str, float | None]:
        return self.values

    def plant_spec(self, seed: int) -> PlantSpec:
        """Build the plant; absent relative wind direction is drawn from the seed."""
        scales = {}
        for name in _SCALE_FIELDS:
            value = self.values.get(name)
            scales[name] = 1.0 if value is None else float(value)
        offset = [0.0, 0.0, 0.0]
        for name, index in _COM_FIELDS.items():
            value = self.values.get(name)
            offset[index] = 0.0 if value is None else float(value)

        wind_mps = self.values.get("wind_mps")
        replace_wind = "wind_mps" in self.values and wind_mps is not None
        wind_from_rel_deg = self.values.get("wind_from_rel_deg")
        if wind_from_rel_deg is not None and not replace_wind:
            raise ValueError("wind_from_rel_deg requires wind_mps")
        wind: HarnessWind | None = None
        if replace_wind:
            speed = float(wind_mps)
            if not math.isfinite(speed) or speed < 0.0:
                raise ValueError(f"wind_mps must be finite and >= 0, got {speed!r}")
            if speed > 0.0:
                if wind_from_rel_deg is None:
                    rng = np.random.default_rng(
                        [_uint32(seed), _WIND_DIRECTION_STREAM]
                    )
                    from_deg = float(rng.uniform(0.0, 360.0))
                else:
                    from_deg = 0.0  # Resolved against the run's target in FullsimLoop.
                wind = HarnessWind(
                    speed_mps=speed,
                    from_deg=from_deg,
                    turbulence_mps=speed * WIND_GUST_FRACTION,
                    change_tc_s=WIND_CHANGE_TIME_S,
                )

        camera_fps = self.values.get("camera_fps")
        camera_latency_ms = self.values.get("camera_latency_ms")
        camera_latency_jitter_ms = self.values.get("camera_latency_jitter_ms")
        camera_latency_jitter_max_ms = self.values.get(
            "camera_latency_jitter_max_ms"
        )
        sitl_params = {
            name[len("sitl:") :]: float(value)
            for name, value in self.values.items()
            if name.startswith("sitl:") and value is not None
        }
        return PlantSpec(
            vehicle=self.vehicle,
            variation=Variation(
                **scales,
                com_offset_m=(offset[0], offset[1], offset[2]),
            ),
            camera_timing=self.camera_timing,
            camera_fps=None if camera_fps is None else float(camera_fps),
            camera_latency_ms=(
                None if camera_latency_ms is None else float(camera_latency_ms)
            ),
            camera_latency_jitter_ms=(
                None
                if camera_latency_jitter_ms is None
                else float(camera_latency_jitter_ms)
            ),
            camera_latency_jitter_max_ms=(
                None
                if camera_latency_jitter_max_ms is None
                else float(camera_latency_jitter_max_ms)
            ),
            wind=wind,
            replace_wind=replace_wind,
            wind_from_rel_deg=(
                None
                if wind_from_rel_deg is None
                else float(wind_from_rel_deg)
            ),
            pictures=self.pictures,
            detector="red" if self.detector is None else self.detector,
            sensor_step=True if self.sensor_step is None else self.sensor_step,
            sitl_params=sitl_params or None,
            wall_scale=self.wall_scale,
            faults=self.faults,
        )

    def to_obj(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "values": {
                name: None if value is None else float(value)
                for name, value in self.values.items()
            },
            "camera_timing": self.camera_timing,
        }


@dataclass(frozen=True, kw_only=True)
class RunRow:
    """One result row used by the CSV and summary writers."""

    case: str
    scenario: str
    seed: int
    values: Mapping[str, float | None] = field(default_factory=dict)
    camera_timing: str | None = None
    end_reason: str = ""
    replay_ok: bool = False
    passed: bool = False
    final_state: str | None = None
    miss_m: float | None = None
    closest_approach_m: float | None = None
    error: str | None = None
    range_at_commit_m: float | None = None
    along_at_commit_m: float | None = None
    closest_run_m: float | None = None
    closest_minus_commit_ms: int | float | None = None
    has_pass_report: bool = False
    hit: bool | None = None
    hit_in_pass: bool | None = None


@dataclass(frozen=True, kw_only=True)
class _Task:
    index: int
    case: Case
    scenario: str
    seed: int
    spec: RunSpec
    plant: PlantSpec


def _finite_number(value: Any, where: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError(f"{where} must be a finite number, got {value!r}")
    return float(value)


def _nonnegative_int(value: Any, where: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{where} must be an int >= 0, got {value!r}")
    return value


def _uint32(value: Any, where: str = "seed") -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value < 2**32:
        raise ValueError(f"{where} must be a 32-bit unsigned int, got {value!r}")
    return value


def _required_string(doc: Mapping[str, Any], key: str) -> str:
    value = doc[key]
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{key} must be a non-empty string")
    return value


def _label_source(raw: Mapping[str, Any], where: str) -> tuple[str, str]:
    label = raw["label"]
    if not isinstance(label, str) or not label.strip():
        raise ValueError(f"{where}: label must be a non-empty string")
    source = raw["source"]
    if not isinstance(source, str) or not source.strip():
        raise ValueError(f"{where}: source must be a non-empty string")
    return label, source


def _picture_options(
    raw: Mapping[str, Any], where: str
) -> tuple[str | None, str | None, bool | None]:
    """Return explicitly present picture settings without changing legacy plans."""
    pictures = raw.get("pictures") if "pictures" in raw else None
    if "pictures" in raw and pictures != "painted":
        raise ValueError(
            f"{where}: pictures must be 'painted' when set, got {pictures!r}"
        )

    detector = raw.get("detector") if "detector" in raw else None
    if "detector" in raw:
        if detector == "onnx":
            raise ValueError(
                f"{where}: detector 'onnx' is refused in a plan for now"
            )
        if detector != "red":
            raise ValueError(
                f"{where}: detector must be 'red' when set, got {detector!r}"
            )

    sensor_step = raw.get("sensor_step") if "sensor_step" in raw else None
    if "sensor_step" in raw and not isinstance(sensor_step, bool):
        raise ValueError(
            f"{where}: sensor_step must be a boolean, got {sensor_step!r}"
        )
    return pictures, detector, sensor_step


def _wall_scale(raw: Mapping[str, Any], where: str) -> float | None:
    """Return an optional Provisional wall-clock multiplier."""
    if "wall_scale" not in raw or raw["wall_scale"] is None:
        return None
    value = _finite_number(raw["wall_scale"], f"{where}: wall_scale")
    if value < 1.0:
        raise ValueError(f"{where}: wall_scale must be >= 1, got {raw['wall_scale']!r}")
    return value


def _axis_spec(name: Any, raw: Any) -> AxisSpec:
    if not isinstance(name, str) or name not in NUMERIC_AXES:
        raise ValueError(f"unknown axis name {name!r}; allowed: {', '.join(NUMERIC_AXES)}")
    if not isinstance(raw, Mapping):
        raise ValueError(f"axis {name!r} must be a mapping")
    expected = {"low", "high", "scale", "label", "source"}
    unknown = set(raw) - expected
    missing = expected - set(raw)
    if unknown or missing:
        raise ValueError(
            f"axis {name!r}: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}"
        )
    low = _finite_number(raw["low"], f"axis {name!r} low")
    high = _finite_number(raw["high"], f"axis {name!r} high")
    if low >= high:
        raise ValueError(f"axis {name!r}: low must be below high, got {low:g} >= {high:g}")
    scale = raw["scale"]
    if scale not in ("linear", "log"):
        raise ValueError(f"axis {name!r}: scale must be 'linear' or 'log', got {scale!r}")
    if scale == "log" and low <= 0.0:
        raise ValueError(f"axis {name!r}: a log axis needs low > 0")
    if name in _SCALE_FIELDS and low <= 0.0:
        raise ValueError(f"axis {name!r}: a scale factor must be > 0")
    if name == "wind_mps" and (low < 0.0 or high >= 30.0):
        raise ValueError(f"axis {name!r}: wind range must lie in [0, 30) m/s")
    label, source = _label_source(raw, f"axis {name!r}")
    return AxisSpec(
        name=name,
        low=low,
        high=high,
        scale=scale,
        label=label,
        source=source,
    )


def _grid_spec(raw: Any, axis_names: set[str]) -> GridSpec:
    if not isinstance(raw, Mapping):
        raise ValueError("grid must be a mapping")
    expected = {"label", "source", "values"}
    unknown = set(raw) - expected
    missing = expected - set(raw)
    if unknown or missing:
        raise ValueError(
            f"grid: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}"
        )
    label, source = _label_source(raw, "grid")
    raw_values = raw["values"]
    if not isinstance(raw_values, Mapping) or not raw_values:
        raise ValueError("grid values must be a non-empty mapping")

    parsed: list[tuple[str, tuple[float, ...]]] = []
    for name, raw_list in raw_values.items():
        is_sitl = isinstance(name, str) and name.startswith("sitl:")
        if not isinstance(name, str) or (name not in GRID_AXES and not is_sitl):
            raise ValueError(
                f"unknown grid axis name {name!r}; allowed: "
                f"{', '.join(GRID_AXES)}, sitl:<known SIM_*>"
            )
        if is_sitl:
            param = name[len("sitl:") :]
            if param == "SIM_RATE_HZ":
                raise ValueError(
                    "grid axis 'sitl:SIM_RATE_HZ' belongs to the bridge (physics_hz)"
                )
            if param not in known_sim_params():
                raise ValueError(
                    f"grid axis {name!r}: {param!r} is not a SIM_* parameter "
                    "of ArduCopter 4.7.0"
                )
        if name in axis_names:
            raise ValueError(f"grid axis {name!r} may not also appear in axes")
        if not isinstance(raw_list, list) or not raw_list:
            raise ValueError(f"grid axis {name!r} values must be a non-empty list")
        values: list[float] = []
        seen: set[float] = set()
        for raw_value in raw_list:
            if (
                isinstance(raw_value, bool)
                or not isinstance(raw_value, (int, float))
                or not math.isfinite(raw_value)
            ):
                raise ValueError(
                    f"grid axis {name!r} value must be a finite number, "
                    f"got {raw_value!r}"
                )
            value = float(raw_value)
            if name == "camera_fps" and value <= 0.0:
                raise ValueError(
                    f"grid axis {name!r} value must be > 0, got {raw_value!r}"
                )
            if name == "camera_latency_ms" and value < 0.0:
                raise ValueError(
                    f"grid axis {name!r} value must be >= 0, got {raw_value!r}"
                )
            if name in CAMERA_JITTER_AXES and value < 0.0:
                raise ValueError(
                    f"grid axis {name!r} value must be >= 0, got {raw_value!r}"
                )
            if name == "wind_from_rel_deg" and not 0.0 <= value < 360.0:
                raise ValueError(
                    f"grid axis {name!r} value must lie in [0, 360) degrees, "
                    f"got {raw_value!r}"
                )
            if name in _SCALE_FIELDS and value <= 0.0:
                raise ValueError(
                    f"grid axis {name!r} value must be > 0, got {raw_value!r}"
                )
            if name == "wind_mps" and (value < 0.0 or value >= 30.0):
                raise ValueError(
                    f"grid axis {name!r} value must lie in [0, 30) m/s, "
                    f"got {raw_value!r}"
                )
            if value in seen:
                raise ValueError(
                    f"grid axis {name!r} has duplicate value {raw_value!r}"
                )
            seen.add(value)
            values.append(value)
        parsed.append((name, tuple(values)))
    product = math.prod(len(values) for _, values in parsed)
    if product > MAX_GRID_CASES:
        raise ValueError(
            f"grid case product {product} exceeds the maximum of {MAX_GRID_CASES}"
        )
    names = {name for name, _ in parsed}
    if "wind_from_rel_deg" in names and "wind_mps" not in names:
        raise ValueError(
            "grid axis 'wind_from_rel_deg' requires 'wind_mps' in the same grid"
        )
    return GridSpec(label=label, source=source, values=tuple(parsed))


def _check_grid_camera(grid: GridSpec | None, timing: str | None) -> None:
    """Refuse a grid whose effective camera timing CameraSimConfig rejects."""
    if grid is None:
        return
    base = CameraSimConfig()
    if timing is not None:
        base = with_bench_timing(base, timing)
    values = dict(grid.values)
    fields = {
        "camera_fps": "fps",
        "camera_latency_ms": "latency_ms",
        "camera_latency_jitter_ms": "latency_jitter_ms",
        "camera_latency_jitter_max_ms": "latency_jitter_max_ms",
    }
    defaults = (
        base.fps,
        base.latency_ms,
        base.latency_jitter_ms,
        base.latency_jitter_max_ms,
    )
    choices = [
        values.get(grid_name, (default,))
        for grid_name, default in zip(fields, defaults, strict=True)
    ]
    for combination in itertools.product(*choices):
        updates = {
            field: value
            for field, value in zip(fields.values(), combination, strict=True)
        }
        try:
            replace(base, **updates)
        except ValueError as exc:
            detail = ", ".join(
                f"{grid_name}={value:g}"
                for grid_name, value in zip(fields, combination, strict=True)
            )
            raise ValueError(
                f"grid camera combination ({detail}) is invalid: {exc}"
            ) from exc


def plan_from_obj(doc: Any) -> SweepPlan:
    """Check a parsed plan and build :class:`SweepPlan`."""
    if not isinstance(doc, Mapping):
        raise ValueError("a sweep plan must be a mapping")
    required = {
        "schema",
        "name",
        "vehicle",
        "law",
        "scenarios",
        "seeds_per_case",
        "random_cases",
        "axes",
        "camera_timing",
    }
    expected = required | {
        "grid",
        "pictures",
        "detector",
        "sensor_step",
        "wall_scale",
    }
    unknown = set(doc) - expected
    missing = required - set(doc)
    if unknown or missing:
        raise ValueError(
            f"sweep plan: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}"
        )
    if doc["schema"] != SCHEMA:
        raise ValueError(f"schema must be {SCHEMA!r}, got {doc['schema']!r}")
    name = _required_string(doc, "name")
    vehicle = _required_string(doc, "vehicle")
    law = _required_string(doc, "law")
    pictures, detector, sensor_step = _picture_options(doc, "sweep plan")
    wall_scale = _wall_scale(doc, "sweep plan")

    raw_scenarios = doc["scenarios"]
    if not isinstance(raw_scenarios, list) or not raw_scenarios:
        raise ValueError("scenarios must be a non-empty list")
    scenarios: list[str] = []
    for scenario in raw_scenarios:
        if not isinstance(scenario, str):
            raise ValueError(f"scenario must be a string, got {scenario!r}")
        if scenario not in ALL_SCENARIOS:
            raise ValueError(
                f"unknown scenario {scenario!r}; known: {', '.join(ALL_SCENARIOS)}"
            )
        if scenario in scenarios:
            raise ValueError(f"duplicate scenario {scenario!r}")
        scenarios.append(scenario)

    seeds_per_case = _nonnegative_int(doc["seeds_per_case"], "seeds_per_case")
    random_cases = _nonnegative_int(doc["random_cases"], "random_cases")

    raw_axes = doc["axes"]
    if not isinstance(raw_axes, Mapping):
        raise ValueError("axes must be a mapping")
    axes = tuple(_axis_spec(axis_name, raw) for axis_name, raw in raw_axes.items())
    grid = (
        _grid_spec(doc["grid"], {axis.name for axis in axes})
        if "grid" in doc
        else None
    )
    if random_cases > 0 and not axes:
        raise ValueError("random_cases > 0 requires a non-empty axes mapping")

    raw_camera = doc["camera_timing"]
    if not isinstance(raw_camera, list) or not raw_camera:
        raise ValueError("camera_timing must be a non-empty list")
    camera_timing: list[str | None] = []
    for entry in raw_camera:
        if entry is not None and (
            not isinstance(entry, str) or entry not in BENCH_TIMING_20261221
        ):
            raise ValueError(
                f"unknown camera timing {entry!r}; known: null, "
                + ", ".join(sorted(BENCH_TIMING_20261221))
            )
        if entry in camera_timing:
            raise ValueError(f"duplicate camera timing {entry!r}")
        camera_timing.append(entry)
    _check_grid_camera(grid, camera_timing[0])

    return SweepPlan(
        schema=SCHEMA,
        name=name,
        vehicle=vehicle,
        law=law,
        scenarios=tuple(scenarios),
        seeds_per_case=seeds_per_case,
        random_cases=random_cases,
        axes=axes,
        camera_timing=tuple(camera_timing),
        grid=grid,
        pictures=pictures,
        detector=detector,
        sensor_step=sensor_step,
        wall_scale=wall_scale,
    )


def load_plan(path: str | Path) -> SweepPlan:
    """Load and check a YAML sweep plan."""
    try:
        with open(path, encoding="utf-8") as fh:
            raw = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise ValueError(f"{path}: invalid YAML: {exc}") from exc
    return plan_from_obj(raw)


def _base_values(plan: SweepPlan) -> dict[str, float | None]:
    values: dict[str, float | None] = {}
    for axis in plan.axes:
        if axis.name == "wind_mps":
            values[axis.name] = None
        elif axis.name in _COM_FIELDS:
            values[axis.name] = 0.0
        else:
            values[axis.name] = 1.0
    if plan.grid is not None:
        for name, _ in plan.grid.values:
            values.setdefault(name, None)
    return values


def _camera_case_name(timing: str | None) -> str:
    return f"camera-{timing if timing is not None else 'world'}"


def _case_names(plan: SweepPlan) -> list[str]:
    names = ["nominal"]
    for axis in plan.axes:
        names.extend((f"{axis.name}-low", f"{axis.name}-high"))
    names.extend(_camera_case_name(timing) for timing in plan.camera_timing[1:])
    if plan.grid is not None:
        product = math.prod(len(values) for _, values in plan.grid.values)
        names.extend(f"grid-{index:03d}" for index in range(1, product + 1))
    names.extend(f"random-{index:03d}" for index in range(1, plan.random_cases + 1))
    return names


def cases(plan: SweepPlan, seed: int) -> list[Case]:
    """Build the ordered cases for ``plan`` and a sweep seed."""
    seed = _uint32(seed)
    base = _base_values(plan)
    first_camera = plan.camera_timing[0]

    def case(name: str, values: Mapping[str, float | None], camera_timing: str | None) -> Case:
        return Case(
            name=name,
            values=values,
            camera_timing=camera_timing,
            vehicle=plan.vehicle,
            pictures=plan.pictures,
            detector=plan.detector,
            sensor_step=plan.sensor_step,
            wall_scale=plan.wall_scale,
        )

    out = [
        case("nominal", dict(base), first_camera)
    ]
    for axis in plan.axes:
        for bound, value in (("low", axis.low), ("high", axis.high)):
            values = dict(base)
            values[axis.name] = value
            out.append(case(f"{axis.name}-{bound}", values, first_camera))
    for timing in plan.camera_timing[1:]:
        out.append(case(_camera_case_name(timing), dict(base), timing))
    if plan.grid is not None:
        value_lists = [values for _, values in plan.grid.values]
        for index, combination in enumerate(
            itertools.product(*value_lists), start=1
        ):
            values = dict(base)
            for (name, _), value in zip(plan.grid.values, combination, strict=True):
                values[name] = value
            out.append(case(f"grid-{index:03d}", values, first_camera))

    rng = np.random.default_rng([seed, _RANDOM_CASE_STREAM])
    for index in range(1, plan.random_cases + 1):
        values: dict[str, float | None] = {}
        for axis in plan.axes:
            if axis.scale == "linear":
                value = float(rng.uniform(axis.low, axis.high))
            else:
                value = float(
                    math.exp(rng.uniform(math.log(axis.low), math.log(axis.high)))
                )
            values[axis.name] = value
        timing = plan.camera_timing[int(rng.integers(0, len(plan.camera_timing)))]
        out.append(case(f"random-{index:03d}", values, timing))
    return out


def plan_id(
    plan: Any,
    seed: int,
    versions: Mapping[str, str],
    git_revision: str,
) -> str:
    """SHA-256 over canonical plan, seed, versions and git revision."""
    material = {
        "plan": plan.to_obj(),
        "seed": _uint32(seed),
        "versions": dict(versions),
        "git_revision": git_revision,
    }
    return hashlib.sha256(canonical_json(material)).hexdigest()


def git_revision(repo_root: str | Path | None = None) -> str:
    """Current git revision, or ``"unknown"`` when git cannot provide one."""
    try:
        result = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=str(repo_root) if repo_root is not None else None,
            capture_output=True,
            text=True,
            check=True,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return "unknown"
    revision = result.stdout.strip()
    return revision or "unknown"


def _miss_m(card: Mapping[str, Any]) -> float | None:
    metrics = card.get("metrics")
    if not isinstance(metrics, Mapping):
        return None
    commit = metrics.get("commit_plane_miss")
    if not isinstance(commit, Mapping):
        return None
    value = commit.get("miss_m")
    return None if value is None else float(value)


def _closest_approach_m(card: Mapping[str, Any]) -> float | None:
    metrics = card.get("metrics")
    if not isinstance(metrics, Mapping):
        return None
    commit = metrics.get("commit_plane_miss")
    if not isinstance(commit, Mapping):
        return None
    value = commit.get("closest_approach_m")
    return None if value is None else float(value)


def _pass_number(value: Any) -> int | float | None:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        return None
    return value


def _pass_bool(value: Any) -> bool | None:
    return value if isinstance(value, bool) else None


def _pass_values(out_dir: Any) -> dict[str, bool | int | float | None]:
    path = Path(out_dir) / "pass.json" if isinstance(out_dir, (str, Path)) else None
    if path is None:
        return {}
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, ValueError):
        return {}
    if not isinstance(doc, Mapping):
        return {}
    return {
        "range_at_commit_m": _pass_number(doc.get("range_at_commit_m")),
        "along_at_commit_m": _pass_number(doc.get("along_at_commit_m")),
        "closest_run_m": _pass_number(doc.get("closest_run_m")),
        "closest_minus_commit_ms": _pass_number(
            doc.get("closest_minus_commit_ms")
        ),
    }


def _hit_values(out_dir: Any) -> dict[str, bool | None]:
    path = Path(out_dir) / "hit.json" if isinstance(out_dir, (str, Path)) else None
    if path is None:
        return {}
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, ValueError):
        return {}
    if not isinstance(doc, Mapping):
        return {}
    return {
        "hit": _pass_bool(doc.get("hit")),
        "hit_in_pass": _pass_bool(doc.get("hit_in_pass")),
    }


def _row_from_result(task: _Task, result: Any) -> RunRow:
    card = result.scorecard
    task_spec = getattr(task, "spec", None)
    out_dir = getattr(task_spec, "out_dir", None)
    pass_values = _pass_values(out_dir)
    hit_values = _hit_values(out_dir)
    return RunRow(
        case=task.case.name,
        scenario=task.scenario,
        seed=task.seed,
        values=dict(task.case.values),
        camera_timing=task.case.camera_timing,
        end_reason=result.end_reason,
        replay_ok=bool(result.replay_ok),
        passed=bool(card["passed"]),
        final_state=card.get("final_state"),
        miss_m=_miss_m(card),
        closest_approach_m=_closest_approach_m(card),
        error=None,
        range_at_commit_m=pass_values.get("range_at_commit_m"),
        along_at_commit_m=pass_values.get("along_at_commit_m"),
        closest_run_m=pass_values.get("closest_run_m"),
        closest_minus_commit_ms=pass_values.get("closest_minus_commit_ms"),
        has_pass_report=True,
        hit=hit_values.get("hit"),
        hit_in_pass=hit_values.get("hit_in_pass"),
    )


def _error_text(exc: BaseException) -> str:
    return f"{type(exc).__name__}: {exc}"


def _write_error(path: Path, exc: BaseException) -> None:
    try:
        path.mkdir(parents=True, exist_ok=True)
        text = "".join(traceback.format_exception(type(exc), exc, exc.__traceback__))
        (path / "error.txt").write_text(text, encoding="utf-8")
    except OSError:
        pass


def _failed_row(task: _Task, exc: BaseException, *, write_error: bool = True) -> RunRow:
    if write_error:
        _write_error(task.spec.out_dir, exc)
    reason = f"error: {_error_text(exc)}"
    pass_values = _pass_values(task.spec.out_dir)
    hit_values = _hit_values(task.spec.out_dir)
    return RunRow(
        case=task.case.name,
        scenario=task.scenario,
        seed=task.seed,
        values=dict(task.case.values),
        camera_timing=task.case.camera_timing,
        end_reason=reason,
        replay_ok=False,
        passed=False,
        final_state=None,
        miss_m=None,
        closest_approach_m=None,
        error=_error_text(exc),
        range_at_commit_m=pass_values.get("range_at_commit_m"),
        along_at_commit_m=pass_values.get("along_at_commit_m"),
        closest_run_m=pass_values.get("closest_run_m"),
        closest_minus_commit_ms=pass_values.get("closest_minus_commit_ms"),
        has_pass_report=True,
        hit=hit_values.get("hit"),
        hit_in_pass=hit_values.get("hit_in_pass"),
    )


def _init_worker(counter: Any, instance_base: int) -> None:
    global _WORKER_INSTANCE
    with counter.get_lock():
        slot = counter.value
        counter.value += 1
    _WORKER_INSTANCE = instance_base + slot


def _instance_free(instance: int) -> bool:
    try:
        return free_instance(start=instance, stop=instance + 1) == instance
    except SitlError:
        return False


def _run_task(
    task: _Task,
    fallback_start: int,
    runner: Callable[[RunSpec, PlantSpec], Any] | None = None,
) -> RunRow:
    active_runner = run_fullsim if runner is None else runner
    check_instance = active_runner is run_fullsim
    attempts = 0
    while True:
        attempts += 1
        instance = _WORKER_INSTANCE if _WORKER_INSTANCE is not None else task.spec.instance
        if check_instance and not _instance_free(instance):
            instance = free_instance(start=fallback_start, stop=fallback_start + 40)
        spec = replace(task.spec, instance=instance)
        try:
            result = active_runner(spec, task.plant)
        except Exception as exc:  # noqa: BLE001 - a raised run is one failed row
            return _failed_row(task, exc)
        if attempts < 2 and result.end_reason.startswith(_RETRYABLE):
            continue
        return _row_from_result(task, result)


def _run_tasks(
    tasks: Sequence[_Task],
    *,
    jobs: int,
    instance_base: int,
    runner: Callable[[RunSpec, PlantSpec], Any] | None = None,
    in_process: bool = False,
) -> list[RunRow]:
    """Run sweep tasks in the shared pool, or sequentially if requested."""
    if not tasks:
        return []
    rows: list[RunRow] = []
    fallback = instance_base + jobs + 10
    if in_process:
        return [_run_task(task, fallback, runner) for task in tasks]

    ctx = multiprocessing.get_context("spawn")
    counter = ctx.Value("i", 0)
    with ProcessPoolExecutor(
        max_workers=jobs,
        mp_context=ctx,
        initializer=_init_worker,
        initargs=(counter, instance_base),
    ) as pool:
        futures = {
            pool.submit(_run_task, task, fallback, runner): task for task in tasks
        }
        for future in as_completed(futures):
            task = futures[future]
            try:
                rows.append(future.result())
            except Exception as exc:  # noqa: BLE001 - keep the remaining runs
                rows.append(_failed_row(task, exc))
    return rows


def _ordered_rows(plan: SweepPlan, rows: Sequence[RunRow]) -> list[RunRow]:
    case_order = {name: index for index, name in enumerate(_case_names(plan))}
    return sorted(
        rows,
        key=lambda row: (
            case_order.get(row.case, len(case_order)),
            row.scenario,
            row.seed,
        ),
    )


def _csv_value(value: Any) -> Any:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    return value


def _include_pass_columns(
    rows: Sequence[RunRow], requested: bool | None
) -> bool:
    if requested is not None:
        return requested
    return any(
        row.has_pass_report
        or row.range_at_commit_m is not None
        or row.along_at_commit_m is not None
        or row.closest_run_m is not None
        or row.closest_minus_commit_ms is not None
        for row in rows
    )


def write_results_csv(
    path: str | Path,
    plan: SweepPlan,
    rows: Sequence[RunRow],
    *,
    include_pass_columns: bool | None = None,
) -> None:
    """Write one deterministically ordered row per run."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    axis_names = [axis.name for axis in plan.axes]
    grid_names = (
        []
        if plan.grid is None
        else [name for name, _ in plan.grid.values if name not in axis_names]
    )
    value_names = [*axis_names, *grid_names]
    with_pass = _include_pass_columns(rows, include_pass_columns)
    pass_columns = PASS_CSV_COLUMNS if with_pass else ()
    columns = (*CSV_COLUMNS, *value_names, *CSV_TAIL_COLUMNS, *pass_columns)
    with target.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=columns, lineterminator="\n")
        writer.writeheader()
        for row in _ordered_rows(plan, rows):
            record = {
                "case": row.case,
                "scenario": row.scenario,
                "seed": row.seed,
                "camera_timing": _csv_value(row.camera_timing),
                "end_reason": row.end_reason,
                "replay_ok": _csv_value(row.replay_ok),
                "passed": _csv_value(row.passed),
                "final_state": _csv_value(row.final_state),
                "miss_m": _csv_value(row.miss_m),
                "closest_approach_m": _csv_value(row.closest_approach_m),
                "error": _csv_value(row.error),
            }
            if with_pass:
                record.update(
                    {
                        "range_at_commit_m": _csv_value(row.range_at_commit_m),
                        "along_at_commit_m": _csv_value(row.along_at_commit_m),
                        "closest_run_m": _csv_value(row.closest_run_m),
                        "closest_minus_commit_ms": _csv_value(
                            row.closest_minus_commit_ms
                        ),
                    }
                )
            for name in value_names:
                record[name] = _csv_value(row.values.get(name))
            writer.writerow(record)


def _stats(
    rows: Sequence[RunRow], *, include_pass_metrics: bool
) -> dict[str, int | float | None]:
    """Summarize a row group.

    ``miss_p95_m`` and ``miss_max_m`` cover only rows that have a miss number;
    ``no_miss`` counts the rest.
    """
    misses = [row.miss_m for row in rows if row.miss_m is not None]
    closest = [
        row.closest_approach_m
        for row in rows
        if row.closest_approach_m is not None
    ]
    closest_run = [
        row.closest_run_m for row in rows if row.closest_run_m is not None
    ]
    stats: dict[str, int | float | None] = {
        "runs": len(rows),
        "passed": sum(1 for row in rows if row.passed),
        "landed": sum(1 for row in rows if row.end_reason == END_LANDED),
        "miss_p95_m": p95(misses) if misses else None,
        "miss_max_m": max(misses) if misses else None,
        "no_miss": sum(1 for row in rows if row.miss_m is None),
        "no_crossing": sum(
            1
            for row in rows
            if row.miss_m is None and row.closest_approach_m is not None
        ),
        "closest_max_m": max(closest) if closest else None,
    }
    if include_pass_metrics:
        stats.update(
            {
                "closest_run_max_m": max(closest_run) if closest_run else None,
                "closest_before_commit": sum(
                    1
                    for row in rows
                    if row.closest_minus_commit_ms is not None
                    and row.closest_minus_commit_ms < 0
                ),
                "hits": sum(1 for row in rows if row.hit is True),
                "hits_in_pass": sum(
                    1 for row in rows if row.hit_in_pass is True
                ),
                "hit_unknown": sum(1 for row in rows if row.hit is None),
            }
        )
    return stats


def summarize_rows(
    plan: SweepPlan,
    rows: Sequence[RunRow],
    *,
    include_pass_metrics: bool | None = None,
) -> dict[str, Any]:
    """Summarize rows per case and scenario, then overall.

    ``miss_p95_m`` and ``miss_max_m`` cover only rows that have a miss number;
    ``no_miss`` counts the rest. ``no_crossing`` counts rows with no miss and
    a recorded closest approach, and ``closest_max_m`` is the largest recorded
    closest approach when one exists. ``closest_run_max_m`` is the largest
    whole-pass closest range, and ``closest_before_commit`` counts negative
    closest-to-commit times. ``hits`` counts true hit judgements,
    ``hits_in_pass`` counts hits at or after the commit, and ``hit_unknown``
    counts runs whose hit report has no true/false judgement.
    """
    ordered = _ordered_rows(plan, rows)
    with_pass = _include_pass_columns(ordered, include_pass_metrics)
    by_case: dict[str, dict[str, dict[str, int | float | None]]] = {}
    for case_name in _case_names(plan):
        by_case[case_name] = {}
        for scenario in plan.scenarios:
            group = [
                row
                for row in ordered
                if row.case == case_name and row.scenario == scenario
            ]
            by_case[case_name][scenario] = _stats(
                group, include_pass_metrics=with_pass
            )
    return {
        "cases": by_case,
        "overall": _stats(ordered, include_pass_metrics=with_pass),
    }


def write_summary(
    path: str | Path,
    plan: SweepPlan,
    rows: Sequence[RunRow],
    *,
    include_pass_metrics: bool | None = None,
) -> dict[str, Any]:
    """Write and return the deterministic summary object."""
    summary = summarize_rows(
        plan, rows, include_pass_metrics=include_pass_metrics
    )
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(canonical_json(summary) + b"\n")
    return summary


def all_runs_normal(results_csv: str | Path) -> bool:
    """True when every CSV row landed and replayed exactly."""
    with open(results_csv, encoding="utf-8", newline="") as fh:
        rows = list(csv.DictReader(fh))
    return all(
        row["end_reason"] == END_LANDED and row["replay_ok"] == "true"
        for row in rows
    )


def run_sweep(
    plan: SweepPlan,
    *,
    seed: int,
    out: str | Path,
    jobs: int,
    speedup: float,
    sitl_paths: SitlPaths,
    instance_base: int,
) -> dict[str, Any]:
    """Run every case, scenario and probe seed and write the three sweep files."""
    seed = _uint32(seed)
    if isinstance(jobs, bool) or not isinstance(jobs, int) or jobs < 1:
        raise ValueError(f"jobs must be an int >= 1, got {jobs!r}")
    speedup = _finite_number(speedup, "speedup")
    if speedup <= 0.0:
        raise ValueError(f"speedup must be > 0, got {speedup!r}")
    instance_base = _nonnegative_int(instance_base, "instance_base")

    out_dir = Path(out)
    out_dir.mkdir(parents=True, exist_ok=True)
    run_versions = versions()
    revision = git_revision(Path(__file__).resolve().parent)
    case_list = cases(plan, seed)
    sweep_doc = {
        "plan": plan.to_obj(),
        "seed": seed,
        "plan_id": plan_id(plan, seed, run_versions, revision),
        "versions": run_versions,
        "cases": [case.to_obj() for case in case_list],
    }
    (out_dir / "sweep.json").write_bytes(canonical_json(sweep_doc) + b"\n")

    tasks: list[_Task] = []
    for case in case_list:
        for scenario in plan.scenarios:
            probe = sorted(plan_seeds(scenario, SeedSet.PROBE, None, plan.seeds_per_case))
            for probe_seed in probe:
                spec = RunSpec(
                    scenario=scenario,
                    seed=probe_seed,
                    seed_set=SeedSet.PROBE,
                    law=plan.law,
                    speedup=speedup,
                    jobs=jobs,
                    instance=instance_base,
                    out_dir=out_dir / case.name / scenario / str(probe_seed),
                    sitl_paths=sitl_paths,
                    versions=run_versions,
                )
                tasks.append(
                    _Task(
                        index=len(tasks),
                        case=case,
                        scenario=scenario,
                        seed=probe_seed,
                        spec=spec,
                        plant=case.plant_spec(probe_seed),
                    )
                )

    rows = _run_tasks(
        tasks,
        jobs=jobs,
        instance_base=instance_base,
    )

    ordered = _ordered_rows(plan, rows)
    write_results_csv(
        out_dir / "results.csv",
        plan,
        ordered,
        include_pass_columns=True,
    )
    return write_summary(
        out_dir / "summary.json",
        plan,
        ordered,
        include_pass_metrics=True,
    )


__all__ = [
    "CAMERA_AXES",
    "CAMERA_JITTER_AXES",
    "GRID_AXES",
    "NUMERIC_AXES",
    "WIND_CHANGE_TIME_S",
    "WIND_GUST_FRACTION",
    "AxisSpec",
    "Case",
    "GridSpec",
    "RunRow",
    "SweepPlan",
    "all_runs_normal",
    "cases",
    "git_revision",
    "load_plan",
    "plan_from_obj",
    "plan_id",
    "run_sweep",
    "summarize_rows",
    "write_results_csv",
    "write_summary",
]
