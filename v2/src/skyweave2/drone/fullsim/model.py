"""The vehicle model file: every physical number of the full simulator ([X1]).

One YAML file describes one vehicle. Each parameter carries its value, its
label (CLAUDE.md label discipline) and its source, so a number can never
enter the simulator without a statement of where it came from::

    schema: skyweave.fullsim.vehicle/1
    name: cone_x
    params:
      mass_kg:
        value: 0.64
        label: Provisional
        source: "V-F6: CAD 0.527 kg + about 0.25 lb"

A ``Measured`` parameter must also name its recorded result in ``evidence``
(a path or a document reference). The loader refuses unknown parameters,
missing parameters, wrong shapes and unknown labels.

Frames: every position is in the body reference frame, FRD (x forward, y
right, z down), in metres from one fixed point on the airframe. ``com_m`` is
the centre of mass in that same frame, so a CAD update to the centre of mass
changes one parameter and every lever arm follows.

``sitl_params`` (optional) holds ArduPilot ``SIM_*`` entries for the launch
defaults file: the sensor error model ArduPilot applies itself when it runs
on the JSON backend (README.md, "Sensor errors"). Only ``SIM_*`` names are
accepted there, and only names the pinned 4.7.0 binary has (a misspelled
name would otherwise be ignored by SITL without a word).

``fc_params`` (optional) holds the settings of the flight controller that
flies this vehicle: rate gains, ``MOT_*`` and so on (finding SIM-F45). The
entries have the same form. ``check.sitl_for`` lays them over the operator's
airframe entries. ``SIM_*`` names are refused there, and so is a name that
the pinned binary did not list (``fc_params_copter_4_7_0.txt``).

This module needs only numpy and PyYAML, and it runs on Python 3.10 and 3.12
(the Isaac Sim interpreter imports it).
"""

from __future__ import annotations

import hashlib
import json
import re
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

SCHEMA = "skyweave.fullsim.vehicle/1"
LABELS = ("Chosen", "Provisional", "Measured", "Deferred", "Rejected")
VEHICLES_DIR = Path(__file__).resolve().parent / "vehicles"

# name -> shape. () is a scalar; -1 is "one row per motor" or "any row count".
PARAM_SHAPES: dict[str, tuple[int, ...]] = {
    # rigid body
    "mass_kg": (),
    "inertia_kg_m2": (3, 3),
    "com_m": (3,),
    "imu_pos_m": (3,),
    # propulsion
    "motor_pos_m": (-1, 3),
    "motor_axis": (-1, 3),
    "motor_spin_ccw": (-1,),
    "pwm_min_us": (),
    "pwm_max_us": (),
    "cmd_min": (),
    "cmd_max": (),
    "ref_voltage_v": (),
    "motor_table": (-1, 4),
    "motor_tau_up_s": (),
    "motor_tau_down_s": (),
    "rotor_inertia_kg_m2": (),
    "prop_pitch_m": (),
    "inflow_gain": (),
    "rotor_drag_coef": (),
    # aerodynamics
    "body_cda_m2": (3,),
    "cp_pos_m": (3,),
    "rot_damping_nm_s": (3,),
    # battery
    "batt_v_full": (),
    "batt_v_empty": (),
    "batt_capacity_ah": (),
    "batt_resistance_ohm": (),
    "drive_efficiency": (),
}

SIM_PARAMS_FILE = VEHICLES_DIR / "sim_params_copter_4_7_0.txt"
FC_PARAMS_FILE = VEHICLES_DIR / "fc_params_copter_4_7_0.txt"


def _names(path: Path) -> frozenset[str]:
    lines = path.read_text(encoding="utf-8").splitlines()
    return frozenset(x.strip() for x in lines if x.strip() and not x.startswith("#"))


def known_sim_params() -> frozenset[str]:
    """The ``SIM_*`` names the pinned ArduCopter 4.7.0 SITL has (read from the binary)."""
    return _names(SIM_PARAMS_FILE)


def known_fc_params() -> frozenset[str]:
    """The other names it lists: the flight controller's own (read from the binary)."""
    return _names(FC_PARAMS_FILE)


class ModelError(ValueError):
    """The vehicle file is not a valid model."""


def _frozen(a: np.ndarray) -> np.ndarray:
    a.setflags(write=False)
    return a


@dataclass(frozen=True, kw_only=True)
class VehicleModel:
    """One vehicle's numbers, ready for the force model. Arrays are read-only."""

    name: str
    mass_kg: float
    inertia_kg_m2: np.ndarray  # (3, 3) about the CoM, body FRD
    com_m: np.ndarray
    imu_pos_m: np.ndarray
    motor_pos_m: np.ndarray  # (n, 3)
    motor_axis: np.ndarray  # (n, 3) unit thrust direction on the body
    motor_spin_ccw: np.ndarray  # (n,) bool: the rotor turns counter-clockwise seen from above
    pwm_min_us: float
    pwm_max_us: float
    cmd_min: float
    cmd_max: float
    ref_voltage_v: float
    motor_table: np.ndarray  # (k, 4): command, speed rad/s, thrust N, torque N m
    motor_tau_up_s: float
    motor_tau_down_s: float
    rotor_inertia_kg_m2: float
    prop_pitch_m: float
    inflow_gain: float
    rotor_drag_coef: float
    body_cda_m2: np.ndarray
    cp_pos_m: np.ndarray
    rot_damping_nm_s: np.ndarray
    batt_v_full: float
    batt_v_empty: float
    batt_capacity_ah: float
    batt_resistance_ohm: float
    drive_efficiency: float
    labels: Mapping[str, str]
    sitl_params: Mapping[str, float]
    fc_params: Mapping[str, float]

    @property
    def n_motors(self) -> int:
        return int(self.motor_pos_m.shape[0])

    def values(self) -> dict[str, Any]:
        """Every parameter value as plain JSON types."""
        out: dict[str, Any] = {}
        for key in PARAM_SHAPES:
            v = getattr(self, key)
            out[key] = v.tolist() if isinstance(v, np.ndarray) else float(v)
        return out

    def model_id(self) -> str:
        """SHA-256 over the schema, the name, the values, the SIM entries and the
        flight-controller entries.

        Labels and sources are not in it: two files with the same numbers fly the
        same. ``fc_params`` is hashed only when it has entries, so a vehicle without
        them keeps the id it had before the key existed.
        """
        doc: dict[str, Any] = {
            "schema": SCHEMA,
            "name": self.name,
            "params": self.values(),
            "sitl_params": {k: float(v) for k, v in sorted(self.sitl_params.items())},
        }
        if self.fc_params:
            doc["fc_params"] = {k: float(v) for k, v in sorted(self.fc_params.items())}
        text = json.dumps(doc, sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(text.encode()).hexdigest()


def _entry(name: str, raw: Any) -> tuple[Any, str]:
    if not isinstance(raw, Mapping):
        raise ModelError(f"{name}: expected a mapping with value, label, source")
    unknown = set(raw) - {"value", "label", "source", "evidence"}
    if unknown:
        raise ModelError(f"{name}: unknown keys {sorted(unknown)}")
    if "value" not in raw:
        raise ModelError(f"{name}: no value")
    label = raw.get("label")
    if label not in LABELS:
        raise ModelError(f"{name}: label {label!r} is not one of {LABELS}")
    source = raw.get("source")
    if not isinstance(source, str) or not source.strip():
        raise ModelError(f"{name}: a source is required")
    if label == "Measured":
        evidence = raw.get("evidence")
        if not isinstance(evidence, str) or not evidence.strip():
            raise ModelError(f"{name}: a Measured value must name its recorded result (evidence)")
    return raw["value"], label


def _array(name: str, value: Any, shape: tuple[int, ...]) -> Any:
    if name == "motor_spin_ccw":
        if not isinstance(value, list) or not all(isinstance(b, bool) for b in value):
            raise ModelError(f"{name}: expected a list of true/false")
        return _frozen(np.array(value, dtype=bool))
    if shape == ():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ModelError(f"{name}: expected a number, got {value!r}")
        if not np.isfinite(value):
            raise ModelError(f"{name}: not finite")
        return float(value)
    try:
        arr = np.array(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ModelError(f"{name}: not a numeric array") from exc
    ok = arr.ndim == len(shape) and all(
        want in (-1, got) for want, got in zip(shape, arr.shape, strict=True)
    )
    if not ok or arr.size == 0 or not np.all(np.isfinite(arr)):
        raise ModelError(f"{name}: expected finite shape {shape}, got {arr.shape}")
    return _frozen(arr)


def _check(m: VehicleModel) -> None:
    n = m.n_motors
    if m.motor_axis.shape[0] != n or m.motor_spin_ccw.shape[0] != n:
        raise ModelError("motor_pos_m, motor_axis and motor_spin_ccw must have one row per motor")
    if not np.allclose(np.linalg.norm(m.motor_axis, axis=1), 1.0, atol=1e-6):
        raise ModelError("motor_axis rows must be unit vectors")
    for key in ("mass_kg", "ref_voltage_v", "motor_tau_up_s", "motor_tau_down_s", "prop_pitch_m",
                "batt_capacity_ah", "drive_efficiency"):  # fmt: skip
        if getattr(m, key) <= 0.0:
            raise ModelError(f"{key} must be positive")
    for key in ("rotor_inertia_kg_m2", "inflow_gain", "rotor_drag_coef", "batt_resistance_ohm"):
        if getattr(m, key) < 0.0:
            raise ModelError(f"{key} must not be negative")
    if not m.pwm_min_us < m.pwm_max_us:
        raise ModelError("pwm_min_us must be below pwm_max_us")
    if not 0.0 <= m.cmd_min < m.cmd_max <= 1.0:
        raise ModelError("need 0 <= cmd_min < cmd_max <= 1")
    if not m.batt_v_empty < m.batt_v_full:
        raise ModelError("batt_v_empty must be below batt_v_full")
    inertia = m.inertia_kg_m2
    if not np.allclose(inertia, inertia.T, atol=1e-12) or np.any(np.linalg.eigvalsh(inertia) <= 0):
        raise ModelError("inertia_kg_m2 must be symmetric and positive definite")
    t = m.motor_table
    if t.shape[0] < 2 or t[0, 0] != 0.0 or t[-1, 0] != 1.0:
        raise ModelError("motor_table needs at least 2 rows, from command 0 to command 1")
    if np.any(np.diff(t[:, 0]) <= 0) or np.any(np.diff(t[:, 1]) <= 0):
        raise ModelError("motor_table command and speed columns must rise strictly")
    if np.any(np.diff(t[:, 2]) < 0) or np.any(t[:, 1:] < 0):
        raise ModelError("motor_table thrust must not fall, and no value may be negative")
    if np.any(m.body_cda_m2 < 0) or np.any(m.rot_damping_nm_s < 0):
        raise ModelError("body_cda_m2 and rot_damping_nm_s must not be negative")


def model_from_obj(doc: Any) -> VehicleModel:
    """Build a model from a parsed vehicle file; refuse anything unexpected."""
    if not isinstance(doc, Mapping):
        raise ModelError("a vehicle file is a mapping")
    unknown = set(doc) - {"schema", "name", "params", "sitl_params", "fc_params"}
    if unknown:
        raise ModelError(f"unknown top-level keys {sorted(unknown)}")
    if doc.get("schema") != SCHEMA:
        raise ModelError(f"schema must be {SCHEMA!r}, got {doc.get('schema')!r}")
    name = doc.get("name")
    if not isinstance(name, str) or not re.fullmatch(r"[a-z0-9_]{1,32}", name):
        raise ModelError(f"name {name!r} must be 1-32 chars of a-z, 0-9, _")
    params = doc.get("params")
    if not isinstance(params, Mapping):
        raise ModelError("params must be a mapping")
    missing = set(PARAM_SHAPES) - set(params)
    extra = set(params) - set(PARAM_SHAPES)
    if missing or extra:
        raise ModelError(f"params: missing {sorted(missing)}, unknown {sorted(extra)}")
    fields: dict[str, Any] = {}
    labels: dict[str, str] = {}
    for key, shape in PARAM_SHAPES.items():
        value, labels[key] = _entry(key, params[key])
        fields[key] = _array(key, value, shape)
    sim: dict[str, float] = {}
    sim_doc = doc.get("sitl_params") or {}
    if not isinstance(sim_doc, Mapping):
        raise ModelError("sitl_params must be a mapping")
    known = known_sim_params() if sim_doc else frozenset()
    for key, raw in sim_doc.items():
        if key not in known:
            raise ModelError(f"sitl_params: {key!r} is not a SIM_* parameter of ArduCopter 4.7.0")
        if key == "SIM_RATE_HZ":
            raise ModelError("sitl_params: SIM_RATE_HZ belongs to the bridge (physics_hz)")
        value, labels[key] = _entry(key, raw)
        sim[key] = _array(key, value, ())
    fc: dict[str, float] = {}
    fc_doc = doc.get("fc_params")
    if fc_doc is None:
        fc_doc = {}
    if not isinstance(fc_doc, Mapping):
        raise ModelError("fc_params must be a mapping")
    known = known_fc_params() if fc_doc else frozenset()
    for key, raw in fc_doc.items():
        if str(key).startswith("SIM_"):
            raise ModelError(f"fc_params: {key!r} belongs in sitl_params")
        if key not in known:
            raise ModelError(f"fc_params: ArduCopter 4.7.0 does not list {key!r}")
        value, labels[key] = _entry(key, raw)
        fc[key] = _array(key, value, ())
    model = VehicleModel(name=name, labels=labels, sitl_params=sim, fc_params=fc, **fields)
    _check(model)
    return model


def load_model(path: str | Path) -> VehicleModel:
    """Load a vehicle file by path, or a packaged vehicle by bare name."""
    p = Path(path)
    if not p.suffix and not p.exists():
        p = VEHICLES_DIR / f"{p.name}.yaml"
    with open(p, encoding="utf-8") as fh:
        return model_from_obj(yaml.safe_load(fh))
