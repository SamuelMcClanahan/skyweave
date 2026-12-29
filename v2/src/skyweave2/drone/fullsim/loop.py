"""A second way to fly the [S0] closed-loop scenarios, on the fullsim
reference plant ([X12], Provisional). It does not move them off SITL's own
physics; the harness loop is unchanged.

Finding SIM-F48 adds this route beside the harness loop. The flight software,
synthetic camera, script and scoring stay in ``ClosedLoop``; ArduPilot runs
on the JSON backend and ``SimBridge`` answers each servo packet from
``Simulator`` and ``ReferencePlant``.

Wind is passed to the fullsim force model, never through SITL defaults.
``plant.json`` records the varied vehicle, FC settings and bridge counters so
the run cannot be mistaken for one on SITL's own physics.
"""

from __future__ import annotations

import json
import math
import threading
from dataclasses import asdict, dataclass, replace

import numpy as np

from skyweave2.drone.fullsim.bridge import (
    DEFAULT_PHYSICS_HZ,
    BridgeCounters,
    SimBridge,
    Simulator,
)
from skyweave2.drone.fullsim.forces import Wind
from skyweave2.drone.fullsim.model import VehicleModel, load_model
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.harness.camera_sim import with_bench_timing
from skyweave2.drone.harness.environment import CONE_X
from skyweave2.drone.harness.environment import Wind as HarnessWind
from skyweave2.drone.harness.scenarios import FLTMODE_PARAMS, Script
from skyweave2.drone.harness.sitl_loop import ClosedLoop, RunResult, RunSpec
from skyweave2.drone.sitl import SitlInstance

PLANT_NAME = "fullsim-reference"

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


@dataclass(frozen=True, kw_only=True)
class PlantSpec:
    """The vehicle and reference-plant settings for one closed-loop run."""

    vehicle: str = "cone_x_tmotor"
    variation: Variation = Variation()
    physics_hz: int = DEFAULT_PHYSICS_HZ
    camera_timing: str | None = None
    camera_fps: float | None = None
    camera_latency_ms: float | None = None
    wind: HarnessWind | None = None
    replace_wind: bool = False

    def __post_init__(self) -> None:
        if self.camera_fps is not None and (
            isinstance(self.camera_fps, bool)
            or not isinstance(self.camera_fps, (int, float))
            or not math.isfinite(self.camera_fps)
            or self.camera_fps <= 0.0
        ):
            raise ValueError(
                f"camera_fps must be a finite number > 0, got {self.camera_fps!r}"
            )
        if self.camera_latency_ms is not None and (
            isinstance(self.camera_latency_ms, bool)
            or not isinstance(self.camera_latency_ms, (int, float))
            or not math.isfinite(self.camera_latency_ms)
            or self.camera_latency_ms < 0.0
        ):
            raise ValueError(
                "camera_latency_ms must be a finite number >= 0, "
                f"got {self.camera_latency_ms!r}"
            )


def plant_wind(world_wind: HarnessWind | None, seed: int) -> Wind | None:
    """Map the harness wind to the fullsim force model.

    The mean NED vector is the harness downwind velocity, with the harness
    turbulence and change time carried into ``gust_sigma`` and ``gust_tau_s``.
    The two gust processes are not the same: the harness has fast SITL
    buffeting, while fullsim uses a seeded first-order Gauss-Markov process
    per axis. This mapping is Provisional.
    """
    if world_wind is None:
        return None
    speed = float(world_wind.speed_mps)
    mean_ned = tuple(speed * component for component in world_wind.downwind_ned())
    return Wind(
        mean_ned=mean_ned,
        gust_sigma=float(world_wind.turbulence_mps),
        gust_tau_s=float(world_wind.change_tc_s),
        seed=seed,
    )


class FullsimLoop(ClosedLoop):
    """The [S0] closed loop with the fullsim reference plant as its physics."""

    def __init__(self, spec: RunSpec, plant: PlantSpec) -> None:
        super().__init__(spec)
        self.plant_spec = plant
        world = self.world
        if plant.camera_timing is not None:
            world = replace(
                world,
                camera=with_bench_timing(world.camera, plant.camera_timing),
            )
        camera_updates: dict[str, float] = {}
        if plant.camera_fps is not None:
            camera_updates["fps"] = plant.camera_fps
        if plant.camera_latency_ms is not None:
            camera_updates["latency_ms"] = plant.camera_latency_ms
        if camera_updates:
            world = replace(world, camera=replace(world.camera, **camera_updates))
        if plant.replace_wind:
            world = replace(world, wind=plant.wind)
        if world is not self.world:
            self.world = world
            self.script = Script(
                self.world,
                approve_settle_ms=self.config.mission.approve_settle_ms,
                camera_latency_ms=math.ceil(self.world.camera.latency_ms),
            )
            self._switch = self.script.initial_switch
        self.model = apply_variation(load_model(plant.vehicle), plant.variation)
        self.sim = Simulator(
            self.model,
            ReferencePlant(self.model),
            wind=plant_wind(self.world.wind, spec.seed),
            physics_hz=plant.physics_hz,
        )
        self.bridge: SimBridge | None = None
        self.bridge_counters = BridgeCounters()

    def _extra_params(self) -> dict[str, float]:
        extra = {name: float(value) for name, value in FLTMODE_PARAMS.items()}
        extra.update({name: float(value) for name, value in CONE_X.params.items()})
        extra.update({name: float(value) for name, value in self.model.fc_params.items()})
        extra.update({name: float(value) for name, value in self.model.sitl_params.items()})
        extra["SIM_RATE_HZ"] = float(self.plant_spec.physics_hz)
        return extra

    def _fc_settings(self) -> dict[str, float]:
        return {
            name: value
            for name, value in self._extra_params().items()
            if not name.startswith("SIM_")
        }

    def sitl_instance(self) -> SitlInstance:
        """SITL on the JSON backend, with fullsim's FC and sensor defaults."""
        return SitlInstance(
            self.spec.sitl_paths,
            instance=self.spec.instance,
            speedup=self.spec.speedup,
            model="JSON",
            frame_file=None,
            extra_params=self._extra_params(),
        )

    def run(self) -> RunResult:
        """Serve the bridge before SITL starts, then score through the parent."""
        spec = self.spec
        bridge = SimBridge(self.sim, instance=spec.instance)
        self.bridge = bridge
        stop = threading.Event()
        thread = threading.Thread(target=bridge.serve, args=(stop,), daemon=True)
        started = False
        try:
            thread.start()
            started = True
            result = super().run()
        finally:
            stop.set()
            try:
                if started:
                    thread.join()
            finally:
                self.bridge_counters = bridge.counters
                bridge.close()
        self._write_plant()
        return result

    def _write_plant(self) -> None:
        doc = {
            "plant": PLANT_NAME,
            "vehicle": self.model.name,
            "model_id": self.model.model_id(),
            "variation": asdict(self.plant_spec.variation),
            "physics_hz": self.plant_spec.physics_hz,
            "camera_timing": self.plant_spec.camera_timing,
            "camera_fps": self.plant_spec.camera_fps,
            "camera_latency_ms": self.plant_spec.camera_latency_ms,
            "wind": None if self.world.wind is None else self.world.wind.to_obj(),
            "fc_params": self._fc_settings(),
            "bridge_counters": asdict(self.bridge_counters),
        }
        text = json.dumps(doc, sort_keys=True, allow_nan=False) + "\n"
        (self.spec.out_dir / "plant.json").write_text(text, encoding="utf-8")


def run_fullsim(spec: RunSpec, plant: PlantSpec) -> RunResult:
    """Run one closed-loop scenario seed on the fullsim reference plant."""
    return FullsimLoop(spec, plant).run()


__all__ = [
    "PLANT_NAME",
    "FullsimLoop",
    "PlantSpec",
    "Variation",
    "apply_variation",
    "plant_wind",
    "run_fullsim",
]
