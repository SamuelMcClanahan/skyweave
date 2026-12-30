"""Fly the [S0] closed-loop scenarios on fullsim physics ([X12], Provisional).

The flight software, synthetic camera, script and scoring stay in
``ClosedLoop``. ArduPilot uses the JSON backend, with a local bridge on
``ReferencePlant`` or a bridge started by ``fullsim serve``.

Wind goes to the fullsim force model. ``plant.json`` records the vehicle,
variation, FC settings and any local bridge counters.
"""

from __future__ import annotations

import json
import math
import threading
from dataclasses import asdict, dataclass, replace

from skyweave2.drone.fullsim.bridge import (
    DEFAULT_PHYSICS_HZ,
    BridgeCounters,
    SimBridge,
    Simulator,
)
from skyweave2.drone.fullsim.forces import Wind
from skyweave2.drone.fullsim.model import load_model
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.fullsim.variation import Variation, apply_variation
from skyweave2.drone.harness.camera_sim import with_bench_timing
from skyweave2.drone.harness.environment import CONE_X
from skyweave2.drone.harness.environment import Wind as HarnessWind
from skyweave2.drone.harness.scenarios import FLTMODE_PARAMS, Script
from skyweave2.drone.harness.sitl_loop import ClosedLoop, RunResult, RunSpec
from skyweave2.drone.sitl import SitlInstance

PLANT_NAME = "fullsim-reference"


@dataclass(frozen=True, kw_only=True)
class PlantSpec:
    """The vehicle and plant settings for one closed-loop run."""

    vehicle: str = "cone_x_tmotor"
    variation: Variation = Variation()
    physics_hz: int = DEFAULT_PHYSICS_HZ
    camera_timing: str | None = None
    camera_fps: float | None = None
    camera_latency_ms: float | None = None
    wind: HarnessWind | None = None
    replace_wind: bool = False
    external: bool = False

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
    """The [S0] closed loop with a local or external fullsim bridge.

    Start an external bridge on the same instance, with the same vehicle,
    variation and ``--physics-hz``. The bridge must also supply the world's wind.
    The loop records the declared settings without checking the other process.
    """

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
        self.sim: Simulator | None = None
        self.bridge: SimBridge | None = None
        self.bridge_counters: BridgeCounters | None = None
        if not plant.external:
            self.sim = Simulator(
                self.model,
                ReferencePlant(self.model),
                wind=plant_wind(self.world.wind, spec.seed),
                physics_hz=plant.physics_hz,
            )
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
        """Fly through the harness and record the plant settings."""
        result = super().run() if self.sim is None else self._run_reference(self.sim)
        self._write_plant()
        return result

    def _run_reference(self, sim: Simulator) -> RunResult:
        bridge = SimBridge(sim, instance=self.spec.instance)
        self.bridge = bridge
        stop = threading.Event()
        thread = threading.Thread(target=bridge.serve, args=(stop,), daemon=True)
        started = False
        try:
            thread.start()
            started = True
            return super().run()
        finally:
            stop.set()
            try:
                if started:
                    thread.join()
            finally:
                self.bridge_counters = bridge.counters
                bridge.close()

    def _write_plant(self) -> None:
        doc = {
            "plant": "external" if self.plant_spec.external else PLANT_NAME,
            "vehicle": self.model.name,
            "model_id": self.model.model_id(),
            "variation": asdict(self.plant_spec.variation),
            "physics_hz": self.plant_spec.physics_hz,
            "camera_timing": self.plant_spec.camera_timing,
            "camera_fps": self.plant_spec.camera_fps,
            "camera_latency_ms": self.plant_spec.camera_latency_ms,
            "wind": None if self.world.wind is None else self.world.wind.to_obj(),
            "fc_params": self._fc_settings(),
            "bridge_counters": (
                None if self.bridge_counters is None else asdict(self.bridge_counters)
            ),
        }
        if self.plant_spec.external and self.world.wind is not None:
            doc["wind_applied_by"] = "external"
        text = json.dumps(doc, sort_keys=True, allow_nan=False) + "\n"
        (self.spec.out_dir / "plant.json").write_text(text, encoding="utf-8")


def run_fullsim(spec: RunSpec, plant: PlantSpec) -> RunResult:
    """Run one closed-loop scenario seed on fullsim physics."""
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
