"""Fly the [S0] closed-loop scenarios on fullsim physics ([X12], Provisional).

The flight software, frame scheduling, script and scoring stay in
``ClosedLoop``. ArduPilot uses the JSON backend, with a local bridge on
``ReferencePlant`` or a bridge started by ``fullsim serve``. The local bridge
also supports the Provisional painted camera and percepd ([X14]).

Wind goes to the fullsim force model. ``plant.json`` records the vehicle,
variation, FC settings and any local bridge counters. ``pass.json`` records
the true approach around the committed pass. ``detect.json`` summarizes the
packets and stage times for a picture run.
Provisional timed SIM_* changes ([X15]) use the harness's SERIAL0 pilot link
and are recorded in ``faults.json`` with FC ``STATUSTEXT`` messages seen after
the first write.
"""

from __future__ import annotations

import hashlib
import json
import math
import threading
from collections.abc import Iterable, Mapping, Sequence
from contextlib import nullcontext, suppress
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.core import CoreOutput
from skyweave2.drone.fullsim.bridge import (
    DEFAULT_PHYSICS_HZ,
    BridgeCounters,
    SimBridge,
    Simulator,
)
from skyweave2.drone.fullsim.faults import Fault, FaultScheduler, FaultWrite, wire_value
from skyweave2.drone.fullsim.forces import Wind
from skyweave2.drone.fullsim.model import VehicleModel, known_sim_params, load_model
from skyweave2.drone.fullsim.percepd_feed import RedBlobBackend
from skyweave2.drone.fullsim.picture_camera import PictureCamera, PictureRuntime
from skyweave2.drone.fullsim.picture_service import PictureClient, PictureError
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.fullsim.variation import Variation, apply_variation
from skyweave2.drone.harness.camera_sim import CameraSimConfig, mount_with_error, with_bench_timing
from skyweave2.drone.harness.environment import CONE_X
from skyweave2.drone.harness.environment import Wind as HarnessWind
from skyweave2.drone.harness.scenarios import FLTMODE_PARAMS, Script, World
from skyweave2.drone.harness.scorecard import TruthSample
from skyweave2.drone.harness.seeds import SeedSet
from skyweave2.drone.harness.sitl_loop import ClosedLoop, RunResult, RunSpec
from skyweave2.drone.packets import MissionStatePacket
from skyweave2.drone.percepd.detect import BackendError
from skyweave2.drone.recording import Stream, read_records
from skyweave2.drone.sitl import PilotLink, SitlInstance, SitlPaths

PLANT_NAME = "fullsim-reference"
PICTURE_WALL_SCALE = 8.0
"""Provisional wall-clock allowance multiplier for painted-picture runs."""
RENDERED_WALL_SCALE = 40.0
"""Provisional wall-clock allowance multiplier for bridge-rendered pictures."""

_PARAM_RETRY_MS = 250
_PARAM_MAX_ATTEMPTS = 4
_FC_TEXT_LIMIT = 200


@dataclass
class _ParamExchange:
    write: FaultWrite
    read_launch: bool
    attempts: int = 0
    last_sent_ms: int = 0


class _FaultPilot:
    """Tap the same SERIAL0 batch that the harness consumes."""

    def __init__(self, pilot: PilotLink) -> None:
        self._pilot = pilot
        self.param_values: list[Any] = []
        self.status_texts: list[Any] = []

    def poll(self) -> list[Any]:
        messages = self._pilot.poll()
        # Saving a vector parameter can return all three axes in one batch.
        self.param_values = [msg for msg in messages if msg.get_type() == "PARAM_VALUE"]
        self.status_texts = [msg for msg in messages if msg.get_type() == "STATUSTEXT"]
        return messages

    def __getattr__(self, name: str) -> Any:
        return getattr(self._pilot, name)


@dataclass(frozen=True, kw_only=True)
class PlantSpec:
    """The vehicle and plant settings for one closed-loop run."""

    vehicle: str = "cone_x_tmotor"
    variation: Variation = Variation()
    physics_hz: int = DEFAULT_PHYSICS_HZ
    camera_timing: str | None = None
    camera_fps: float | None = None
    camera_latency_ms: float | None = None
    camera_latency_jitter_ms: float | None = None
    camera_latency_jitter_max_ms: float | None = None
    wind: HarnessWind | None = None
    replace_wind: bool = False
    external: bool = False
    wind_from_rel_deg: float | None = None
    pictures: str | None = None
    detector: str = "red"
    detector_model: Path | None = None
    sensor_step: bool = True
    sitl_params: Mapping[str, float] | None = None
    faults: tuple[Fault, ...] = ()
    wall_scale: float | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.faults, tuple) or any(
            not isinstance(fault, Fault) for fault in self.faults
        ):
            raise ValueError("faults must be a tuple of Fault values")
        if self.pictures not in (None, "painted", "rendered"):
            raise ValueError(
                f"pictures must be None, 'painted' or 'rendered', got {self.pictures!r}"
            )
        if self.pictures == "rendered" and not self.external:
            raise ValueError("pictures must be used with --external for rendered pictures")
        if self.pictures == "painted" and self.external:
            raise ValueError("painted pictures are unavailable with --external")
        if self.detector not in ("red", "onnx"):
            raise ValueError(f"detector must be 'red' or 'onnx', got {self.detector!r}")
        if not isinstance(self.sensor_step, bool):
            raise ValueError("sensor_step must be a bool")
        if self.wall_scale is not None:
            if (
                isinstance(self.wall_scale, bool)
                or not isinstance(self.wall_scale, (int, float))
                or not math.isfinite(self.wall_scale)
                or self.wall_scale < 1.0
            ):
                raise ValueError(
                    "wall_scale must be a finite number >= 1, "
                    f"got {self.wall_scale!r}"
                )
            object.__setattr__(self, "wall_scale", float(self.wall_scale))
        if self.detector_model is not None and not isinstance(self.detector_model, Path):
            raise ValueError("detector_model must be a Path")
        if self.detector == "onnx":
            if self.detector_model is None:
                raise ValueError("--detector onnx needs --model PATH")
            if self.pictures is None:
                raise ValueError("--detector onnx needs --pictures painted or rendered")
        if self.detector == "red" and self.detector_model is not None:
            raise ValueError("--model requires --detector onnx")
        if self.sitl_params is not None:
            if not isinstance(self.sitl_params, Mapping):
                raise ValueError(
                    f"sitl_params must be a mapping, got {self.sitl_params!r}"
                )
            known = known_sim_params()
            validated: dict[str, float] = {}
            for name, value in self.sitl_params.items():
                if name == "SIM_RATE_HZ":
                    raise ValueError(
                        "sitl_params: SIM_RATE_HZ belongs to the bridge (physics_hz)"
                    )
                if not isinstance(name, str) or name not in known:
                    raise ValueError(
                        f"sitl_params: {name!r} is not a SIM_* parameter of "
                        "ArduCopter 4.7.0"
                    )
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                ):
                    raise ValueError(
                        f"sitl_params: {name!r} must be a finite number, got {value!r}"
                    )
                validated[name] = float(value)
            object.__setattr__(self, "sitl_params", validated)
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
        for name in (
            "camera_latency_jitter_ms",
            "camera_latency_jitter_max_ms",
        ):
            value = getattr(self, name)
            if value is not None and (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0.0
            ):
                raise ValueError(
                    f"{name} must be a finite number >= 0, got {value!r}"
                )
        rel = self.wind_from_rel_deg
        if rel is not None:
            if not self.replace_wind:
                raise ValueError("wind_from_rel_deg requires replace_wind=True")
            if (
                isinstance(rel, bool)
                or not isinstance(rel, (int, float))
                or not math.isfinite(rel)
                or not 0.0 <= rel < 360.0
            ):
                raise ValueError(
                    "wind_from_rel_deg must be a finite number in [0, 360), "
                    f"got {rel!r}"
                )

    @property
    def effective_wall_scale(self) -> float:
        """Provisional wall-clock allowance multiplier for this plant."""
        if self.wall_scale is not None:
            return self.wall_scale
        if self.pictures == "rendered":
            return RENDERED_WALL_SCALE
        return PICTURE_WALL_SCALE if self.pictures == "painted" else 1.0


def _target_bearing_deg(world: World) -> float | None:
    """Bearing to the target at time zero, clockwise from north."""
    target = next((obj for obj in world.scene if obj.name == world.target), None)
    if target is None:
        raise ValueError(f"world has no target named {world.target!r}")
    position = np.asarray(target.position(0), dtype=float)
    if position.shape != (3,) or not np.all(np.isfinite(position)):
        raise ValueError("target position at time zero must be 3 finite numbers")
    north, east = float(position[0]), float(position[1])
    if math.hypot(north, east) == 0.0:
        return None
    return math.degrees(math.atan2(east, north)) % 360.0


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


def _finite_number(value: Any) -> float | None:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        return None
    return float(value)


def _finite_time(value: Any) -> int | float | None:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        return None
    return value


def _vector(value: Any) -> tuple[float, float, float] | None:
    try:
        values = tuple(value)
    except TypeError:
        return None
    if len(values) != 3:
        return None
    numbers: list[float] = []
    for item in values:
        number = _finite_number(item)
        if number is None:
            return None
        numbers.append(number)
    return numbers[0], numbers[1], numbers[2]


@dataclass(frozen=True, kw_only=True)
class _PassSample:
    t_ms: int | float
    position: tuple[float, float, float]
    target: tuple[float, float, float] | None
    velocity: tuple[float, float, float] | None


def _truth_sample(sample: Any, target: str | None) -> _PassSample | None:
    """Return one sample's usable values, or ``None`` when it is malformed."""
    try:
        t_ms = _finite_time(sample.t_ms)
        pose = _vector(sample.pose.pos_ned)
        objects = sample.objects
        target_pos = _vector(objects[target]) if isinstance(objects, Mapping) else None
        velocity = _vector(sample.vel_ned)
    except (AttributeError, KeyError, TypeError):
        return None
    if t_ms is None or pose is None:
        return None
    return _PassSample(
        t_ms=t_ms,
        position=pose,
        target=target_pos,
        velocity=velocity,
    )


def _nearest_sample(
    samples: Sequence[_PassSample],
    t_ms: float | None,
) -> _PassSample | None:
    if t_ms is None or not samples:
        return None
    return min(samples, key=lambda sample: abs(sample.t_ms - t_ms))


def pass_report(
    samples: Sequence[TruthSample],
    target: str | None,
    engaged_t_ms: int | None,
    commit_t_ms: int | None,
    pass_end_t_ms: int | None,
) -> dict[str, Any]:
    """Describe the true approach to the target around one committed pass."""
    engaged_t_ms = _finite_time(engaged_t_ms)
    commit_t_ms = _finite_time(commit_t_ms)
    pass_end_t_ms = _finite_time(pass_end_t_ms)
    try:
        sample_list = list(samples)
    except TypeError:
        sample_list = []
    valid: list[_PassSample] = []
    for sample in sample_list:
        item = _truth_sample(sample, target)
        if item is not None:
            valid.append(item)

    engage = _nearest_sample(valid, engaged_t_ms)
    commit = _nearest_sample(valid, commit_t_ms)
    used_samples: set[int] = set()

    range_at_commit_m = None
    speed_at_commit_mps = None
    if commit is not None:
        if commit.target is not None:
            delta = tuple(
                commit.position[axis] - commit.target[axis] for axis in range(3)
            )
            range_at_commit_m = math.sqrt(sum(value * value for value in delta))
            used_samples.add(id(commit))
        if commit.velocity is not None:
            speed_at_commit_mps = math.sqrt(
                sum(value * value for value in commit.velocity)
            )
            used_samples.add(id(commit))

    along_at_commit_m = None
    if engage is not None and commit is not None:
        if engage.target is not None and commit.target is not None:
            toward_target_ne = (
                engage.target[0] - engage.position[0],
                engage.target[1] - engage.position[1],
            )
            length = math.hypot(*toward_target_ne)
            if length > 0.0:
                separation_ne = (
                    commit.target[0] - commit.position[0],
                    commit.target[1] - commit.position[1],
                )
                along_at_commit_m = (
                    separation_ne[0] * toward_target_ne[0]
                    + separation_ne[1] * toward_target_ne[1]
                ) / length
                used_samples.update((id(engage), id(commit)))

    closest_run_m = None
    closest_run_t_ms = None
    if engaged_t_ms is not None and pass_end_t_ms is not None:
        window = [
            item
            for item in valid
            if engaged_t_ms <= item.t_ms <= pass_end_t_ms
            and item.target is not None
        ]
        if window:
            used_samples.update(id(item) for item in window)
            closest = min(
                window,
                key=lambda item: sum(
                    (item.position[axis] - item.target[axis]) ** 2
                    for axis in range(3)
                ),
            )
            if closest.target is not None:
                closest_run_m = math.sqrt(
                    sum(
                        (closest.position[axis] - closest.target[axis]) ** 2
                        for axis in range(3)
                    )
                )
                closest_run_t_ms = closest.t_ms

    closest_minus_commit_ms = None
    if closest_run_t_ms is not None and commit_t_ms is not None:
        difference = closest_run_t_ms - commit_t_ms
        if isinstance(difference, float) and difference.is_integer():
            closest_minus_commit_ms = int(difference)
        else:
            closest_minus_commit_ms = difference

    return {
        "target": target,
        "engaged_t_ms": engaged_t_ms,
        "commit_t_ms": commit_t_ms,
        "pass_end_t_ms": pass_end_t_ms,
        "range_at_commit_m": range_at_commit_m,
        "along_at_commit_m": along_at_commit_m,
        "speed_at_commit_mps": speed_at_commit_mps,
        "closest_run_m": closest_run_m,
        "closest_run_t_ms": closest_run_t_ms,
        "closest_minus_commit_ms": closest_minus_commit_ms,
        "samples": len(used_samples),
    }


def hit_report(
    samples: Sequence[TruthSample],
    target: str | None,
    engaged_t_ms: int | None,
    commit_t_ms: int | None,
    pass_end_t_ms: int | None,
    target_radius_m: float | None,
) -> dict[str, Any]:
    """Report whether the reference point enters the target's sphere.

    ``hit`` is true when the vehicle's reference point (the position SITL
    reports) is inside the balloon's sphere: no farther than ``target_radius_m``
    from the target's position in the same truth sample. It ignores the
    vehicle's own size, so this is the cautious reading. Samples come at about
    50 a second, so a pass at 2.5 m/s is seen every 5 cm. Provisional.
    """
    engaged_t_ms = _finite_time(engaged_t_ms)
    commit_t_ms = _finite_time(commit_t_ms)
    pass_end_t_ms = _finite_time(pass_end_t_ms)
    radius = _finite_number(target_radius_m)
    if radius is not None and radius <= 0.0:
        radius = None
    try:
        sample_list = list(samples)
    except TypeError:
        sample_list = []
    valid = [
        item
        for sample in sample_list
        if (item := _truth_sample(sample, target)) is not None
    ]
    window = (
        [
            item
            for item in valid
            if engaged_t_ms <= item.t_ms <= pass_end_t_ms
            and item.target is not None
        ]
        if engaged_t_ms is not None and pass_end_t_ms is not None
        else []
    )

    hit = None
    hit_t_ms = None
    if radius is not None and window:
        hits = [
            item
            for item in window
            if math.dist(item.position, item.target) <= radius
        ]
        hit = bool(hits)
        if hits:
            hit_t_ms = min(item.t_ms for item in hits)

    hit_minus_commit_ms = None
    if hit_t_ms is not None and commit_t_ms is not None:
        difference = hit_t_ms - commit_t_ms
        if isinstance(difference, float) and difference.is_integer():
            hit_minus_commit_ms = int(difference)
        else:
            hit_minus_commit_ms = difference

    hit_in_pass = None
    if hit is not None and commit_t_ms is not None:
        hit_in_pass = bool(
            hit and hit_minus_commit_ms is not None and hit_minus_commit_ms >= 0
        )

    return {
        "target": target,
        "target_radius_m": radius,
        "hit": hit,
        "hit_t_ms": hit_t_ms,
        "hit_minus_commit_ms": hit_minus_commit_ms,
        "hit_in_pass": hit_in_pass,
    }


def target_radius_m(world: Any) -> float | None:
    """Return half the target's smaller declared dimension, when available."""
    try:
        target = world.target
        if not isinstance(target, str):
            return None
        scene_target = next(
            (
                obj
                for obj in world.scene
                if getattr(obj, "name", None) == target
            ),
            None,
        )
        if scene_target is None:
            return None
        width_m = _finite_number(getattr(scene_target, "width_m", None))
        height_m = _finite_number(getattr(scene_target, "height_m", None))
        if (
            width_m is None
            or height_m is None
            or width_m <= 0.0
            or height_m <= 0.0
        ):
            return None
        return min(width_m, height_m) / 2.0
    except Exception:  # noqa: BLE001 - missing scene data leaves the radius null
        return None


def mission_event_times(
    packets: Iterable[MissionStatePacket],
) -> tuple[int | None, int | None, int | None]:
    """The first engaged, commit and pass-end event times in mission state packets.

    The times are the events' own stamps, on the clock of the companion that
    made the packets. An error while reading keeps the times already found.
    """
    engaged_t_ms = None
    commit_t_ms = None
    pass_end_t_ms = None
    try:
        for packet in packets:
            for event in packet.events:
                if engaged_t_ms is None and event.name.startswith("engaged:"):
                    engaged_t_ms = int(event.t)
                if commit_t_ms is None and event.name.startswith("commit:"):
                    commit_t_ms = int(event.t)
                if pass_end_t_ms is None and event.name.startswith("transition:TOUCH->"):
                    pass_end_t_ms = int(event.t)
    except Exception:  # noqa: BLE001 - keep any event times already read
        pass
    return engaged_t_ms, commit_t_ms, pass_end_t_ms


def _mission_times(result: Any) -> tuple[int | None, int | None, int | None]:
    """Read engaged, commit and pass-end event times from mission records."""
    recording = getattr(result, "recording", None)
    if not isinstance(recording, (str, Path)):
        return None, None, None
    return mission_event_times(
        record.packet
        for record in read_records(recording)
        if record.stream is Stream.MISSION_STATE
        and isinstance(record.packet, MissionStatePacket)
    )


def fullsim_sitl_params(
    model: VehicleModel,
    physics_hz: int,
    sitl_params: Mapping[str, float] | None = None,
) -> dict[str, float]:
    """The launch defaults a fullsim flight gives SITL ([F1]: a defaults file only).

    In this order, later entries winning: the mode switch, the cone airframe's
    FC entries, the vehicle model's FC and simulator entries, the run's extra
    ``SIM_*`` entries, and the physics rate. The closed loop ([X12]) and the
    process rehearsal ([X17]) both fly these.
    """
    extra = {name: float(value) for name, value in FLTMODE_PARAMS.items()}
    extra.update({name: float(value) for name, value in CONE_X.params.items()})
    extra.update({name: float(value) for name, value in model.fc_params.items()})
    extra.update({name: float(value) for name, value in model.sitl_params.items()})
    extra.update({name: float(value) for name, value in (sitl_params or {}).items()})
    extra["SIM_RATE_HZ"] = float(physics_hz)
    return extra


def fullsim_sitl(
    sitl_paths: SitlPaths,
    *,
    instance: int,
    speedup: float,
    extra_params: Mapping[str, float],
) -> SitlInstance:
    """SITL on the JSON backend with the given launch defaults."""
    return SitlInstance(
        sitl_paths,
        instance=instance,
        speedup=speedup,
        model="JSON",
        frame_file=None,
        extra_params=extra_params,
    )


class FullsimLoop(ClosedLoop):
    """The [S0] closed loop with a local or external fullsim bridge.

    Start an external bridge on the same instance, with the same vehicle,
    variation and ``--physics-hz``. The bridge must also supply the world's wind.
    The loop records the declared plant settings. With rendered pictures it
    also negotiates the true camera with the other process.
    """

    def __init__(self, spec: RunSpec, plant: PlantSpec) -> None:
        if plant.pictures is not None and spec.seed_set is not SeedSet.PROBE:
            raise ValueError("picture runs require probe seeds")
        if plant.faults and spec.seed_set is not SeedSet.PROBE:
            raise ValueError("timed faults require probe seeds")
        super().__init__(spec)
        self.plant_spec = plant
        self.target_bearing_deg = _target_bearing_deg(self.world)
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
        if plant.camera_latency_jitter_ms is not None:
            camera_updates["latency_jitter_ms"] = plant.camera_latency_jitter_ms
        if plant.camera_latency_jitter_max_ms is not None:
            camera_updates["latency_jitter_max_ms"] = (
                plant.camera_latency_jitter_max_ms
            )
        if camera_updates:
            world = replace(world, camera=replace(world.camera, **camera_updates))
        if plant.replace_wind:
            wind = plant.wind
            if wind is not None and plant.wind_from_rel_deg is not None:
                if self.target_bearing_deg is None:
                    raise ValueError(
                        "wind_from_rel_deg needs a target away from the start point"
                    )
                wind = replace(
                    wind,
                    from_deg=(
                        self.target_bearing_deg + plant.wind_from_rel_deg
                    )
                    % 360.0,
                )
            world = replace(world, wind=wind)
        if world is not self.world:
            self.world = world
            self.script = Script(
                self.world,
                approve_settle_ms=self.config.mission.approve_settle_ms,
                camera_latency_ms=math.ceil(self.world.camera.latency_ms),
            )
            self._switch = self.script.initial_switch
        self.model = apply_variation(load_model(plant.vehicle), plant.variation)
        self.fault_scheduler = FaultScheduler(plant.faults) if plant.faults else None
        self.fc_texts: list[dict[str, Any]] = []
        self._param_exchanges: dict[str, _ParamExchange] = {}
        self._launch_values: dict[str, float] = {}
        if plant.faults:
            extra = self._extra_params()
            # SitlInstance writes the launch defaults using the :g format.
            self._launch_values = {
                fault.name: float(f"{extra[fault.name]:g}")
                for fault in plant.faults
                if fault.name in extra
            }
        self.sim: Simulator | None = None
        self.bridge: SimBridge | None = None
        self.bridge_counters: BridgeCounters | None = None
        self.picture_gate = threading.Lock() if plant.pictures == "painted" else None
        self.picture_client: PictureClient | None = None
        self.picture_runtime: PictureRuntime | None = None
        self.detector_model_sha256: str | None = None
        if plant.pictures is not None:
            if plant.detector_model is None:
                self.picture_runtime = PictureRuntime(RedBlobBackend())
            else:
                from skyweave2.drone.percepd.detect import DetectConfig
                from skyweave2.drone.percepd.layouts import LAYOUTS
                from skyweave2.drone.percepd.onnx_backend import OnnxBackend

                try:
                    digest = hashlib.sha256()
                    with plant.detector_model.open("rb") as model_file:
                        for chunk in iter(lambda: model_file.read(1024 * 1024), b""):
                            digest.update(chunk)
                    self.detector_model_sha256 = digest.hexdigest()
                except OSError as exc:
                    raise BackendError(f"cannot read detector model: {exc}") from exc
                self.picture_runtime = PictureRuntime(
                    OnnxBackend(plant.detector_model, LAYOUTS["yolox"], DetectConfig(), threads=1)
                )
        if not plant.external:
            self.sim = Simulator(
                self.model,
                ReferencePlant(self.model),
                wind=plant_wind(self.world.wind, spec.seed),
                physics_hz=plant.physics_hz,
            )
            self.bridge_counters = BridgeCounters()

    def _apply(self, out: CoreOutput, t: int) -> None:
        super()._apply(out, t)
        if self.fault_scheduler is not None:
            for packet in out.mission_states:
                self.fault_scheduler.observe(packet.mission_state, packet.t)

    def _poll_pilot(self) -> None:
        if self.fault_scheduler is None:
            return super()._poll_pilot()
        if not isinstance(self.pilot, _FaultPilot):
            self.pilot = _FaultPilot(self.pilot)
        super()._poll_pilot()
        for msg in self.pilot.param_values:
            if (msg.get_srcSystem(), msg.get_srcComponent()) == self.fc_ids:
                self._fault_param_value(msg)
        first_write_ms = min(
            (
                write.sent_ms
                for write in self.fault_scheduler.writes
                if write.sent_ms is not None
            ),
            default=None,
        )
        if first_write_ms is None:
            return  # also before the FC link exists, when there is no time yet
        t_ms = self._sim_now()
        if t_ms is None or t_ms < first_write_ms:
            return
        for msg in self.pilot.status_texts:
            if len(self.fc_texts) >= _FC_TEXT_LIMIT:
                break
            if (msg.get_srcSystem(), msg.get_srcComponent()) != self.fc_ids:
                continue
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("utf-8", errors="replace")
            self.fc_texts.append({"t_ms": t_ms, "text": str(text)})

    def _fault_param_value(self, msg: Any) -> None:
        name = msg.param_id
        if isinstance(name, bytes):
            name = name.split(b"\0", 1)[0].decode("ascii", errors="replace")
        exchange = self._param_exchanges.get(name)
        if exchange is None or not math.isfinite(msg.param_value):
            return
        write = exchange.write
        if exchange.read_launch:
            self._launch_values[name] = msg.param_value
        elif msg.param_value == wire_value(write.value):
            t_ms = self._sim_now()
            assert t_ms is not None and self.fault_scheduler is not None
            self.fault_scheduler.confirmed(write, t_ms)
        else:
            return
        del self._param_exchanges[name]

    def _pilot_periodic(self, sim_now: int) -> None:
        super()._pilot_periodic(sim_now)
        scheduler = self.fault_scheduler
        if scheduler is None:
            return
        restoring = {write.name for write in scheduler.due(sim_now) if write.restore}
        for name, exchange in tuple(self._param_exchanges.items()):
            write = exchange.write
            # An unacknowledged write may have taken effect. Give its restore
            # priority at the end of the hold and stop retrying the old value.
            if name in restoring and not exchange.read_launch and not write.restore:
                write.error = "restore due before confirmation"
            elif sim_now - exchange.last_sent_ms < _PARAM_RETRY_MS:
                continue
            elif exchange.attempts < _PARAM_MAX_ATTEMPTS:
                self._send_fault_parameter(exchange, sim_now)
                continue
            elif exchange.read_launch:
                scheduler.skip(write, "launch value unconfirmed")
            else:
                write.error = "write unconfirmed"
            del self._param_exchanges[name]

        # Wait for a launch value or an earlier write to the same name
        # before advancing the order of fault starts. A due restore can
        # proceed while a different name is waiting for a reply.
        start_blocked = False
        for write in scheduler.due(sim_now):
            name = write.name
            in_flight = name in self._param_exchanges
            if write.restore:
                if in_flight:
                    continue
            elif start_blocked or in_flight or name in restoring:
                start_blocked = True
                continue
            exchange = _ParamExchange(write, read_launch=name not in self._launch_values)
            self._send_fault_parameter(exchange, sim_now)
            self._param_exchanges[name] = exchange
            start_blocked |= exchange.read_launch

    def _send_fault_parameter(self, exchange: _ParamExchange, t_ms: int) -> None:
        write = exchange.write
        param_id = write.name.encode("ascii")
        if exchange.read_launch:
            self.pilot.send(mavlink2.MAVLink_param_request_read_message(*self.fc_ids, param_id, -1))
        else:
            self.pilot.send(mavlink2.MAVLink_param_set_message(
                *self.fc_ids, param_id, write.value, mavlink2.MAV_PARAM_TYPE_REAL32,
            ))
            assert self.fault_scheduler is not None
            self.fault_scheduler.sent(write, t_ms, self._launch_values[write.name])
        exchange.last_sent_ms = t_ms
        exchange.attempts += 1

    def _loop(self, wall_limit_s: float) -> None:
        super()._loop(wall_limit_s * self.plant_spec.effective_wall_scale)

    def _picture_camera(self, config: CameraSimConfig, t0_ms: int) -> PictureCamera:
        assert self.picture_runtime is not None
        return PictureCamera(
            config,
            seed=self.spec.seed,
            runtime=self.picture_runtime,
            target=self.world.target,
            sensor_step=self.plant_spec.sensor_step,
            nominal=self.world.camera_model,
            t0_ms=t0_ms,
            picture_client=self.picture_client,
        )

    def _start_camera(self, t: int) -> None:
        if self.picture_runtime is None:
            return super()._start_camera(t)
        self.camera = self._picture_camera(self.world.camera, t)
        self._frame_k = 0

    def _apply_dropouts(self) -> None:
        if self.picture_runtime is None:
            return super()._apply_dropouts()
        if len(self.script.dropouts) == self._dropouts_applied or self.camera is None:
            return
        windows = tuple((w.start_ms, w.end_ms) for w in self.script.dropouts)
        config = replace(self.world.camera, dropout_windows_ms=windows)
        self.camera = self._picture_camera(config, self.camera.t0_ms)
        self._dropouts_applied = len(windows)

    def _deliver_frame(self, t: int) -> None:
        # Truth is already available when the harness calls this. Hold the bridge
        # through delivery so the FC cannot advance while this frame is processed.
        if self.picture_client is not None:
            try:
                super()._deliver_frame(t)
            except BaseException:
                # Preserve the delivery error if the service has already gone away.
                with suppress(PictureError):
                    self.picture_client.release()
                raise
            else:
                self.picture_client.release()
            return
        with self.picture_gate if self.picture_gate is not None else nullcontext():
            super()._deliver_frame(t)

    def _extra_params(self) -> dict[str, float]:
        return fullsim_sitl_params(
            self.model, self.plant_spec.physics_hz, self.plant_spec.sitl_params
        )

    def _fc_settings(self) -> dict[str, float]:
        return {
            name: value
            for name, value in self._extra_params().items()
            if not name.startswith("SIM_")
        }

    def sitl_instance(self) -> SitlInstance:
        """SITL on the JSON backend, with fullsim's FC and sensor defaults."""
        return fullsim_sitl(
            self.spec.sitl_paths,
            instance=self.spec.instance,
            speedup=self.spec.speedup,
            extra_params=self._extra_params(),
        )

    def run(self) -> RunResult:
        """Fly through the harness and record the plant settings."""
        if self.plant_spec.pictures == "rendered":
            true_cam = mount_with_error(
                self.world.camera_model, self.world.camera.boresight_error_rad
            )
            self.picture_client = PictureClient(self.spec.instance, true_cam)
        try:
            result = super().run() if self.sim is None else self._run_reference(self.sim)
        finally:
            if self.picture_client is not None:
                self.picture_client.close()
        self._write_plant()
        self._write_faults()
        self._write_pass(result)
        self._write_detect()
        self._write_hit(result)
        return result

    def _run_reference(self, sim: Simulator) -> RunResult:
        bridge = SimBridge(sim, instance=self.spec.instance, step_gate=self.picture_gate)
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
            "camera_latency_jitter_ms": self.plant_spec.camera_latency_jitter_ms,
            "camera_latency_jitter_max_ms": (
                self.plant_spec.camera_latency_jitter_max_ms
            ),
            "wind": None if self.world.wind is None else self.world.wind.to_obj(),
            "target_bearing_deg": self.target_bearing_deg,
            "wind_from_rel_deg": self.plant_spec.wind_from_rel_deg,
            "fc_params": self._fc_settings(),
            "bridge_counters": (
                None if self.bridge_counters is None else asdict(self.bridge_counters)
            ),
        }
        if self.plant_spec.external and self.world.wind is not None:
            doc["wind_applied_by"] = "external"
        if self.plant_spec.pictures is not None:
            doc.update(
                pictures=self.plant_spec.pictures,
                detector=self.plant_spec.detector,
                sensor_step=self.plant_spec.sensor_step,
                box_noise_applied=False,
            )
            if self.detector_model_sha256 is not None:
                doc["detector_model_sha256"] = self.detector_model_sha256
        if self.picture_client is not None:
            doc["picture_service"] = self.picture_client.hello
        if self.plant_spec.sitl_params:
            doc["sitl_params"] = {
                name: float(value)
                for name, value in self.plant_spec.sitl_params.items()
            }
        if self.plant_spec.faults:
            doc["faults"] = [fault.to_text() for fault in self.plant_spec.faults]
        # Only a given scale is written: the default of a route is not a setting.
        if self.plant_spec.wall_scale is not None:
            doc["wall_scale"] = self.plant_spec.wall_scale
        text = json.dumps(doc, sort_keys=True, allow_nan=False) + "\n"
        (self.spec.out_dir / "plant.json").write_text(text, encoding="utf-8")

    def _write_faults(self) -> None:
        if self.fault_scheduler is None:
            return
        try:
            doc = {
                "status": "Provisional",
                "faults": [fault.to_text() for fault in self.plant_spec.faults],
                "writes": [asdict(write) for write in self.fault_scheduler.writes],
                "fc_texts": self.fc_texts,
            }
            text = json.dumps(doc, sort_keys=True, allow_nan=False) + "\n"
            (self.spec.out_dir / "faults.json").write_text(text, encoding="utf-8")
        except Exception:  # noqa: BLE001 - reporting must not raise after a run
            return

    def _write_detect(self) -> None:
        if self.picture_runtime is None:
            return
        try:
            doc = self.picture_runtime.report()
            text = json.dumps(doc, sort_keys=True, allow_nan=False) + "\n"
            (self.spec.out_dir / "detect.json").write_text(text, encoding="utf-8")
        except Exception:  # noqa: BLE001 - reporting must not raise after a run
            return

    def _write_pass(self, result: Any) -> None:
        """Write the approach report without changing the run result."""
        try:
            engaged_t_ms, commit_t_ms, pass_end_t_ms = _mission_times(result)
            target = self.world.target if isinstance(self.world.target, str) else None
            try:
                doc = pass_report(
                    self.truth_samples,
                    target,
                    engaged_t_ms,
                    commit_t_ms,
                    pass_end_t_ms,
                )
            except Exception:  # noqa: BLE001 - retain a valid null report
                doc = pass_report((), target, None, None, None)
            text = json.dumps(doc, sort_keys=True, allow_nan=False) + "\n"
            (self.spec.out_dir / "pass.json").write_text(text, encoding="utf-8")
        except Exception:  # noqa: BLE001 - reporting must not raise after a run
            return

    def _write_hit(self, result: Any) -> None:
        """Write the hit report without changing the run result."""
        try:
            engaged_t_ms, commit_t_ms, pass_end_t_ms = _mission_times(result)
            target = self.world.target if isinstance(self.world.target, str) else None
            radius = target_radius_m(self.world)
            try:
                doc = hit_report(
                    self.truth_samples,
                    target,
                    engaged_t_ms,
                    commit_t_ms,
                    pass_end_t_ms,
                    radius,
                )
            except Exception:  # noqa: BLE001 - retain a valid null report
                doc = hit_report((), target, None, None, None, radius)
            text = json.dumps(doc, sort_keys=True, allow_nan=False) + "\n"
            (self.spec.out_dir / "hit.json").write_text(text, encoding="utf-8")
        except Exception:  # noqa: BLE001 - reporting must not raise after a run
            return


def run_fullsim(spec: RunSpec, plant: PlantSpec) -> RunResult:
    """Run one closed-loop scenario seed on fullsim physics."""
    return FullsimLoop(spec, plant).run()


__all__ = [
    "PLANT_NAME",
    "FullsimLoop",
    "PlantSpec",
    "Variation",
    "apply_variation",
    "fullsim_sitl",
    "fullsim_sitl_params",
    "hit_report",
    "mission_event_times",
    "pass_report",
    "plant_wind",
    "run_fullsim",
]
