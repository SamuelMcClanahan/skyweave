"""X series: closed-loop scenarios on the fullsim reference plant ([X12], Provisional).

Finding SIM-F48 is the move of the [S0] closed loop from SITL's built-in
vehicle physics to the fullsim reference plant. The fast tests bind no socket
and start no SITL; the one slow test is for the pinned Linux SITL.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
import pytest

from skyweave2.drone.fullsim.bridge import BridgeCounters
from skyweave2.drone.fullsim.forces import Wind as FullsimWind
from skyweave2.drone.fullsim.loop import (
    FullsimLoop,
    PlantSpec,
    Variation,
    apply_variation,
    plant_wind,
    run_fullsim,
)
from skyweave2.drone.fullsim.model import VehicleModel, load_model
from skyweave2.drone.harness.batch import DEFAULT_SPEEDUP
from skyweave2.drone.harness.camera_sim import BENCH_TIMING_20261221
from skyweave2.drone.harness.environment import CONE_X
from skyweave2.drone.harness.environment import Wind as HarnessWind
from skyweave2.drone.harness.scenarios import FLTMODE_PARAMS, build_world
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import RunSpec
from skyweave2.drone.sitl import SitlPaths, free_instance


@pytest.fixture(scope="module")
def tmotor_model() -> VehicleModel:
    return load_model("cone_x_tmotor")


@pytest.fixture()
def probe_spec(tmp_path: Path) -> RunSpec:
    paths = SitlPaths(binary=Path("arducopter"), parm=Path("copter.parm"))
    return RunSpec(
        scenario="P2",
        seed=probe_seeds("P2", 1)[0],
        seed_set=SeedSet.PROBE,
        out_dir=tmp_path,
        sitl_paths=paths,
    )


def test_x12_plant_spec_defaults_are_the_nominal_tmotor_vehicle() -> None:
    """[X12] (Provisional), finding SIM-F48: the loop defaults to the T-Motor
    vehicle, no variation, and the bridge's existing 1200 Hz physics rate."""
    from skyweave2.drone.fullsim.bridge import DEFAULT_PHYSICS_HZ

    spec = PlantSpec()
    assert spec.vehicle == "cone_x_tmotor"
    assert spec.variation == Variation()
    assert spec.physics_hz == DEFAULT_PHYSICS_HZ


def test_x12_default_variation_keeps_the_model_id(tmotor_model: VehicleModel) -> None:
    """[X12] (Provisional), finding SIM-F48: an identity variation returns a new
    model with the same id and the original labels."""
    varied = apply_variation(tmotor_model, Variation())
    assert varied is not tmotor_model
    assert varied.model_id() == tmotor_model.model_id()
    assert varied.labels == tmotor_model.labels


def _same_value(left: object, right: object) -> bool:
    return bool(np.array_equal(left, right))


def test_x12_every_variation_changes_only_its_own_parameters(
    tmotor_model: VehicleModel,
) -> None:
    """[X12] (Provisional), finding SIM-F48: mass also scales inertia; inertia,
    thrust, torque, motor lag, body drag, rotor drag and CoM offset each change
    their own fullsim fields and nothing else. The factor and offset are test
    inputs, not measured values (Provisional)."""
    scale = 1.25  # Provisional variation test factor
    offset = (0.01, -0.02, 0.03)  # Provisional body-frame CoM test offset, m
    cases = [
        (Variation(mass=scale), {"mass_kg", "inertia_kg_m2"}),
        (Variation(inertia=scale), {"inertia_kg_m2"}),
        (Variation(thrust=scale), {"motor_table"}),
        (Variation(torque=scale), {"motor_table"}),
        (Variation(motor_lag=scale), {"motor_tau_up_s", "motor_tau_down_s"}),
        (Variation(body_drag=scale), {"body_cda_m2"}),
        (Variation(rotor_drag=scale), {"rotor_drag_coef"}),
        (Variation(com_offset_m=offset), {"com_m"}),
    ]
    base = tmotor_model.values()
    for variation, expected_changed in cases:
        varied = apply_variation(tmotor_model, variation)
        got = varied.values()
        changed = {
            name for name in base if not _same_value(base[name], got[name])
        }
        assert changed == expected_changed
        assert varied.model_id() != tmotor_model.model_id()
        assert varied.labels == tmotor_model.labels

        if variation.mass != 1.0:
            assert got["mass_kg"] == pytest.approx(base["mass_kg"] * variation.mass)
        if variation.mass != 1.0 or variation.inertia != 1.0:
            np.testing.assert_allclose(
                got["inertia_kg_m2"],
                np.asarray(base["inertia_kg_m2"]) * variation.mass * variation.inertia,
            )
        if variation.thrust != 1.0 or variation.torque != 1.0:
            old_table = np.asarray(base["motor_table"])
            new_table = np.asarray(got["motor_table"])
            assert np.array_equal(new_table[:, :2], old_table[:, :2])
            np.testing.assert_allclose(new_table[:, 2], old_table[:, 2] * variation.thrust)
            np.testing.assert_allclose(new_table[:, 3], old_table[:, 3] * variation.torque)
        if variation.motor_lag != 1.0:
            assert got["motor_tau_up_s"] == pytest.approx(
                base["motor_tau_up_s"] * variation.motor_lag
            )
            assert got["motor_tau_down_s"] == pytest.approx(
                base["motor_tau_down_s"] * variation.motor_lag
            )
        if variation.body_drag != 1.0:
            np.testing.assert_allclose(
                got["body_cda_m2"], np.asarray(base["body_cda_m2"]) * variation.body_drag
            )
        if variation.rotor_drag != 1.0:
            assert got["rotor_drag_coef"] == pytest.approx(
                base["rotor_drag_coef"] * variation.rotor_drag
            )
        if variation.com_offset_m != (0.0, 0.0, 0.0):
            np.testing.assert_allclose(
                got["com_m"], np.asarray(base["com_m"]) + np.asarray(variation.com_offset_m)
            )


@pytest.mark.parametrize(
    "name",
    ("mass", "inertia", "thrust", "torque", "motor_lag", "body_drag", "rotor_drag"),
)
@pytest.mark.parametrize("value", (0.0, -0.25))
def test_x12_non_positive_variation_scales_are_refused(name: str, value: float) -> None:
    """[X12] (Provisional), finding SIM-F48: zero and negative variation scales
    are refused."""
    with pytest.raises(ValueError, match=name):
        Variation(**{name: value})


def test_x12_plant_wind_uses_the_harness_downwind_vector() -> None:
    """[X12] (Provisional), finding SIM-F48: air from the west at 4 m/s moves
    east in NED, and the gust inputs and seed are carried into the fullsim wind.
    The remaining numbers are Provisional test inputs."""
    harness_wind = HarnessWind(
        speed_mps=4.0,
        from_deg=270.0,
        turbulence_mps=0.75,
        change_tc_s=2.5,
    )
    assert harness_wind.downwind_ned() == pytest.approx((0.0, 1.0, 0.0))
    wind = plant_wind(harness_wind, seed=19)
    assert isinstance(wind, FullsimWind)
    assert wind.mean_ned == pytest.approx(
        tuple(harness_wind.speed_mps * x for x in harness_wind.downwind_ned())
    )
    assert wind.mean_ned == pytest.approx((0.0, 4.0, 0.0))
    assert wind.gust_sigma == 0.75
    assert wind.gust_tau_s == 2.5
    assert wind.seed == 19
    assert plant_wind(None, seed=19) is None


def test_x12_plant_spec_defaults_keep_the_world_unchanged(probe_spec: RunSpec) -> None:
    """[X12] (Provisional), finding SIM-F48: absent overrides keep the world's
    camera configuration and wind."""
    expected = build_world(probe_spec.scenario, probe_spec.seed)
    loop = FullsimLoop(probe_spec, PlantSpec())
    assert loop.world.camera == expected.camera
    assert loop.world.wind == expected.wind
    assert loop.world.wind is not None


def test_x12_plant_spec_camera_timing_and_wind_reach_the_world(
    probe_spec: RunSpec,
) -> None:
    """[X12] (Provisional), finding SIM-F48: named bench timing reaches the
    world camera and script latency, and a requested replacement reaches the
    world and fullsim force model. The replacement is a Provisional test wind."""
    timing = "cubie_cpu_hot"
    preset = BENCH_TIMING_20261221[timing]
    wind = HarnessWind(
        speed_mps=3.0,
        from_deg=45.0,
        turbulence_mps=0.3,
        change_tc_s=2.0,
    )
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(camera_timing=timing, wind=wind, replace_wind=True),
    )
    for name, value in preset.items():
        assert getattr(loop.world.camera, name) == value
    assert loop.script.latency_ms == math.ceil(preset["latency_ms"])
    assert loop.world.wind == wind
    assert loop.sim.wind.mean_ned == pytest.approx(
        tuple(wind.speed_mps * x for x in wind.downwind_ned())
    )
    assert loop.sim.wind.gust_sigma == wind.turbulence_mps


def test_x12_replace_wind_none_makes_a_calm_world(probe_spec: RunSpec) -> None:
    """[X12] (Provisional), finding SIM-F48: replacing P2's wind with ``None``
    produces a calm world and a calm fullsim force model."""
    assert build_world(probe_spec.scenario, probe_spec.seed).wind is not None
    loop = FullsimLoop(probe_spec, PlantSpec(wind=None, replace_wind=True))
    assert loop.world.wind is None
    assert loop.sim.wind.mean_ned == pytest.approx((0.0, 0.0, 0.0))
    assert loop.sim.wind.gust_sigma == 0.0


def test_x12_plant_json_records_camera_timing_and_wind(probe_spec: RunSpec) -> None:
    """[X12] (Provisional), finding SIM-F48: the plant record names the camera
    timing and the harness wind that reached the run as plain values or null.
    The wind below is a Provisional test input."""
    wind = HarnessWind(speed_mps=2.0, from_deg=270.0, turbulence_mps=0.2)
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(camera_timing="cubie_cpu_hot", wind=wind, replace_wind=True),
    )
    loop._write_plant()
    plant = json.loads((probe_spec.out_dir / "plant.json").read_text(encoding="utf-8"))
    assert plant["camera_timing"] == "cubie_cpu_hot"
    assert plant["wind"] == asdict(wind)

    calm = FullsimLoop(probe_spec, PlantSpec(wind=None, replace_wind=True))
    calm._write_plant()
    plant = json.loads((probe_spec.out_dir / "plant.json").read_text(encoding="utf-8"))
    assert plant["camera_timing"] is None
    assert plant["wind"] is None


def test_x12_unknown_camera_timing_is_refused(probe_spec: RunSpec) -> None:
    """[X12] (Provisional), finding SIM-F48: unknown bench timing names are
    refused by the loop boundary."""
    with pytest.raises(ValueError, match="unknown bench timing"):
        FullsimLoop(probe_spec, PlantSpec(camera_timing="not_a_bench_timing"))


def test_x12_sitl_instance_prepares_json_launch_without_sitl_wind(
    probe_spec: RunSpec, tmotor_model: VehicleModel
) -> None:
    """[X12] (Provisional), finding SIM-F48: the prepared defaults carry the
    mode switch, the vehicle's FC entries over the cone-X defaults, the 1200 Hz
    bridge rate, and no ``SIM_WIND_*`` entry even for a world with wind."""
    loop = FullsimLoop(probe_spec, PlantSpec())
    assert loop.world.wind is not None
    sitl = loop.sitl_instance()
    try:
        sitl.prepare()
        assert sitl.workdir is not None
        text = (sitl.workdir / "skyweave_companion.parm").read_text()
    finally:
        sitl.stop()
    defaults = {name: float(value) for name, value in (line.split() for line in text.splitlines())}

    assert sitl.model == "JSON"
    assert sitl.frame_file is None
    for name, value in FLTMODE_PARAMS.items():
        assert defaults[name] == float(value)
    assert defaults["INS_GYRO_FILTER"] == float(
        tmotor_model.fc_params["INS_GYRO_FILTER"]
    )
    assert defaults["MOT_THST_HOVER"] == float(tmotor_model.fc_params["MOT_THST_HOVER"])
    assert defaults["FRAME_TYPE"] == float(CONE_X.params["FRAME_TYPE"])
    assert defaults["SIM_RATE_HZ"] == float(loop.plant_spec.physics_hz)
    assert not any(name.startswith("SIM_WIND_") for name in defaults)


def test_x12_constructing_the_loop_does_not_create_a_bridge_socket(
    probe_spec: RunSpec, monkeypatch: pytest.MonkeyPatch
) -> None:
    """[X12] (Provisional), finding SIM-F48: construction builds the simulator
    but not ``SimBridge``; its UDP socket is opened only by ``run()``. The
    socket boundary is replaced here only to catch an early bind."""
    from skyweave2.drone.fullsim import bridge as bridge_module

    def forbidden(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("SimBridge socket was created during construction")

    monkeypatch.setattr(bridge_module, "JsonBackendSocket", forbidden)
    loop = FullsimLoop(probe_spec, PlantSpec())
    assert loop.bridge is None
    assert loop.bridge_counters == BridgeCounters()


def test_x12_loop_command_refuses_a_missing_out() -> None:
    """[X12] (Provisional), finding SIM-F48: the ``loop`` command requires
    ``--out`` and refuses the run before loading SITL or binding a bridge."""
    from skyweave2.drone.fullsim.__main__ import main

    with pytest.raises(SystemExit, match="--out"):
        main(["loop", "--scenario", "S2", "--seed", "1"])


def test_x12_loop_command_plans_and_reports_without_sitl(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X12] (Provisional), finding SIM-F48: the ``loop`` command plans a
    Path-based run and reports it without starting SITL or opening sockets."""
    from types import SimpleNamespace

    import skyweave2.drone.fullsim.loop as loop_module
    import skyweave2.drone.sitl as sitl_module
    from skyweave2.drone.fullsim.__main__ import main

    recorded: list[tuple[RunSpec, PlantSpec]] = []

    def fake_ensure_sitl() -> SitlPaths:
        return SitlPaths(
            binary=tmp_path / "arducopter",
            parm=tmp_path / "copter.parm",
        )

    def fake_run_fullsim(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
        recorded.append((spec, plant))
        spec.out_dir.mkdir(parents=True, exist_ok=True)
        (spec.out_dir / "plant.json").write_text(
            json.dumps({"vehicle": plant.vehicle}),
            encoding="utf-8",
        )
        return SimpleNamespace(
            spec=spec,
            scorecard={"passed": True, "final_state": "landed", "checks": []},
            end_reason=END_LANDED,
            replay_ok=True,
        )

    monkeypatch.setattr(sitl_module, "ensure_sitl", fake_ensure_sitl)
    monkeypatch.setattr(loop_module, "run_fullsim", fake_run_fullsim)

    status = main(
        [
            "loop",
            "--scenario",
            "S2",
            "--seed",
            "1",
            "--out",
            str(tmp_path),
            "--vehicle",
            "cone_x_tmotor",
            "--mass",
            "1.1",
        ]
    )

    assert status == 0
    assert len(recorded) == 1
    spec, plant = recorded[0]
    assert isinstance(spec.out_dir, Path)
    assert spec.out_dir == tmp_path / "pure_pursuit" / "rep1" / "S2" / "1"
    assert plant.vehicle == "cone_x_tmotor"
    assert plant.variation == Variation(mass=1.1)
    report = json.loads(capsys.readouterr().out)
    assert report["scenario"] == "S2"
    assert report["seed"] == 1


@pytest.mark.slow
@pytest.mark.sitl
def test_x12_s2_lands_on_the_fullsim_reference_plant(
    tmp_path: Path, sitl_paths: SitlPaths
) -> None:
    """[X12] (Provisional), finding SIM-F48: scenario S2 on ``cone_x_tmotor``
    with one probe seed lands, replays exactly, serves every bridge frame once,
    writes the plant record, and produces its scorecard."""
    spec = RunSpec(
        scenario="S2",
        seed=probe_seeds("S2", 1)[0],
        seed_set=SeedSet.PROBE,
        law="pure_pursuit",
        speedup=DEFAULT_SPEEDUP,
        instance=free_instance(),
        out_dir=tmp_path,
        sitl_paths=sitl_paths,
    )
    result = run_fullsim(spec, PlantSpec(vehicle="cone_x_tmotor"))
    assert result.end_reason == END_LANDED
    assert result.replay_ok
    plant_path = tmp_path / "plant.json"
    assert plant_path.is_file()
    plant = json.loads(plant_path.read_text(encoding="utf-8"))
    assert plant["plant"] == "fullsim-reference"
    assert plant["vehicle"] == "cone_x_tmotor"
    assert plant["variation"] == json.loads(json.dumps(asdict(Variation())))
    counters = plant["bridge_counters"]
    assert (counters["duplicates"], counters["skipped"], counters["restarts"]) == (0, 0, 0)
    assert result.scorecard_path.is_file()


@pytest.mark.parametrize(
    ("name", "value"),
    (
        ("camera_fps", 0),
        ("camera_fps", -1),
        ("camera_fps", float("nan")),
        ("camera_fps", float("inf")),
        ("camera_fps", True),
        ("camera_latency_ms", -1),
        ("camera_latency_ms", float("nan")),
        ("camera_latency_ms", True),
    ),
    ids=(
        "fps-zero",
        "fps-negative",
        "fps-nan",
        "fps-inf",
        "fps-bool",
        "latency-negative",
        "latency-nan",
        "latency-bool",
    ),
)
def test_x12_f49_plant_spec_refuses_invalid_camera_numbers(
    name: str, value: object
) -> None:
    """[X12] (Provisional), finding SIM-F49: numeric camera overrides refuse
    booleans and non-finite, non-positive frame rates or negative latency."""
    with pytest.raises(ValueError) as excinfo:
        PlantSpec(**{name: value})
    message = str(excinfo.value)
    assert name in message
    assert repr(value) in message


def test_x12_f49_plant_spec_accepts_zero_camera_latency() -> None:
    """[X12] (Provisional), finding SIM-F49: zero camera latency is valid and
    leaves an unset frame rate as ``None``."""
    spec = PlantSpec(camera_latency_ms=0.0)
    assert spec.camera_latency_ms == 0.0
    assert spec.camera_fps is None


def test_x12_f49_camera_numbers_replace_only_their_fields(
    probe_spec: RunSpec,
) -> None:
    """[X12] (Provisional), finding SIM-F49: numeric camera overrides change
    only fps and latency, rebuild the script and switch against the new world,
    and preserve every other camera field."""
    base = FullsimLoop(probe_spec, PlantSpec())
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(camera_fps=5.0, camera_latency_ms=200.0),
    )
    expected_camera = replace(base.world.camera, fps=5.0, latency_ms=200.0)
    assert loop.world.camera == expected_camera
    assert loop.world.camera.fps == 5.0
    assert loop.world.camera.latency_ms == 200.0
    assert loop.world is not base.world
    assert loop.script is not base.script
    assert loop.script.world is loop.world
    assert loop.script.latency_ms == math.ceil(200.0)
    assert loop._switch == loop.script.initial_switch


def test_x12_f49_camera_number_overrides_only_what_it_sets(
    probe_spec: RunSpec,
) -> None:
    """[X12] (Provisional), finding SIM-F49: an fps override after named
    bench timing keeps the named timing's 1334 ms latency and other fields."""
    preset = BENCH_TIMING_20261221["cubie_cpu_hot"]
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(camera_timing="cubie_cpu_hot", camera_fps=5.0),
    )
    assert loop.world.camera.fps == 5.0
    assert loop.world.camera.latency_ms == preset["latency_ms"] == 1334.0
    assert loop.world.camera.latency_jitter_ms == preset["latency_jitter_ms"]
    assert loop.script.latency_ms == math.ceil(1334.0)


def test_x12_f49_camera_combination_keeps_camera_config_error(
    probe_spec: RunSpec,
) -> None:
    """[X12] (Provisional), finding SIM-F49: a numeric override that leaves a
    named timing's stamp after its delivery lets CameraSimConfig's ValueError
    pass through unchanged."""
    with pytest.raises(ValueError, match="the stamp can be"):
        FullsimLoop(
            probe_spec,
            PlantSpec(camera_timing="cubie_cpu_hot", camera_latency_ms=50.0),
        )


def test_x12_f49_plant_json_records_camera_numbers(
    probe_spec: RunSpec,
) -> None:
    """[X12] (Provisional), finding SIM-F49: plant.json records the numeric
    camera overrides beside the named camera timing, as null when unset."""
    overridden = FullsimLoop(
        probe_spec,
        PlantSpec(camera_fps=5.0, camera_latency_ms=200.0),
    )
    overridden._write_plant()
    plant = json.loads(
        (probe_spec.out_dir / "plant.json").read_text(encoding="utf-8")
    )
    assert plant["camera_timing"] is None
    assert plant["camera_fps"] == 5.0
    assert plant["camera_latency_ms"] == 200.0

    nominal = FullsimLoop(probe_spec, PlantSpec())
    nominal._write_plant()
    plant = json.loads(
        (probe_spec.out_dir / "plant.json").read_text(encoding="utf-8")
    )
    assert plant["camera_fps"] is None
    assert plant["camera_latency_ms"] is None


def test_x12_f49_loop_command_passes_camera_numbers_without_sitl(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X12] (Provisional), finding SIM-F49: the ``loop`` command forwards
    ``--camera-fps`` and ``--camera-latency-ms`` into PlantSpec without
    starting SITL or opening sockets."""
    from types import SimpleNamespace

    import skyweave2.drone.fullsim.loop as loop_module
    import skyweave2.drone.sitl as sitl_module
    from skyweave2.drone.fullsim.__main__ import main

    recorded: list[tuple[RunSpec, PlantSpec]] = []

    def fake_ensure_sitl() -> SitlPaths:
        return SitlPaths(
            binary=tmp_path / "arducopter",
            parm=tmp_path / "copter.parm",
        )

    def fake_run_fullsim(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
        recorded.append((spec, plant))
        spec.out_dir.mkdir(parents=True, exist_ok=True)
        (spec.out_dir / "plant.json").write_text(
            json.dumps({"vehicle": plant.vehicle}),
            encoding="utf-8",
        )
        return SimpleNamespace(
            spec=spec,
            scorecard={"passed": True, "final_state": "landed", "checks": []},
            end_reason=END_LANDED,
            replay_ok=True,
        )

    monkeypatch.setattr(sitl_module, "ensure_sitl", fake_ensure_sitl)
    monkeypatch.setattr(loop_module, "run_fullsim", fake_run_fullsim)

    status = main(
        [
            "loop",
            "--scenario",
            "S2",
            "--seed",
            "1",
            "--out",
            str(tmp_path),
            "--vehicle",
            "cone_x_tmotor",
            "--camera-fps",
            "5",
            "--camera-latency-ms",
            "200",
        ]
    )

    assert status == 0
    assert len(recorded) == 1
    _spec, plant = recorded[0]
    assert plant.camera_fps == 5.0
    assert plant.camera_latency_ms == 200.0
    report = json.loads(capsys.readouterr().out)
    assert report["scenario"] == "S2"
    assert report["seed"] == 1
