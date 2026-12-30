"""X series: fullsim loop camera jitter and relative wind follow-ups."""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from skyweave2.drone.fullsim.loop import FullsimLoop, PlantSpec
from skyweave2.drone.fullsim.sweep import cases, load_plan
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import RunSpec
from skyweave2.drone.sitl import SitlPaths

WIND_PLAN_PATH = (
    Path(__file__).resolve().parents[2] / "configs" / "fullsim_sweep_wind.yaml"
)


def _run_spec(tmp_path: Path, scenario: str, seed: int) -> RunSpec:
    return RunSpec(
        scenario=scenario,
        seed=seed,
        seed_set=SeedSet.PROBE,
        out_dir=tmp_path,
        sitl_paths=SitlPaths(
            binary=Path("arducopter"),
            parm=Path("copter.parm"),
        ),
    )


@pytest.mark.parametrize(
    "name",
    ("camera_latency_jitter_ms", "camera_latency_jitter_max_ms"),
)
@pytest.mark.parametrize(
    "value",
    (
        pytest.param(-1.0, id="negative"),
        pytest.param(float("nan"), id="nan"),
        pytest.param(float("inf"), id="inf"),
        pytest.param(True, id="bool"),
    ),
)
def test_x12_plant_spec_refuses_invalid_latency_jitter(
    name: str, value: object
) -> None:
    """[X12]: camera latency jitter fields are finite numbers >= 0."""
    with pytest.raises(ValueError) as excinfo:
        PlantSpec(**{name: value})
    message = str(excinfo.value)
    assert name in message
    assert repr(value) in message


def test_x12_plant_spec_accepts_zero_latency_jitter() -> None:
    """[X12]: zero jitter is accepted for both camera jitter fields."""
    spec = PlantSpec(
        camera_latency_jitter_ms=0.0,
        camera_latency_jitter_max_ms=0.0,
    )
    assert spec.camera_latency_jitter_ms == 0.0
    assert spec.camera_latency_jitter_max_ms == 0.0


def test_x12_camera_jitter_reaches_world_and_none_keeps_harness_values(
    tmp_path: Path,
) -> None:
    """[X12]: explicit jitter reaches the camera; None keeps P6's own values."""
    spec = _run_spec(tmp_path, "P6", probe_seeds("P6", 1)[0])
    base = FullsimLoop(spec, PlantSpec())
    assert base.world.camera.latency_jitter_ms == 10.0
    assert base.world.camera.latency_jitter_max_ms == 80.0

    loop = FullsimLoop(
        spec,
        PlantSpec(
            camera_latency_jitter_ms=100.0,
            camera_latency_jitter_max_ms=1200.0,
        ),
    )
    assert loop.world.camera.latency_jitter_ms == 100.0
    assert loop.world.camera.latency_jitter_max_ms == 1200.0


def test_x12_plant_json_records_latency_jitter(tmp_path: Path) -> None:
    """[X12]: plant.json records both jitter overrides, or null when unset."""
    spec = _run_spec(tmp_path, "P2", probe_seeds("P2", 1)[0])
    overridden = FullsimLoop(
        spec,
        PlantSpec(
            camera_latency_jitter_ms=100.0,
            camera_latency_jitter_max_ms=1200.0,
        ),
    )
    overridden._write_plant()
    plant = json.loads((tmp_path / "plant.json").read_text(encoding="utf-8"))
    assert plant["camera_latency_jitter_ms"] == 100.0
    assert plant["camera_latency_jitter_max_ms"] == 1200.0
    assert plant["target_bearing_deg"] is not None
    assert plant["wind_from_rel_deg"] is None

    nominal = FullsimLoop(spec, PlantSpec())
    nominal._write_plant()
    plant = json.loads((tmp_path / "plant.json").read_text(encoding="utf-8"))
    assert plant["camera_latency_jitter_ms"] is None
    assert plant["camera_latency_jitter_max_ms"] is None


@pytest.mark.parametrize("relative_deg", (0.0, 90.0, 180.0))
def test_x12_relative_wind_uses_target_bearing_at_time_zero(
    tmp_path: Path, relative_deg: float
) -> None:
    """[X12]: relative wind is measured clockwise from the S2 target bearing."""
    seed = probe_seeds("S2", 5)[0]
    plan = load_plan(WIND_PLAN_PATH)
    case = next(
        item
        for item in cases(plan, seed=1)
        if item.values.get("wind_mps") == 5.0
        and item.values.get("wind_from_rel_deg") == relative_deg
    )
    spec = _run_spec(tmp_path, "S2", seed)
    loop = FullsimLoop(spec, case.plant_spec(seed))
    target = next(
        obj for obj in loop.world.scene if obj.name == loop.world.target
    )
    position = np.asarray(target.position(0), dtype=float)
    expected_bearing = math.degrees(math.atan2(position[1], position[0])) % 360.0
    assert loop.target_bearing_deg == pytest.approx(expected_bearing)
    assert loop.world.wind is not None
    assert loop.world.wind.from_deg == pytest.approx(
        (expected_bearing + relative_deg) % 360.0
    )

    toward_target = position[:2] / np.linalg.norm(position[:2])
    downwind = np.asarray(loop.sim.wind.mean_ned, dtype=float)[:2] / 5.0
    if relative_deg == 0.0:
        expected = -toward_target
    elif relative_deg == 180.0:
        expected = toward_target
    else:
        expected = np.array([toward_target[1], -toward_target[0]])
        right = np.array([-toward_target[1], toward_target[0]])
        assert float(np.dot(downwind, toward_target)) == pytest.approx(0.0)
        assert float(np.dot(downwind, right)) == pytest.approx(-1.0)
    np.testing.assert_allclose(downwind, expected, atol=1e-12)


def test_x12_relative_wind_plant_record_names_bearing_and_direction(
    tmp_path: Path,
) -> None:
    """[X12]: plant.json pairs absolute wind with target bearing and relative."""
    seed = probe_seeds("S2", 5)[0]
    plan = load_plan(WIND_PLAN_PATH)
    case = next(
        item
        for item in cases(plan, seed=1)
        if item.values.get("wind_mps") == 4.0
        and item.values.get("wind_from_rel_deg") == 90.0
    )
    loop = FullsimLoop(_run_spec(tmp_path, "S2", seed), case.plant_spec(seed))
    loop._write_plant()
    plant = json.loads((tmp_path / "plant.json").read_text(encoding="utf-8"))
    assert plant["target_bearing_deg"] == pytest.approx(loop.target_bearing_deg)
    assert plant["wind_from_rel_deg"] == 90.0
    assert plant["wind"]["speed_mps"] == 4.0
    assert plant["wind"]["turbulence_mps"] == pytest.approx(0.4)
    assert plant["wind"]["change_tc_s"] == 2.0
    assert plant["wind"]["from_deg"] == pytest.approx(
        (loop.target_bearing_deg + 90.0) % 360.0
    )


def test_x12_relative_wind_uses_each_runs_own_target_bearing(
    tmp_path: Path,
) -> None:
    """[X12]: two S2 probe seeds resolve the same relative direction differently."""
    plan = load_plan(WIND_PLAN_PATH)
    case = next(
        item
        for item in cases(plan, seed=1)
        if item.values.get("wind_mps") == 3.0
        and item.values.get("wind_from_rel_deg") == 0.0
    )
    seeds = probe_seeds("S2", 2)
    first = FullsimLoop(
        _run_spec(tmp_path / "first", "S2", seeds[0]),
        case.plant_spec(seeds[0]),
    )
    second = FullsimLoop(
        _run_spec(tmp_path / "second", "S2", seeds[1]),
        case.plant_spec(seeds[1]),
    )
    assert first.target_bearing_deg != pytest.approx(second.target_bearing_deg)
    assert first.world.wind.from_deg == pytest.approx(first.target_bearing_deg)
    assert second.world.wind.from_deg == pytest.approx(second.target_bearing_deg)


def test_x12_loop_command_passes_latency_jitter_without_sitl(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X12]: the loop command forwards both new latency-jitter flags."""
    import skyweave2.drone.fullsim.loop as loop_module
    import skyweave2.drone.sitl as sitl_module
    from skyweave2.drone.fullsim.__main__ import main

    recorded: list[PlantSpec] = []

    def fake_ensure_sitl() -> SitlPaths:
        return SitlPaths(
            binary=tmp_path / "arducopter",
            parm=tmp_path / "copter.parm",
        )

    def fake_run_fullsim(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
        recorded.append(plant)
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
            "--camera-latency-jitter-ms",
            "100",
            "--camera-latency-jitter-max-ms",
            "1200",
        ]
    )
    assert status == 0
    assert len(recorded) == 1
    assert recorded[0].camera_latency_jitter_ms == 100.0
    assert recorded[0].camera_latency_jitter_max_ms == 1200.0
    capsys.readouterr()
