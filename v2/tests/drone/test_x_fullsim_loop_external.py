"""X series: the closed loop on a bridge in another process ([X12], Provisional)."""

from __future__ import annotations

import json
import subprocess
import sys
import time
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace

import pytest

import skyweave2.drone.sitl as sitl_module
from skyweave2.drone.fullsim import bridge as bridge_module
from skyweave2.drone.fullsim.__main__ import _parse_args, _serve_model, main
from skyweave2.drone.fullsim.bridge import BridgeCounters
from skyweave2.drone.fullsim.loop import FullsimLoop, PlantSpec, run_fullsim
from skyweave2.drone.fullsim.model import load_model
from skyweave2.drone.fullsim.variation import Variation, apply_variation
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import ClosedLoop, RunSpec
from skyweave2.drone.sitl import SitlPaths

EXTERNAL_INSTANCE = 41


def test_x12_external_loop_keeps_the_sitl_launch_and_records_the_declaration(
    tmp_path: Path,
) -> None:
    """[X12] Both routes use the same SITL defaults and record their plant settings."""
    spec = RunSpec(
        scenario="P2",
        seed=probe_seeds("P2", 1)[0],
        seed_set=SeedSet.PROBE,
        instance=EXTERNAL_INSTANCE,
        out_dir=tmp_path,
        sitl_paths=SitlPaths(binary=Path("arducopter"), parm=Path("copter.parm")),
    )
    settings = PlantSpec(
        variation=Variation(mass=1.1),
        physics_hz=1000,
        camera_timing="cubie_cpu_hot",
        camera_fps=5.0,
        camera_latency_ms=1400.0,
    )
    reference = FullsimLoop(spec, settings)
    external = FullsimLoop(spec, replace(settings, external=True))
    assert reference.sim is not None
    assert external.sim is None
    assert external.bridge is None

    sitl = external.sitl_instance()
    reference_sitl = reference.sitl_instance()
    assert sitl.model == reference_sitl.model == "JSON"
    assert sitl.frame_file is reference_sitl.frame_file is None
    assert sitl.paths == reference_sitl.paths == spec.sitl_paths
    assert sitl.instance == reference_sitl.instance == spec.instance
    assert sitl.speedup == reference_sitl.speedup == spec.speedup
    assert sitl.extra_params == reference_sitl.extra_params

    assert reference.world.wind is not None
    expected_reference = {
        "plant": "fullsim-reference",
        "vehicle": "cone_x_tmotor",
        "model_id": reference.sim.model.model_id(),
        "variation": json.loads(json.dumps(asdict(settings.variation))),
        "physics_hz": settings.physics_hz,
        "camera_timing": settings.camera_timing,
        "camera_fps": settings.camera_fps,
        "camera_latency_ms": settings.camera_latency_ms,
        "camera_latency_jitter_ms": None,
        "camera_latency_jitter_max_ms": None,
        "wind": reference.world.wind.to_obj(),
        "target_bearing_deg": reference.target_bearing_deg,
        "wind_from_rel_deg": None,
        "fc_params": {
            k: v for k, v in reference_sitl.extra_params.items() if not k.startswith("SIM_")
        },
        "bridge_counters": asdict(BridgeCounters()),
    }
    path = tmp_path / "plant.json"
    reference._write_plant()
    assert json.loads(path.read_text()) == expected_reference

    external._write_plant()
    assert json.loads(path.read_text()) == {
        **expected_reference,
        "plant": "external",
        "bridge_counters": None,
        "wind_applied_by": "external",
    }


@pytest.mark.parametrize("plant", ["reference", "isaac"])
def test_x12_serve_builds_the_declared_varied_model(plant: str) -> None:
    """[X12] Both serve plants receive the same model for the same variation flags."""
    args = _parse_args([
        "serve", "--plant", plant, "--seed", "1", "--vehicle", "cone_x_tmotor",
        "--mass", "1.1", "--inertia", "1.2", "--thrust", "1.3", "--torque", "1.4",
        "--motor-lag", "1.5", "--body-drag", "1.6", "--rotor-drag", "1.7",
        "--com-offset", "0.01", "-0.02", "0.03",
    ])  # fmt: skip
    expected = apply_variation(
        load_model("cone_x_tmotor"),
        Variation(
            mass=1.1,
            inertia=1.2,
            thrust=1.3,
            torque=1.4,
            motor_lag=1.5,
            body_drag=1.6,
            rotor_drag=1.7,
            com_offset_m=(0.01, -0.02, 0.03),
        ),
    )
    assert _serve_model(args).model_id() == expected.model_id()


def test_x12_loop_command_selects_the_external_bridge_without_sitl(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """[X12] The command forwards the external mode and the bridge instance."""
    paths = SitlPaths(binary=tmp_path / "arducopter", parm=tmp_path / "copter.parm")

    def fake_closed_loop(loop: FullsimLoop) -> SimpleNamespace:
        assert loop.spec.instance == EXTERNAL_INSTANCE
        assert loop.plant_spec.external
        assert loop.bridge is None
        loop.spec.out_dir.mkdir(parents=True)
        return SimpleNamespace(
            spec=loop.spec,
            scorecard={"passed": True, "final_state": "landed", "checks": []},
            end_reason=END_LANDED,
            replay_ok=True,
        )

    def forbidden_socket(instance: int) -> None:
        pytest.fail(f"external loop tried to bind a bridge socket on instance {instance}")

    monkeypatch.setattr(sitl_module, "ensure_sitl", lambda: paths)
    monkeypatch.setattr(ClosedLoop, "run", fake_closed_loop)
    monkeypatch.setattr(bridge_module, "JsonBackendSocket", forbidden_socket)
    status = main([
        "loop", "--external", "--scenario", "S2", "--seed", "1", "--out", str(tmp_path),
        "--vehicle", "cone_x_tmotor", "--instance", str(EXTERNAL_INSTANCE),
    ])  # fmt: skip
    assert status == 0
    report = json.loads(capsys.readouterr().out)
    assert report["plant"]["plant"] == "external"
    assert report["plant"]["bridge_counters"] is None


@pytest.mark.slow
@pytest.mark.sitl
def test_x12_s2_lands_on_an_external_reference_bridge(
    tmp_path: Path, sitl_paths: SitlPaths
) -> None:
    """[X12] S2 lands, replays exactly and passes with a separate bridge process."""
    spec = RunSpec(
        scenario="S2",
        seed=probe_seeds("S2", 1)[0],
        seed_set=SeedSet.PROBE,
        instance=EXTERNAL_INSTANCE,
        out_dir=tmp_path,
        sitl_paths=sitl_paths,
    )
    log_path = tmp_path / "serve.log"
    with log_path.open("wb") as log:
        server = subprocess.Popen(
            [
                sys.executable, "-m", "skyweave2.drone.fullsim", "serve",
                "--plant", "reference", "--seed", "1", "--vehicle", "cone_x_tmotor",
                "--instance", str(spec.instance),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
        )  # fmt: skip
        try:
            deadline = time.monotonic() + 10.0
            while True:
                output = log_path.read_text()
                if any(line.startswith("serving ") for line in output.splitlines()):
                    break
                assert server.poll() is None and time.monotonic() < deadline, output
                time.sleep(0.05)

            result = run_fullsim(spec, PlantSpec(external=True))
            assert result.end_reason == END_LANDED
            assert result.replay_ok, result.replay_mismatch
            assert result.scorecard["passed"], result.scorecard["checks"]
        finally:
            server.terminate()
            server.wait()
