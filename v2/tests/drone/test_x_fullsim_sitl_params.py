"""X series: per-run ArduPilot sensor errors through SITL defaults ([X12], [F1])."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any

import pytest
import yaml

from skyweave2.drone.fullsim.__main__ import _parse_args
from skyweave2.drone.fullsim.loop import FullsimLoop, PlantSpec
from skyweave2.drone.fullsim.sweep import (
    RunRow,
    cases,
    load_plan,
    plan_from_obj,
    write_results_csv,
)
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import RunSpec
from skyweave2.drone.sitl import SitlPaths

VEHICLE_PATH = (
    Path(__file__).resolve().parents[2]
    / "src"
    / "skyweave2"
    / "drone"
    / "fullsim"
    / "vehicles"
    / "cone_x_tmotor.yaml"
)


def _run_spec(tmp_path: Path) -> RunSpec:
    return RunSpec(
        scenario="P2",
        seed=probe_seeds("P2", 1)[0],
        seed_set=SeedSet.PROBE,
        out_dir=tmp_path,
        sitl_paths=SitlPaths(
            binary=Path("arducopter"),
            parm=Path("copter.parm"),
        ),
    )


def _vehicle_with_noise(path: Path, value: float) -> Path:
    doc = yaml.safe_load(VEHICLE_PATH.read_text(encoding="utf-8"))
    doc["sitl_params"] = {
        "SIM_GPS1_NOISE": {
            "value": value,
            "label": "Provisional",
            "source": "test input",
        }
    }
    path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return path


def test_x12_sitl_param_reaches_defaults_and_overrides_vehicle(
    tmp_path: Path,
) -> None:
    """[X12], [F1] (Provisional): a run value overrides the file in launch defaults."""
    vehicle = _vehicle_with_noise(tmp_path / "vehicle.yaml", 0.25)
    spec = _run_spec(tmp_path / "run")
    loop = FullsimLoop(
        spec,
        PlantSpec(
            vehicle=str(vehicle),
            sitl_params={"SIM_GPS1_NOISE": 0.75},
        ),
    )

    assert loop._extra_params()["SIM_GPS1_NOISE"] == 0.75
    sitl = loop.sitl_instance()
    try:
        sitl.prepare()
        assert sitl.workdir is not None
        defaults_text = (sitl.workdir / "skyweave_companion.parm").read_text()
    finally:
        sitl.stop()
    defaults = {
        name: float(value)
        for name, value in (line.split() for line in defaults_text.splitlines())
    }
    assert defaults["SIM_GPS1_NOISE"] == 0.75
    assert defaults["SIM_RATE_HZ"] == float(loop.plant_spec.physics_hz)


@pytest.mark.parametrize(
    ("name", "value"),
    (
        ("SIM_RATE_HZ", 600.0),
        ("SIM_NOT_A_PARAM", 1.0),
        ("MOT_THST_HOVER", 0.5),
        ("SIM_GPS1_NOISE", float("nan")),
        ("SIM_GPS1_NOISE", float("inf")),
        ("SIM_GPS1_NOISE", True),
    ),
    ids=(
        "bridge-rate",
        "unknown-sim-name",
        "non-sim-name",
        "nan",
        "inf",
        "boolean",
    ),
)
def test_x12_plant_spec_refuses_invalid_sitl_params(
    name: str,
    value: object,
) -> None:
    """[X12] (Provisional): reserved, unknown and non-finite entries are refused."""
    with pytest.raises(ValueError, match=name):
        PlantSpec(sitl_params={name: value})  # type: ignore[dict-item]


def test_x12_plant_json_lists_sitl_params_only_when_present(tmp_path: Path) -> None:
    """[X12] (Provisional): absent values leave plant.json exactly as before."""
    spec = _run_spec(tmp_path)
    baseline = FullsimLoop(spec, PlantSpec())
    baseline._write_plant()
    baseline_text = (tmp_path / "plant.json").read_text(encoding="utf-8")
    assert "sitl_params" not in json.loads(baseline_text)

    explicit_none = FullsimLoop(spec, PlantSpec(sitl_params=None))
    explicit_none._write_plant()
    assert (tmp_path / "plant.json").read_text(encoding="utf-8") == baseline_text

    configured = FullsimLoop(
        spec,
        PlantSpec(sitl_params={"SIM_GPS1_NOISE": 2.0, "SIM_GPS1_ACC": 1.5}),
    )
    configured._write_plant()
    recorded = json.loads((tmp_path / "plant.json").read_text(encoding="utf-8"))
    assert recorded["sitl_params"] == {
        "SIM_GPS1_NOISE": 2.0,
        "SIM_GPS1_ACC": 1.5,
    }


def test_x12_loop_command_parses_repeated_sitl_params() -> None:
    """[X12] (Provisional): repeated NAME=VALUE options remain separate pairs."""
    args = _parse_args(
        [
            "loop",
            "--seed",
            "1",
            "--sitl-param",
            "SIM_GPS1_NOISE=0",
            "--sitl-param",
            "SIM_GPS1_ACC=1.5",
        ]
    )
    assert args.sitl_param == [
        ("SIM_GPS1_NOISE", 0.0),
        ("SIM_GPS1_ACC", 1.5),
    ]


@pytest.mark.parametrize(
    "value",
    (
        "SIM_GPS1_NOISE",
        "SIM_GPS1_NOISE=",
        "=1",
        "SIM_GPS1_NOISE=nope",
        "SIM_GPS1_NOISE=nan",
        "SIM_RATE_HZ=600",
        "MOT_THST_HOVER=0.5",
    ),
    ids=(
        "missing-equals",
        "missing-value",
        "missing-name",
        "not-a-number",
        "non-finite",
        "bridge-rate",
        "non-sim",
    ),
)
def test_x12_loop_command_refuses_bad_sitl_param_form(value: str) -> None:
    """[X12] (Provisional): malformed or invalid NAME=VALUE options exit."""
    with pytest.raises(SystemExit):
        _parse_args(["loop", "--seed", "1", "--sitl-param", value])


def _grid_doc(noise_values: list[Any]) -> dict[str, Any]:
    return {
        "schema": "skyweave.fullsim.sweep/1",
        "name": "sensor-errors",
        "vehicle": "cone_x_tmotor",
        "law": "pure_pursuit",
        "scenarios": ["S2"],
        "seeds_per_case": 1,
        "random_cases": 0,
        "axes": {},
        "camera_timing": [None],
        "grid": {
            "label": "Provisional",
            "source": "test values, not a flight recommendation",
            "values": {"sitl:SIM_GPS1_NOISE": noise_values},
        },
    }


def test_x12_sitl_grid_builds_cases_plants_and_full_column(
    tmp_path: Path,
) -> None:
    """[X12] (Provisional): sitl grid values become per-case SIM_* parameters."""
    plan = plan_from_obj(_grid_doc([0, 2]))
    all_cases = cases(plan, seed=17)

    assert [case.name for case in all_cases] == [
        "nominal",
        "grid-001",
        "grid-002",
    ]
    assert all_cases[0].values["sitl:SIM_GPS1_NOISE"] is None
    assert all_cases[1].values["sitl:SIM_GPS1_NOISE"] == 0.0
    assert all_cases[2].values["sitl:SIM_GPS1_NOISE"] == 2.0
    assert all_cases[0].plant_spec(seed=1).sitl_params is None
    assert all_cases[1].plant_spec(seed=1).sitl_params == {
        "SIM_GPS1_NOISE": 0.0
    }
    assert all_cases[2].plant_spec(seed=1).sitl_params == {
        "SIM_GPS1_NOISE": 2.0
    }

    rows = [
        RunRow(
            case=case.name,
            scenario="S2",
            seed=1,
            values=dict(case.values),
        )
        for case in all_cases
    ]
    path = tmp_path / "results.csv"
    write_results_csv(path, plan, rows)
    with path.open(encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        table = list(reader)
    assert reader.fieldnames is not None
    assert "sitl:SIM_GPS1_NOISE" in reader.fieldnames
    assert [row["sitl:SIM_GPS1_NOISE"] for row in table] == ["", "0.0", "2.0"]


def test_x12_unknown_sitl_grid_name_is_refused_when_plan_loads(
    tmp_path: Path,
) -> None:
    """[X12] (Provisional): a typo in a sitl grid parameter fails plan loading."""
    doc = _grid_doc([0])
    doc["grid"]["values"] = {"sitl:SIM_NOT_A_PARAM": [0]}
    path = tmp_path / "plan.yaml"
    path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")

    with pytest.raises(ValueError, match="SIM_NOT_A_PARAM"):
        load_plan(path)


@pytest.mark.parametrize(
    "value",
    (float("nan"), float("inf"), True),
    ids=("nan", "inf", "boolean"),
)
def test_x12_sitl_grid_requires_finite_numeric_values(value: object) -> None:
    """[X12] (Provisional): sensor grid values use the finite-number rule."""
    with pytest.raises(ValueError, match="finite number"):
        plan_from_obj(_grid_doc([value]))
