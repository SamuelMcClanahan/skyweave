"""X series: fullsim sweep camera jitter and relative wind follow-ups."""

from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path
from typing import Any

import pytest
import yaml

from skyweave2.drone.fullsim.sweep import (
    RunRow,
    cases,
    load_plan,
    plan_from_obj,
    plan_id,
    write_results_csv,
)
from skyweave2.drone.packets import canonical_json

CONFIG_DIR = Path(__file__).resolve().parents[2] / "configs"
FIRST_PLAN_PATH = CONFIG_DIR / "fullsim_sweep_first.yaml"
CAMERA_PLAN_PATH = CONFIG_DIR / "fullsim_sweep_camera.yaml"
NEW_PLAN_PATHS = {
    "camera_edge": CONFIG_DIR / "fullsim_sweep_camera_edge.yaml",
    "camera_jitter": CONFIG_DIR / "fullsim_sweep_camera_jitter.yaml",
    "wind": CONFIG_DIR / "fullsim_sweep_wind.yaml",
}

VERSIONS = {"skyweave2": "0.1.0", "arducopter": "4.7.0"}
REVISION = "fb402c1d644e4956b1c225c2250da94f93551d0d"
LEGACY_PLAN_IDS = {
    FIRST_PLAN_PATH.name: (
        "785f7b4b6fc28ca26c2d2a4a1a34c786e5b9e01d3579358eb30ed0e83cf4b759"
    ),
    CAMERA_PLAN_PATH.name: (
        "d45510aab934ddb167309b78c28dacf52e5827877d47cbf13680e92f611d029b"
    ),
}
LEGACY_CASE_HASHES = {
    FIRST_PLAN_PATH.name: (
        "3285162421d56d35edbc365615d5a73d848109780a938bacf27acf544a1ba578"
    ),
    CAMERA_PLAN_PATH.name: (
        "63050a1252bdfb969ff78047c9703193aba020fa4a55c89301c1d90c613de6ea"
    ),
}


@pytest.mark.parametrize("path", (FIRST_PLAN_PATH, CAMERA_PLAN_PATH))
def test_x12_followup_legacy_plans_keep_cases_and_plan_ids(path: Path) -> None:
    """[X12]: legacy plans retain their pre-change cases and plan IDs."""
    plan = load_plan(path)
    case_list = cases(plan, seed=1)
    digest = hashlib.sha256(
        canonical_json([case.to_obj() for case in case_list])
    ).hexdigest()
    assert digest == LEGACY_CASE_HASHES[path.name]
    assert plan_id(plan, 1, VERSIONS, REVISION) == LEGACY_PLAN_IDS[path.name]


def test_x12_followup_legacy_seeded_wind_is_unchanged() -> None:
    """[X12]: omitting direction keeps the exact seeded wind mapping."""
    plan = load_plan(FIRST_PLAN_PATH)
    case = next(
        item for item in cases(plan, seed=17) if item.name == "wind_mps-high"
    )
    spec = case.plant_spec(seed=23)
    assert spec.wind is not None
    assert spec.wind.speed_mps == 5.0
    assert spec.wind.from_deg == 18.840147755709033
    assert spec.wind.turbulence_mps == 0.5
    assert spec.wind.change_tc_s == 2.0
    assert spec.wind_from_rel_deg is None


def test_x12_followup_plan_id_tracks_new_grid_values() -> None:
    """[X12]: camera jitter and relative wind values are part of plan identity."""
    base = plan_from_obj(_combined_grid_doc())
    changed = _combined_grid_doc()
    changed["grid"]["values"]["camera_latency_jitter_ms"] = [0, 300]
    changed["grid"]["values"]["wind_from_rel_deg"] = [135]
    assert plan_id(base, 1, VERSIONS, REVISION) != plan_id(
        plan_from_obj(changed), 1, VERSIONS, REVISION
    )


def _combined_grid_doc() -> dict[str, Any]:
    return {
        "schema": "skyweave.fullsim.sweep/1",
        "name": "followups",
        "vehicle": "cone_x_tmotor",
        "law": "pure_pursuit",
        "scenarios": ["S2"],
        "seeds_per_case": 1,
        "random_cases": 0,
        "axes": {},
        "camera_timing": [None],
        "grid": {
            "label": "Provisional",
            "source": "planner's choice; waits for the owner's word",
            "values": {
                "camera_fps": [30, 5],
                "camera_latency_ms": [200],
                "camera_latency_jitter_ms": [0, 100],
                "camera_latency_jitter_max_ms": [1200],
                "wind_mps": [4],
                "wind_from_rel_deg": [90],
            },
        },
    }


def test_x12_followup_grid_loads_lists_cases_writes_columns_and_specs(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X12]: the new grid names survive load, list, CSV and PlantSpec."""
    import skyweave2.drone.fullsim.__main__ as cli
    import skyweave2.drone.sitl as sitl_module

    path = tmp_path / "plan.yaml"
    path.write_text(yaml.safe_dump(_combined_grid_doc(), sort_keys=False))

    def forbidden() -> None:
        raise AssertionError("sweep --list looked for SITL")

    monkeypatch.setattr(sitl_module, "ensure_sitl", forbidden)
    assert cli.main(["sweep", "--seed", "1", "--plan", str(path), "--list"]) == 0
    listed = json.loads(capsys.readouterr().out)
    assert [case["name"] for case in listed] == [
        "nominal",
        "grid-001",
        "grid-002",
        "grid-003",
        "grid-004",
    ]

    plan = load_plan(path)
    all_cases = cases(plan, seed=1)
    case = all_cases[-1]
    assert len(all_cases) == 5
    assert case.name == "grid-004"
    assert case.values == {
        "camera_fps": 5.0,
        "camera_latency_ms": 200.0,
        "camera_latency_jitter_ms": 100.0,
        "camera_latency_jitter_max_ms": 1200.0,
        "wind_mps": 4.0,
        "wind_from_rel_deg": 90.0,
    }
    plant = case.plant_spec(seed=12345)
    assert plant.camera_fps == 5.0
    assert plant.camera_latency_ms == 200.0
    assert plant.camera_latency_jitter_ms == 100.0
    assert plant.camera_latency_jitter_max_ms == 1200.0
    assert plant.wind is not None
    assert plant.wind.speed_mps == 4.0
    assert plant.wind_from_rel_deg == 90.0

    rows = [
        RunRow(
            case=item.name,
            scenario="S2",
            seed=1,
            values=dict(item.values),
        )
        for item in all_cases
    ]
    csv_path = tmp_path / "results.csv"
    write_results_csv(csv_path, plan, rows)
    with csv_path.open(encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        table = list(reader)
    assert reader.fieldnames == [
        "case",
        "scenario",
        "seed",
        "camera_fps",
        "camera_latency_ms",
        "camera_latency_jitter_ms",
        "camera_latency_jitter_max_ms",
        "wind_mps",
        "wind_from_rel_deg",
        "camera_timing",
        "end_reason",
        "replay_ok",
        "passed",
        "final_state",
        "miss_m",
        "closest_approach_m",
        "error",
    ]
    assert table[-1]["camera_latency_jitter_ms"] == "100.0"
    assert table[-1]["camera_latency_jitter_max_ms"] == "1200.0"
    assert table[-1]["wind_mps"] == "4.0"
    assert table[-1]["wind_from_rel_deg"] == "90.0"


@pytest.mark.parametrize(
    ("mutate", "needles"),
    (
        (lambda values: values.update(not_an_axis=[1]), ("not_an_axis",)),
        (
            lambda values: values.update(camera_latency_jitter_ms=[-1]),
            ("camera_latency_jitter_ms", "-1"),
        ),
        (
            lambda values: values.update(
                camera_latency_jitter_max_ms=[float("nan")]
            ),
            ("camera_latency_jitter_max_ms", "nan"),
        ),
        (
            lambda values: values.update(camera_latency_jitter_ms=[1001]),
            ("latency_jitter_ms", "1000"),
        ),
        (
            lambda values: values.update(wind_from_rel_deg=[360]),
            ("wind_from_rel_deg", "360"),
        ),
    ),
    ids=(
        "unknown-grid-name",
        "negative-jitter",
        "nan-jitter-max",
        "jitter-above-camera-limit",
        "relative-wind-out-of-range",
    ),
)
def test_x12_followup_grid_refuses_unknown_names_and_bad_values(
    mutate: Any, needles: tuple[str, ...]
) -> None:
    """[X12]: new grid axes retain strict name and value validation."""
    doc = _combined_grid_doc()
    mutate(doc["grid"]["values"])
    with pytest.raises(ValueError) as excinfo:
        plan_from_obj(doc)
    message = str(excinfo.value)
    for needle in needles:
        assert needle in message


def test_x12_followup_grid_refuses_invalid_camera_combination_early() -> None:
    """[X12]: a grid that overrides a bench stamp past its delivery fails."""
    doc = _combined_grid_doc()
    doc["camera_timing"] = ["cubie_cpu_hot"]
    doc["grid"]["values"]["camera_latency_ms"] = [50]
    with pytest.raises(ValueError, match="stamp can be"):
        plan_from_obj(doc)


def test_x12_followup_relative_wind_requires_speed_in_grid() -> None:
    """[X12]: relative direction without a wind speed is refused early."""
    doc = _combined_grid_doc()
    del doc["grid"]["values"]["wind_mps"]
    with pytest.raises(ValueError, match="requires 'wind_mps'"):
        plan_from_obj(doc)


@pytest.mark.parametrize(
    ("name", "case_count", "run_count", "seeds_per_case", "grid_values"),
    (
        (
            "camera_edge",
            25,
            250,
            10,
            {
                "camera_fps": (10.0, 5.0, 3.0, 2.0),
                "camera_latency_ms": (200.0, 300.0, 400.0, 500.0, 600.0, 700.0),
            },
        ),
        (
            "camera_jitter",
            13,
            65,
            5,
            {
                "camera_fps": (30.0, 5.0),
                "camera_latency_ms": (200.0, 400.0),
                "camera_latency_jitter_ms": (0.0, 100.0, 300.0),
                "camera_latency_jitter_max_ms": (1200.0,),
            },
        ),
        (
            "wind",
            25,
            125,
            5,
            {
                "wind_mps": (3.0, 4.0, 5.0),
                "wind_from_rel_deg": (
                    0.0,
                    45.0,
                    90.0,
                    135.0,
                    180.0,
                    225.0,
                    270.0,
                    315.0,
                ),
            },
        ),
    ),
)
def test_x12_followup_shipped_plans_load_and_size_cases(
    name: str,
    case_count: int,
    run_count: int,
    seeds_per_case: int,
    grid_values: dict[str, tuple[float, ...]],
) -> None:
    """[X12]: each new S2 plan is provisional and sizes its cases and runs."""
    plan = load_plan(NEW_PLAN_PATHS[name])
    assert plan.name == name
    assert plan.scenarios == ("S2",)
    assert plan.seeds_per_case == seeds_per_case
    assert plan.random_cases == 0
    assert plan.axes == ()
    assert plan.camera_timing == (None,)
    assert plan.grid is not None
    assert plan.grid.label == "Provisional"
    assert "planner's choice" in plan.grid.source
    assert "owner's word" in plan.grid.source
    assert dict(plan.grid.values) == grid_values
    assert len(cases(plan, seed=1)) == case_count
    assert (
        len(cases(plan, seed=1))
        * plan.seeds_per_case
        * len(plan.scenarios)
        == run_count
    )
