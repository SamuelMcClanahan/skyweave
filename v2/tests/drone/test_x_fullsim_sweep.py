"""X series: deterministic fullsim assumption sweeps ([X12], Provisional; finding SIM-F48)."""

from __future__ import annotations

import copy
import csv
import hashlib
import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import yaml

from skyweave2.drone.fullsim.loop import Variation
from skyweave2.drone.fullsim.sweep import (
    CAMERA_AXES,
    WIND_CHANGE_TIME_S,
    WIND_GUST_FRACTION,
    GridSpec,
    RunRow,
    all_runs_normal,
    cases,
    load_plan,
    plan_from_obj,
    plan_id,
    write_results_csv,
    write_summary,
)
from skyweave2.drone.packets import canonical_json

PLAN_PATH = (
    Path(__file__).resolve().parents[2] / "configs" / "fullsim_sweep_first.yaml"
)
CAMERA_PLAN_PATH = (
    Path(__file__).resolve().parents[2] / "configs" / "fullsim_sweep_camera.yaml"
)


def _raw_plan() -> dict[str, Any]:
    with open(PLAN_PATH, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _write_plan(tmp_path: Path, mutate: Callable[[dict[str, Any]], None]) -> Path:
    doc = copy.deepcopy(_raw_plan())
    mutate(doc)
    path = tmp_path / "plan.yaml"
    path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return path


def test_x12_shipped_sweep_plan_loads() -> None:
    """[X12] (Provisional), finding SIM-F48: the first sweep plan loads with
    its ordered axes, probe count, random cases and camera timings."""
    plan = load_plan(PLAN_PATH)
    assert plan.schema == "skyweave.fullsim.sweep/1"
    assert plan.name == "first"
    assert plan.vehicle == "cone_x_tmotor"
    assert plan.law == "pure_pursuit"
    assert plan.scenarios == ("S2",)
    assert plan.seeds_per_case == 3
    assert plan.random_cases == 12
    assert [axis.name for axis in plan.axes] == [
        "mass",
        "inertia",
        "thrust",
        "torque",
        "motor_lag",
        "rotor_drag",
        "body_drag",
        "com_offset_z_m",
        "wind_mps",
    ]
    assert plan.camera_timing == (None, "cubie_cpu_hot")


def _unknown_top(doc: dict[str, Any]) -> None:
    doc["extra"] = 1


def _missing_top(doc: dict[str, Any]) -> None:
    del doc["vehicle"]


def _wrong_type(doc: dict[str, Any]) -> None:
    doc["seeds_per_case"] = "three"


def _bad_range(doc: dict[str, Any]) -> None:
    doc["axes"]["mass"]["low"] = 1.1
    doc["axes"]["mass"]["high"] = 1.1


def _unknown_scenario(doc: dict[str, Any]) -> None:
    doc["scenarios"] = ["S99"]


def _unknown_timing(doc: dict[str, Any]) -> None:
    doc["camera_timing"] = [None, "not_a_bench_timing"]


def _unknown_axis(doc: dict[str, Any]) -> None:
    doc["axes"]["not_an_axis"] = copy.deepcopy(doc["axes"]["mass"])


def _missing_axis_key(doc: dict[str, Any]) -> None:
    del doc["axes"]["mass"]["source"]


def _unknown_axis_key(doc: dict[str, Any]) -> None:
    doc["axes"]["mass"]["extra"] = 1


@pytest.mark.parametrize(
    "mutate",
    (
        _unknown_top,
        _missing_top,
        _wrong_type,
        _bad_range,
        _unknown_scenario,
        _unknown_timing,
        _unknown_axis,
        _missing_axis_key,
        _unknown_axis_key,
    ),
    ids=(
        "unknown-top-key",
        "missing-key",
        "wrong-type",
        "low-not-below-high",
        "unknown-scenario",
        "unknown-camera-timing",
        "unknown-axis",
        "missing-axis-key",
        "unknown-axis-key",
    ),
)
def test_x12_sweep_plan_refuses_invalid_input(
    tmp_path: Path,
    mutate: Callable[[dict[str, Any]], None],
) -> None:
    """[X12] (Provisional), finding SIM-F48: the plan loader refuses unknown or
    missing keys, wrong types, bad ranges and unknown named values."""
    with pytest.raises(ValueError):
        load_plan(_write_plan(tmp_path, mutate))


def test_x12_sweep_cases_are_ordered_deterministic_and_sized() -> None:
    """[X12] (Provisional), finding SIM-F48: cases are deterministic, in
    nominal/axis/camera/random order, and have the documented count."""
    plan = load_plan(PLAN_PATH)
    first = cases(plan, seed=17)
    second = cases(plan, seed=17)
    assert first == second
    expected = ["nominal"]
    for axis in plan.axes:
        expected.extend((f"{axis.name}-low", f"{axis.name}-high"))
    expected.extend("camera-cubie_cpu_hot" for _ in plan.camera_timing[1:])
    expected.extend(f"random-{index:03d}" for index in range(1, plan.random_cases + 1))
    assert [case.name for case in first] == expected
    assert len(first) == (
        1 + 2 * len(plan.axes) + len(plan.camera_timing) - 1 + plan.random_cases
    )
    assert first[0].camera_timing == plan.camera_timing[0]


def test_x12_sweep_axis_cases_move_only_their_axis() -> None:
    """[X12] (Provisional), finding SIM-F48: each low/high case assigns one
    axis while every other numeric axis keeps its nominal value."""
    plan = load_plan(PLAN_PATH)
    all_cases = {case.name: case for case in cases(plan, seed=17)}
    nominal = all_cases["nominal"]
    for axis in plan.axes:
        for suffix, bound in (("low", axis.low), ("high", axis.high)):
            case = all_cases[f"{axis.name}-{suffix}"]
            assert case.camera_timing == plan.camera_timing[0]
            assert case.values[axis.name] == bound
            for other in plan.axes:
                if other.name != axis.name:
                    assert case.values[other.name] == nominal.values[other.name]


def test_x12_sweep_random_cases_stay_inside_ranges_and_vary_by_seed() -> None:
    """[X12] (Provisional), finding SIM-F48: random cases draw every numeric
    axis inside its range and camera timing from the plan, and a different
    sweep seed gives a different first random case."""
    plan = load_plan(PLAN_PATH)
    first = cases(plan, seed=17)
    other = cases(plan, seed=18)
    random_cases = [case for case in first if case.name.startswith("random-")]
    assert len(random_cases) == plan.random_cases
    for case in random_cases:
        assert case.camera_timing in plan.camera_timing
        for axis in plan.axes:
            value = case.values[axis.name]
            assert value is not None
            assert axis.low <= value <= axis.high
    first_random = next(case for case in first if case.name == "random-001")
    other_random = next(case for case in other if case.name == "random-001")
    assert first_random != other_random


def test_x12_sweep_wind_axis_builds_calm_or_seeded_wind() -> None:
    """[X12] (Provisional), finding SIM-F48: wind zero replaces the world's
    wind with calm, and positive wind uses a seeded direction, 10 % gusts and
    a 2 s change time."""
    plan = load_plan(PLAN_PATH)
    all_cases = {case.name: case for case in cases(plan, seed=17)}
    calm = all_cases["wind_mps-low"].plant_spec(seed=23)
    assert calm.replace_wind
    assert calm.wind is None

    gusty = all_cases["wind_mps-high"].plant_spec(seed=23)
    assert gusty.replace_wind
    assert gusty.wind is not None
    assert gusty.wind.speed_mps == 5.0
    assert gusty.wind.turbulence_mps == 5.0 * WIND_GUST_FRACTION
    assert gusty.wind.change_tc_s == WIND_CHANGE_TIME_S
    assert 0.0 <= gusty.wind.from_deg < 360.0
    assert gusty.wind == all_cases["wind_mps-high"].plant_spec(seed=23).wind
    assert gusty.wind.from_deg != all_cases["wind_mps-high"].plant_spec(seed=24).wind.from_deg


def test_x12_sweep_plan_id_tracks_identity_not_yaml_key_order(tmp_path: Path) -> None:
    """[X12] (Provisional), finding SIM-F48: the plan id changes with seed,
    plan and revision, and ignores the order of YAML keys."""
    plan = load_plan(PLAN_PATH)
    run_versions = {"skyweave2": "0.1.0", "arducopter": "4.7.0"}
    digest = plan_id(plan, 7, run_versions, "revision-a")
    assert digest != plan_id(plan, 8, run_versions, "revision-a")
    assert digest != plan_id(plan, 7, run_versions, "revision-b")

    changed_path = _write_plan(tmp_path, lambda doc: doc.__setitem__("name", "second"))
    assert digest != plan_id(load_plan(changed_path), 7, run_versions, "revision-a")

    raw = _raw_plan()
    reordered = {key: raw[key] for key in reversed(list(raw))}
    reordered["axes"] = {
        name: {key: spec[key] for key in reversed(list(spec))}
        for name, spec in raw["axes"].items()
    }
    path = tmp_path / "reordered.yaml"
    path.write_text(yaml.safe_dump(reordered, sort_keys=False), encoding="utf-8")
    assert digest == plan_id(load_plan(path), 7, run_versions, "revision-a")


def test_x12_sweep_writers_sort_rows_and_summarize_missing_miss(tmp_path: Path) -> None:
    """[X12] (Provisional), finding SIM-F48: the CSV writer sorts rows and
    leaves absent values empty; the summary counts runs, passes and landings
    and returns null miss statistics when a case has no miss. The row values
    are Provisional hand-made test inputs."""
    plan = load_plan(PLAN_PATH)
    rows = [
        RunRow(
            case="mass-low",
            scenario="S2",
            seed=2,
            values={"mass": 0.9},
            camera_timing=None,
            end_reason="landed",
            replay_ok=True,
            passed=True,
            final_state="COMPLETE",
            miss_m=None,
        ),
        RunRow(
            case="nominal",
            scenario="S2",
            seed=2,
            values={"mass": 1.0},
            camera_timing=None,
            end_reason="landed",
            replay_ok=True,
            passed=True,
            final_state="COMPLETE",
            miss_m=1.0,
        ),
        RunRow(
            case="nominal",
            scenario="S2",
            seed=1,
            values={"mass": 1.0},
            camera_timing=None,
            end_reason="landed",
            replay_ok=True,
            passed=False,
            final_state="COMPLETE",
            miss_m=2.0,
        ),
        RunRow(
            case="mass-low",
            scenario="S2",
            seed=1,
            values={"mass": 0.9},
            camera_timing=None,
            end_reason="error: RuntimeError: boom",
            replay_ok=False,
            passed=False,
            final_state=None,
            miss_m=None,
            error="RuntimeError: boom",
        ),
    ]
    csv_path = tmp_path / "results.csv"
    write_results_csv(csv_path, plan, rows)
    with csv_path.open(encoding="utf-8", newline="") as fh:
        table = list(csv.DictReader(fh))
    assert not all_runs_normal(csv_path)
    assert [(row["case"], row["scenario"], row["seed"]) for row in table] == [
        ("nominal", "S2", "1"),
        ("nominal", "S2", "2"),
        ("mass-low", "S2", "1"),
        ("mass-low", "S2", "2"),
    ]
    assert table[0]["miss_m"] == "2.0"
    assert table[2]["error"] == "RuntimeError: boom"
    assert table[2]["miss_m"] == ""
    assert table[2]["replay_ok"] == "false"
    assert table[3]["miss_m"] == ""
    assert table[0]["com_offset_z_m"] == ""

    summary_path = tmp_path / "summary.json"
    summary = write_summary(summary_path, plan, rows)
    assert json.loads(summary_path.read_text(encoding="utf-8")) == summary
    assert summary["cases"]["nominal"]["S2"] == {
        "runs": 2,
        "passed": 1,
        "landed": 2,
        "miss_p95_m": 2.0,
        "miss_max_m": 2.0,
        "no_miss": 0,
        "no_crossing": 0,
        "closest_max_m": None,
    }
    assert summary["cases"]["mass-low"]["S2"] == {
        "runs": 2,
        "passed": 1,
        "landed": 1,
        "miss_p95_m": None,
        "miss_max_m": None,
        "no_miss": 2,
        "no_crossing": 0,
        "closest_max_m": None,
    }
    assert summary["overall"] == {
        "runs": 4,
        "passed": 2,
        "landed": 3,
        "miss_p95_m": 2.0,
        "miss_max_m": 2.0,
        "no_miss": 2,
        "no_crossing": 0,
        "closest_max_m": None,
    }


def test_x12_sweep_summary_counts_runs_with_no_plane_crossing(
    tmp_path: Path,
) -> None:
    """[X12], SIM-F49: committed runs without a plane crossing stay visible
    without changing miss statistics, which use only rows with a miss number."""
    plan = load_plan(PLAN_PATH)
    rows = [
        RunRow(
            case="nominal",
            scenario="S2",
            seed=1,
            passed=True,
            miss_m=0.4,
            closest_approach_m=0.6,
        ),
        RunRow(
            case="nominal",
            scenario="S2",
            seed=2,
            passed=True,
            miss_m=None,
            closest_approach_m=1.5,
        ),
        RunRow(
            case="nominal",
            scenario="S2",
            seed=3,
            passed=False,
            miss_m=None,
            closest_approach_m=None,
        ),
    ]
    csv_path = tmp_path / "results.csv"
    write_results_csv(csv_path, plan, rows)
    with csv_path.open(encoding="utf-8", newline="") as fh:
        table = list(csv.DictReader(fh))
    assert [row["closest_approach_m"] for row in table] == ["0.6", "1.5", ""]

    summary = write_summary(tmp_path / "summary.json", plan, rows)
    for stats in (summary["cases"]["nominal"]["S2"], summary["overall"]):
        assert stats["no_miss"] == 2
        assert stats["no_crossing"] == 1
        assert stats["closest_max_m"] == 1.5
        assert stats["miss_p95_m"] == 0.4
        assert stats["miss_max_m"] == 0.4


def test_x12_sweep_row_from_result_reads_closest_approach_without_miss() -> None:
    """[X12] (Provisional), finding SIM-F49: row building keeps a committed
    run's closest approach when its commit-plane miss is null."""
    from types import SimpleNamespace

    from skyweave2.drone.fullsim.sweep import _row_from_result

    task = SimpleNamespace(
        case=SimpleNamespace(name="nominal", values={}, camera_timing=None),
        scenario="S2",
        seed=7,
    )
    result = SimpleNamespace(
        scorecard={
            "metrics": {
                "commit_plane_miss": {
                    "miss_m": None,
                    "closest_approach_m": 1.5,
                    "t_closest": 123,
                }
            },
            "passed": True,
            "final_state": "COMPLETE",
        },
        end_reason="landed",
        replay_ok=True,
    )
    row = _row_from_result(task, result)
    assert row.miss_m is None
    assert row.closest_approach_m == 1.5


def test_x12_sweep_list_prints_cases_without_sitl(
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X12] (Provisional), finding SIM-F48: ``sweep --list`` prints the case
    JSON without resolving SITL or writing a run directory."""
    import skyweave2.drone.fullsim.__main__ as cli
    import skyweave2.drone.sitl as sitl_module

    def forbidden() -> None:
        raise AssertionError("sweep --list looked for SITL")

    monkeypatch.setattr(sitl_module, "ensure_sitl", forbidden)
    status = cli.main(
        ["sweep", "--seed", "17", "--plan", str(PLAN_PATH), "--list"]
    )
    assert status == 0
    payload = json.loads(capsys.readouterr().out)
    expected = [case.to_obj() for case in cases(load_plan(PLAN_PATH), 17)]
    assert payload == expected
    assert payload[0]["name"] == "nominal"


def test_x12_sweep_command_refuses_missing_plan_or_out() -> None:
    """[X12] (Provisional), finding SIM-F48: the sweep command requires
    ``--plan`` and, unless listing, ``--out``."""
    from skyweave2.drone.fullsim.__main__ import main

    with pytest.raises(SystemExit, match="--plan"):
        main(["sweep", "--seed", "1"])
    with pytest.raises(SystemExit, match="--out"):
        main(["sweep", "--seed", "1", "--plan", str(PLAN_PATH)])


def _grid_doc() -> dict[str, Any]:
    with open(CAMERA_PLAN_PATH, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def test_x12_f49_camera_grid_plan_loads_and_expands_cases() -> None:
    """[X12] (Provisional), finding SIM-F49: the camera plan loads as a
    6-by-6 full product after nominal, with the first axis outermost and
    numeric camera values carried into each plant."""
    plan = load_plan(CAMERA_PLAN_PATH)
    assert CAMERA_AXES == ("camera_fps", "camera_latency_ms")
    assert plan.name == "camera"
    assert plan.axes == ()
    assert plan.camera_timing == (None,)
    assert plan.random_cases == 0
    assert plan.grid == GridSpec(
        label="Provisional",
        source=(
            "between the harness's default camera (60 frames per second, 27.3 ms) "
            "and the bench record cubie_cpu_hot (0.7 frames per second, 1334 ms; "
            "SIM-F23); the steps are the planner's choice"
        ),
        values=(
            ("camera_fps", (30.0, 10.0, 5.0, 3.0, 2.0, 1.0)),
            ("camera_latency_ms", (50.0, 100.0, 200.0, 400.0, 700.0, 1000.0)),
        ),
    )
    all_cases = cases(plan, seed=1)
    assert [case.name for case in all_cases] == ["nominal"] + [
        f"grid-{index:03d}" for index in range(1, 37)
    ]
    by_name = {case.name: case for case in all_cases}
    nominal = by_name["nominal"]
    assert nominal.values == {"camera_fps": None, "camera_latency_ms": None}
    assert nominal.camera_timing is None
    expected_edges = {
        "grid-001": (30.0, 50.0),
        "grid-006": (30.0, 1000.0),
        "grid-007": (10.0, 50.0),
        "grid-036": (1.0, 1000.0),
    }
    for name, (fps, latency_ms) in expected_edges.items():
        case = by_name[name]
        assert case.values["camera_fps"] == fps
        assert case.values["camera_latency_ms"] == latency_ms
        assert case.camera_timing == plan.camera_timing[0]
    for case in all_cases[1:]:
        assert case.camera_timing is None
        plant = case.plant_spec(seed=17)
        assert plant.variation == Variation()
        assert plant.camera_timing is None
        assert plant.camera_fps == case.values["camera_fps"]
        assert plant.camera_latency_ms == case.values["camera_latency_ms"]


def test_x12_f49_legacy_plan_omits_grid_and_keeps_its_id() -> None:
    """[X12] (Provisional), finding SIM-F49: a plan without a grid has no
    ``grid`` key in ``to_obj()`` and hashes the same material as the legacy
    YAML plan fields."""
    raw = _raw_plan()
    expected_plan = {
        "schema": raw["schema"],
        "name": raw["name"],
        "vehicle": raw["vehicle"],
        "law": raw["law"],
        "scenarios": list(raw["scenarios"]),
        "seeds_per_case": raw["seeds_per_case"],
        "random_cases": raw["random_cases"],
        "axes": {
            name: {
                "low": float(axis["low"]),
                "high": float(axis["high"]),
                "scale": axis["scale"],
                "label": axis["label"],
                "source": axis["source"],
            }
            for name, axis in raw["axes"].items()
        },
        "camera_timing": list(raw["camera_timing"]),
    }
    versions = {"skyweave2": "0.1.0", "arducopter": "4.7.0"}
    expected_material = {
        "plan": expected_plan,
        "seed": 9,
        "versions": versions,
        "git_revision": "revision-a",
    }
    expected_id = hashlib.sha256(canonical_json(expected_material)).hexdigest()
    plan = load_plan(PLAN_PATH)
    assert "grid" not in plan.to_obj()
    assert plan_id(plan, 9, versions, "revision-a") == expected_id


def _grid_unknown_name(doc: dict[str, Any]) -> None:
    doc["grid"]["values"] = {"not_an_axis": [1.0]}


def _grid_in_both_axes_and_grid(doc: dict[str, Any]) -> None:
    doc["axes"]["mass"] = copy.deepcopy(_raw_plan()["axes"]["mass"])
    doc["grid"]["values"]["mass"] = [0.9]


def _grid_empty_list(doc: dict[str, Any]) -> None:
    doc["grid"]["values"]["camera_fps"] = []


def _grid_duplicate(doc: dict[str, Any]) -> None:
    doc["grid"]["values"]["camera_fps"] = [30, 30]


def _grid_nan(doc: dict[str, Any]) -> None:
    doc["grid"]["values"]["camera_fps"] = [float("nan")]


def _grid_inf(doc: dict[str, Any]) -> None:
    doc["grid"]["values"]["camera_latency_ms"] = [float("inf")]


def _grid_bool(doc: dict[str, Any]) -> None:
    doc["grid"]["values"]["camera_fps"] = [True]


def _grid_zero_fps(doc: dict[str, Any]) -> None:
    doc["grid"]["values"]["camera_fps"] = [0]


def _grid_negative_latency(doc: dict[str, Any]) -> None:
    doc["grid"]["values"]["camera_latency_ms"] = [-50]


def _grid_negative_scale(doc: dict[str, Any]) -> None:
    doc["grid"]["values"] = {"mass": [-0.5, 0.5]}


def _grid_product_too_large(doc: dict[str, Any]) -> None:
    doc["grid"]["values"] = {
        "camera_fps": [float(value) for value in range(1, 18)],
        "camera_latency_ms": [float(value) for value in range(1, 17)],
    }


def _grid_missing_label(doc: dict[str, Any]) -> None:
    del doc["grid"]["label"]


def _grid_missing_source(doc: dict[str, Any]) -> None:
    del doc["grid"]["source"]


def _grid_extra_key(doc: dict[str, Any]) -> None:
    doc["grid"]["extra"] = 1


def _grid_empty_values(doc: dict[str, Any]) -> None:
    doc["grid"]["values"] = {}


def _grid_not_mapping(doc: dict[str, Any]) -> None:
    doc["grid"] = []


def _grid_camera_axis_in_axes(doc: dict[str, Any]) -> None:
    doc["axes"]["camera_fps"] = copy.deepcopy(_raw_plan()["axes"]["mass"])


def _grid_random_without_axes(doc: dict[str, Any]) -> None:
    doc["random_cases"] = 1


@pytest.mark.parametrize(
    ("mutate", "needles"),
    (
        (_grid_unknown_name, ("not_an_axis",)),
        (_grid_in_both_axes_and_grid, ("mass", "axes")),
        (_grid_empty_list, ("camera_fps",)),
        (_grid_duplicate, ("camera_fps", "duplicate", "30")),
        (_grid_nan, ("camera_fps", "nan")),
        (_grid_inf, ("camera_latency_ms", "inf")),
        (_grid_bool, ("camera_fps", "True")),
        (_grid_zero_fps, ("camera_fps", "0")),
        (_grid_negative_latency, ("camera_latency_ms", "-50")),
        (_grid_negative_scale, ("mass", "-0.5")),
        (_grid_product_too_large, ("272", "256")),
        (_grid_missing_label, ("label",)),
        (_grid_missing_source, ("source",)),
        (_grid_extra_key, ("extra",)),
        (_grid_empty_values, ("values",)),
        (_grid_not_mapping, ("grid",)),
        (_grid_camera_axis_in_axes, ("camera_fps",)),
        (_grid_random_without_axes, ("random_cases",)),
    ),
    ids=(
        "unknown-grid-name",
        "axis-and-grid-overlap",
        "empty-value-list",
        "duplicate-value",
        "non-finite-nan",
        "non-finite-inf",
        "bool-value",
        "fps-zero",
        "negative-latency",
        "negative-scale",
        "product-over-256",
        "missing-label",
        "missing-source",
        "extra-grid-key",
        "empty-values-map",
        "grid-not-mapping",
        "camera-name-under-axes",
        "random-cases-without-axes",
    ),
)
def test_x12_f49_sweep_grid_refuses_invalid_input(
    mutate: Callable[[dict[str, Any]], None],
    needles: tuple[str, ...],
) -> None:
    """[X12] (Provisional), finding SIM-F49: malformed grids, invalid values,
    duplicate axes, oversized products and random draws without axes are
    refused with the offending key or value named."""
    doc = _grid_doc()
    mutate(doc)
    with pytest.raises(ValueError) as excinfo:
        plan_from_obj(doc)
    message = str(excinfo.value)
    for needle in needles:
        assert needle in message


def test_x12_f49_random_cases_do_not_draw_grid_axes() -> None:
    """[X12] (Provisional), finding SIM-F49: with an ordinary axis available,
    random cases draw only that axis and leave camera grid values unset."""
    doc = _grid_doc()
    doc["axes"]["mass"] = copy.deepcopy(_raw_plan()["axes"]["mass"])
    doc["random_cases"] = 1
    plan = plan_from_obj(doc)
    random_case = cases(plan, seed=1)[-1]
    assert random_case.name == "random-001"
    assert set(random_case.values) == {"mass"}
    plant = random_case.plant_spec(seed=1)
    assert plant.camera_fps is None
    assert plant.camera_latency_ms is None


def test_x12_f49_csv_appends_grid_columns_after_axes(tmp_path: Path) -> None:
    """[X12] (Provisional), finding SIM-F49: with a grid, CSV columns append
    grid-only names after ordinary axes and leave the nominal camera cells
    empty. The rows are hand-made test inputs."""
    raw_axis = copy.deepcopy(_raw_plan()["axes"]["mass"])
    plan = plan_from_obj(
        {
            "schema": "skyweave.fullsim.sweep/1",
            "name": "csv-grid",
            "vehicle": "cone_x_tmotor",
            "law": "pure_pursuit",
            "scenarios": ["S2"],
            "seeds_per_case": 1,
            "random_cases": 0,
            "axes": {"mass": raw_axis},
            "camera_timing": [None],
            "grid": {
                "label": "Provisional",
                "source": "test values",
                "values": {
                    "camera_fps": [30.0, 10.0],
                    "camera_latency_ms": [50.0, 100.0],
                },
            },
        }
    )
    rows = [
        RunRow(
            case="nominal",
            scenario="S2",
            seed=1,
            values={"mass": 1.0, "camera_fps": None, "camera_latency_ms": None},
            end_reason="landed",
            replay_ok=True,
            passed=True,
        ),
        RunRow(
            case="grid-001",
            scenario="S2",
            seed=1,
            values={"mass": 1.0, "camera_fps": 30.0, "camera_latency_ms": 50.0},
            end_reason="landed",
            replay_ok=True,
            passed=True,
        ),
    ]
    path = tmp_path / "results.csv"
    write_results_csv(path, plan, rows)
    with path.open(encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        table = list(reader)
    assert reader.fieldnames == [
        "case",
        "scenario",
        "seed",
        "mass",
        "camera_fps",
        "camera_latency_ms",
        "camera_timing",
        "end_reason",
        "replay_ok",
        "passed",
        "final_state",
        "miss_m",
        "closest_approach_m",
        "error",
    ]
    assert table[0]["case"] == "nominal"
    assert table[0]["camera_fps"] == ""
    assert table[0]["camera_latency_ms"] == ""
    assert table[1]["case"] == "grid-001"
    assert table[1]["camera_fps"] == "30.0"
    assert table[1]["camera_latency_ms"] == "50.0"
