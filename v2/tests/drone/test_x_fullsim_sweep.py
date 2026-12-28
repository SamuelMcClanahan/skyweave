"""X series: deterministic fullsim assumption sweeps ([X12], Provisional; finding SIM-F48)."""

from __future__ import annotations

import copy
import csv
import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import yaml

from skyweave2.drone.fullsim.sweep import (
    WIND_CHANGE_TIME_S,
    WIND_GUST_FRACTION,
    RunRow,
    all_runs_normal,
    cases,
    load_plan,
    plan_id,
    write_results_csv,
    write_summary,
)

PLAN_PATH = (
    Path(__file__).resolve().parents[2] / "configs" / "fullsim_sweep_first.yaml"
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
    }
    assert summary["cases"]["mass-low"]["S2"] == {
        "runs": 2,
        "passed": 1,
        "landed": 1,
        "miss_p95_m": None,
        "miss_max_m": None,
    }
    assert summary["overall"] == {
        "runs": 4,
        "passed": 2,
        "landed": 3,
        "miss_p95_m": 2.0,
        "miss_max_m": 2.0,
    }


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
