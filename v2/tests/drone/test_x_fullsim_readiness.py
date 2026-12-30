"""X series: readiness runs ([X16]) over the fullsim sweep machinery ([X12])."""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
import yaml

from skyweave2.drone.fullsim.loop import PlantSpec
from skyweave2.drone.fullsim.readiness import (
    list_suites,
    load_plan,
    plan_from_obj,
    run_readiness,
)
from skyweave2.drone.fullsim.sweep import cases
from skyweave2.drone.fullsim.sweep import (
    plan_from_obj as sweep_plan_from_obj,
)
from skyweave2.drone.fullsim.sweep import (
    plan_id as sweep_plan_id,
)
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import probe_seeds
from skyweave2.drone.harness.sitl_loop import RunSpec
from skyweave2.drone.packets import canonical_json
from skyweave2.drone.sitl import SitlPaths


def _sweep_doc() -> dict[str, Any]:
    return {
        "schema": "skyweave.fullsim.sweep/1",
        "name": "picture-check",
        "vehicle": "cone_x_tmotor",
        "law": "pure_pursuit",
        "scenarios": ["S2"],
        "seeds_per_case": 1,
        "random_cases": 0,
        "axes": {
            "mass": {
                "low": 0.9,
                "high": 1.1,
                "scale": "linear",
                "label": "Provisional",
                "source": "test range",
            }
        },
        "camera_timing": [None],
    }


def _suite(name: str, expect: str, **updates: Any) -> dict[str, Any]:
    suite: dict[str, Any] = {
        "name": name,
        "what": f"the {name} case",
        "scenarios": ["S2"],
        "seeds": 2,
        "expect": expect,
    }
    if expect == "hit":
        suite["min_hits"] = 2
    suite.update(updates)
    return suite


def _plan_doc(suites: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    return {
        "schema": "skyweave.fullsim.readiness/1",
        "name": "e1-touch",
        "vehicle": "cone_x_tmotor",
        "law": "pure_pursuit",
        "label": "Provisional",
        "source": "test planner; waits for the owner's word",
        "not_covered": ["wind faults are outside this test plan"],
        "suites": suites
        if suites is not None
        else [
            _suite(
                "hit-calm",
                "hit",
                pictures="painted",
                detector="red",
                sensor_step=True,
                values={"wind_mps": 0},
                camera_timing=None,
                known=None,
            )
        ],
    }


def _write_yaml(path: Path, doc: dict[str, Any]) -> Path:
    path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return path


def _fake_runner(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
    """A deterministic stand-in for the SITL-backed run boundary."""
    suite = spec.out_dir.parents[1].name
    spec.out_dir.mkdir(parents=True, exist_ok=True)
    first = spec.seed == probe_seeds(spec.scenario, 1)[0]
    end_reason = END_LANDED
    passed = True
    hit = True
    hit_in_pass = True
    write_hit = True
    if suite == "hit-gap":
        hit_in_pass = not first
    elif suite == "not-landed":
        end_reason = "timeout"
        passed = False
    elif suite == "missing-hit":
        write_hit = False
    elif suite == "safe-calm":
        write_hit = False
    elif suite == "report-finding":
        passed = False
        hit = False
        hit_in_pass = False
    elif suite == "broken-run":
        raise RuntimeError(f"boom in {spec.out_dir}")

    (spec.out_dir / "plant.json").write_text(
        json.dumps(
            {
                "vehicle": plant.vehicle,
                "model_id": "fake-model-id",
                "pictures": plant.pictures,
                "detector": plant.detector,
                "sensor_step": plant.sensor_step,
            },
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    (spec.out_dir / "pass.json").write_text(
        json.dumps(
            {
                "range_at_commit_m": 1.0,
                "along_at_commit_m": 0.2,
                "closest_run_m": 0.4,
                "closest_minus_commit_ms": -100 if first else 50,
            },
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    if write_hit:
        (spec.out_dir / "hit.json").write_text(
            json.dumps(
                {"hit": hit, "hit_in_pass": hit_in_pass},
                sort_keys=True,
            ),
            encoding="utf-8",
        )
    (spec.out_dir / "detect.json").write_text(
        json.dumps(
            {
                "target_wholly_in_view": 10,
                "target_found": 9,
                "centre_error_px": {"median": 0.2, "max": 0.5},
            },
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    return SimpleNamespace(
        spec=spec,
        scorecard={
            "passed": passed,
            "final_state": "COMPLETE",
            "metrics": {
                "commit_plane_miss": {
                    "miss_m": 0.25,
                    "closest_approach_m": 0.5,
                }
            },
        },
        end_reason=end_reason,
        replay_ok=True,
    )


def _retry_runner(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
    spec.out_dir.mkdir(parents=True, exist_ok=True)
    marker = spec.out_dir / "attempt.txt"
    if not marker.exists():
        marker.write_text("1", encoding="utf-8")
        return SimpleNamespace(
            spec=spec,
            scorecard={"passed": False, "final_state": "STARTING"},
            end_reason="error: StartupError: try again",
            replay_ok=False,
        )
    return _fake_runner(spec, plant)


def _sitl_paths(tmp_path: Path) -> SitlPaths:
    return SitlPaths(
        binary=tmp_path / "not-started-arducopter",
        parm=tmp_path / "not-read-copter.parm",
    )


def _fly(
    plan: Any,
    tmp_path: Path,
    name: str = "out",
    *,
    suites: list[str] | None = None,
    runner: Any = _fake_runner,
    jobs: int = 2,
    in_process: bool = True,
) -> tuple[dict[str, Any], Path]:
    out = tmp_path / name
    report = run_readiness(
        plan,
        seed=17,
        out=out,
        jobs=jobs,
        speedup=2.0,
        sitl_paths=_sitl_paths(tmp_path),
        instance_base=20,
        suites=suites,
        runner=runner,
        in_process=in_process,
    )
    return report, out


def test_x16_x12_sweep_picture_options_reach_plants_and_legacy_id_is_unchanged() -> None:
    """[X16][X12]: sweep picture options reach every plant while legacy plan
    identity stays on the pre-option material."""
    legacy_doc = _sweep_doc()
    legacy = sweep_plan_from_obj(legacy_doc)
    versions = {"skyweave2": "0.1.0", "arducopter": "4.7.0"}
    expected_material = {
        "plan": legacy_doc,
        "seed": 7,
        "versions": versions,
        "git_revision": "revision-a",
    }
    expected_id = hashlib.sha256(canonical_json(expected_material)).hexdigest()
    assert "pictures" not in legacy.to_obj()
    assert sweep_plan_id(legacy, 7, versions, "revision-a") == expected_id
    for case in cases(legacy, seed=17):
        plant = case.plant_spec(seed=23)
        assert plant.pictures is None
        assert plant.detector == "red"
        assert plant.sensor_step is True

    pictured_doc = copy.deepcopy(legacy_doc)
    pictured_doc["pictures"] = "painted"
    pictured = sweep_plan_from_obj(pictured_doc)
    assert pictured.to_obj()["pictures"] == "painted"
    assert "detector" not in pictured.to_obj()
    assert "sensor_step" not in pictured.to_obj()
    for case in cases(pictured, seed=17):
        plant = case.plant_spec(seed=23)
        assert plant.pictures == "painted"
        assert plant.detector == "red"
        assert plant.sensor_step is True

    explicit_doc = copy.deepcopy(pictured_doc)
    explicit_doc["detector"] = "red"
    explicit_doc["sensor_step"] = False
    explicit = sweep_plan_from_obj(explicit_doc)
    assert explicit.to_obj()["detector"] == "red"
    assert explicit.to_obj()["sensor_step"] is False
    assert cases(explicit, seed=17)[0].plant_spec(seed=23).sensor_step is False


def test_x16_x12_sweep_picture_options_refuse_onnx() -> None:
    """[X16][X12]: a sweep plan refuses the onnx detector explicitly."""
    doc = _sweep_doc()
    doc["detector"] = "onnx"
    with pytest.raises(ValueError, match="onnx.*refused.*plan"):
        sweep_plan_from_obj(doc)


def test_x16_readiness_good_file_loads_and_values_use_sweep_plant_conversion(
    tmp_path: Path,
) -> None:
    """[X16]: a good readiness plan loads and its scalar values become the
    same PlantSpec that the sweep grid builds."""
    doc = _plan_doc()
    del doc["suites"][0]["min_hits"]
    doc["suites"][0]["values"] = {
        "wind_mps": 3,
        "wind_from_rel_deg": 90,
        "camera_fps": 5,
        "mass": 1.1,
    }
    plan = load_plan(_write_yaml(tmp_path / "ready.yaml", doc))
    suite = plan.suites[0]
    assert plan.name == "e1-touch"
    assert suite.seeds == 2
    assert suite.run_count == 2
    assert suite.min_hits == 2
    assert suite.settings()["detector"] == "red"
    assert suite.settings()["sensor_step"] is True
    plant = suite.plant_spec(plan.vehicle, seed=23)
    assert plant.pictures == "painted"
    assert plant.wind is not None
    assert plant.wind.speed_mps == 3.0
    assert plant.wind_from_rel_deg == 90.0
    assert plant.camera_fps == 5.0
    assert plant.variation.mass == 1.1


def _mutate_unknown_suite_key(doc: dict[str, Any]) -> None:
    doc["suites"][0]["extra"] = 1


def _mutate_duplicate_suite(doc: dict[str, Any]) -> None:
    doc["suites"].append(copy.deepcopy(doc["suites"][0]))


def _mutate_empty_suites(doc: dict[str, Any]) -> None:
    doc["suites"] = []


def _mutate_zero_seeds(doc: dict[str, Any]) -> None:
    doc["suites"][0]["seeds"] = 0


def _mutate_unknown_expect(doc: dict[str, Any]) -> None:
    doc["suites"][0]["expect"] = "maybe"


def _mutate_onnx(doc: dict[str, Any]) -> None:
    doc["suites"][0]["detector"] = "onnx"


def _mutate_unknown_value(doc: dict[str, Any]) -> None:
    doc["suites"][0]["values"] = {"not_an_axis": 1}


def _mutate_value_list(doc: dict[str, Any]) -> None:
    doc["suites"][0]["values"] = {"wind_mps": [1, 2]}


def _mutate_relative_wind(doc: dict[str, Any]) -> None:
    doc["suites"][0]["values"] = {"wind_from_rel_deg": 90}


@pytest.mark.parametrize(
    ("mutate", "needle"),
    (
        (lambda doc: doc.__setitem__("extra", 1), "unknown keys"),
        (_mutate_unknown_suite_key, "extra"),
        (_mutate_duplicate_suite, "duplicate suite"),
        (_mutate_empty_suites, "non-empty"),
        (_mutate_zero_seeds, "seeds"),
        (_mutate_unknown_expect, "unknown expect"),
        (_mutate_onnx, "onnx.*refused.*plan"),
        (_mutate_unknown_value, "not_an_axis"),
        (_mutate_value_list, "finite number"),
        (_mutate_relative_wind, "requires 'wind_mps'"),
    ),
    ids=(
        "unknown-top-key",
        "unknown-suite-key",
        "duplicate-suite-name",
        "empty-suites",
        "zero-seeds",
        "unknown-expect",
        "onnx-detector",
        "unknown-value-name",
        "more-than-one-value",
        "relative-wind-without-speed",
    ),
)
def test_x16_readiness_plan_refuses_invalid_input(
    mutate: Any, needle: str
) -> None:
    """[X16]: malformed plans and unknown or unsupported settings are refused."""
    doc = _plan_doc()
    mutate(doc)
    with pytest.raises(ValueError, match=needle):
        plan_from_obj(doc)


def test_x16_all_passing_suites_make_ready_and_report_never_fails(
    tmp_path: Path,
) -> None:
    """[X16]: all hit and safe suites pass, a report suite never fails, and
    detector and miss numbers appear in the suite report."""
    plan = plan_from_obj(
        _plan_doc(
            [
                _suite("hit-calm", "hit", values={"wind_mps": 0}),
                _suite("safe-calm", "safe", seeds=2),
                _suite("report-finding", "report", seeds=1, known="SIM-T1"),
            ]
        )
    )
    report, out = _fly(plan, tmp_path)
    assert report["ready_in_sim"] is True
    assert report["overall"] == "ready"
    assert report["model_id"] == "fake-model-id"
    assert report["plan_id"] == sweep_plan_id(
        plan, 17, report["versions"], report["git_revision"]
    )
    by_name = {suite["name"]: suite for suite in report["suites"]}
    assert by_name["hit-calm"]["verdict"] == "pass"
    assert by_name["hit-calm"]["counts"] == {
        "runs": 2,
        "normal": 2,
        "passed": 2,
        "hits": 2,
        "hits_in_pass": 2,
        "hit_unknown": 0,
        "errors": 0,
    }
    assert by_name["safe-calm"]["verdict"] == "pass"
    assert by_name["safe-calm"]["counts"]["hits"] == 0
    report_suite = by_name["report-finding"]
    assert report_suite["verdict"] == "report"
    assert report_suite["counts"]["hits"] == 0
    assert report_suite["counts"]["hits_in_pass"] == 0
    assert report_suite["summary"]["miss_max_m"] == 0.25
    row = report_suite["runs"][0]
    assert row["target_wholly_in_view"] == 10
    assert row["target_found"] == 9
    assert row["centre_error_px"] == {"median": 0.2, "max": 0.5}
    assert (
        out
        / "report-finding"
        / "S2"
        / str(probe_seeds("S2", 1)[0])
        / "hit.json"
    ).is_file()


def test_x16_hit_suite_fails_when_hit_in_pass_below_minimum(
    tmp_path: Path,
) -> None:
    """[X16]: one hit outside the pass makes min_hits equal to runs fail."""
    plan = plan_from_obj(_plan_doc([_suite("hit-gap", "hit", min_hits=2)]))
    report, _ = _fly(plan, tmp_path)
    suite = report["suites"][0]
    assert suite["verdict"] == "fail"
    assert suite["counts"]["hits_in_pass"] == 1
    assert report["ready_in_sim"] is False


def test_x16_hit_suite_fails_when_a_run_did_not_land(tmp_path: Path) -> None:
    """[X16]: a run without the landed end reason is not normal and fails."""
    plan = plan_from_obj(
        _plan_doc([_suite("not-landed", "hit", seeds=1, min_hits=1)])
    )
    report, _ = _fly(plan, tmp_path)
    suite = report["suites"][0]
    assert suite["verdict"] == "fail"
    assert suite["counts"]["normal"] == 0
    assert suite["runs"][0]["end_reason"] == "timeout"


def test_x16_hit_suite_fails_without_hit_json(tmp_path: Path) -> None:
    """[X16]: a normal, passing hit run with no hit.json cannot pass."""
    plan = plan_from_obj(
        _plan_doc([_suite("missing-hit", "hit", seeds=1, min_hits=1)])
    )
    report, _ = _fly(plan, tmp_path)
    suite = report["suites"][0]
    assert suite["verdict"] == "fail"
    assert suite["counts"]["hit_unknown"] == 1
    assert suite["runs"][0]["hit"] is None


def test_x16_safe_suite_passes_without_hits(tmp_path: Path) -> None:
    """[X16]: a safe suite uses the scenario scorecard, not the hit measure."""
    plan = plan_from_obj(
        _plan_doc([_suite("safe-calm", "safe", seeds=2)])
    )
    report, _ = _fly(plan, tmp_path)
    suite = report["suites"][0]
    assert suite["verdict"] == "pass"
    assert suite["counts"]["hits"] == 0
    assert suite["counts"]["hit_unknown"] == 2


def test_x16_unflyable_run_fails_and_report_contains_no_machine_path(
    tmp_path: Path,
) -> None:
    """[X16]: a raised run becomes a failed, path-free row and a failed suite."""
    plan = plan_from_obj(
        _plan_doc([_suite("broken-run", "hit", seeds=1, min_hits=1)])
    )
    report, out = _fly(plan, tmp_path)
    suite = report["suites"][0]
    assert suite["verdict"] == "fail"
    assert suite["counts"]["errors"] == 1
    assert suite["runs"][0]["end_reason"] == "error: RuntimeError"
    text = (out / "readiness.json").read_text(encoding="utf-8")
    assert str(tmp_path) not in text
    assert "/private/" not in text
    assert "/tmp/" not in text


def test_x16_partial_selection_is_not_ready_in_sim(tmp_path: Path) -> None:
    """[X16]: flying only one passing suite still has overall verdict partial."""
    plan = plan_from_obj(
        _plan_doc([_suite("hit-calm", "hit"), _suite("safe-calm", "safe")])
    )
    report, _ = _fly(plan, tmp_path, suites=["hit-calm"])
    assert [suite["name"] for suite in report["suites"]] == ["hit-calm"]
    assert report["overall"] == "partial"
    assert report["ready_in_sim"] is False


def test_x16_report_files_are_deterministic_sorted_and_human_readable(
    tmp_path: Path,
) -> None:
    """[X16]: JSON is canonical and path-free; Markdown has the table, a
    failed suite's breaking runs and the plan's not-covered lines."""
    doc = _plan_doc([_suite("hit-gap", "hit", min_hits=2)])
    doc["not_covered"] = [
        "camera faults are outside this test plan",
        "real sensor noise is outside this test plan",
    ]
    plan = plan_from_obj(doc)
    first, first_dir = _fly(plan, tmp_path, "first")
    second, second_dir = _fly(plan, tmp_path, "second")
    assert first == second
    first_bytes = (first_dir / "readiness.json").read_bytes()
    assert first_bytes == (second_dir / "readiness.json").read_bytes()
    parsed = json.loads(first_bytes)
    assert first_bytes == canonical_json(parsed) + b"\n"
    assert str(tmp_path) not in first_bytes.decode("utf-8")
    row = parsed["suites"][0]["runs"][0]
    assert {
        "end_reason",
        "passed",
        "replay_ok",
        "final_state",
        "miss_m",
        "closest_run_m",
        "hit",
        "hit_in_pass",
        "closest_minus_commit_ms",
        "target_wholly_in_view",
        "target_found",
        "centre_error_px",
    } <= set(row)
    markdown = (first_dir / "readiness.md").read_text(encoding="utf-8")
    assert "| Suite | What | Runs | Normal | Passed | Hits in pass | Verdict | Known |" in markdown
    assert "### hit-gap" in markdown
    assert str(probe_seeds("S2", 1)[0]) in markdown
    for line in doc["not_covered"]:
        assert f"- {line}" in markdown
    assert (
        "Every number is Provisional, from a simulator, on probe seeds, and is not "
        "an acceptance result."
    ) in markdown


def test_x16_list_prints_counts_without_sitl_or_output(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X16]: --list reports suite names and runs without resolving SITL or
    invoking the readiness runner."""
    import skyweave2.drone.fullsim.__main__ as cli
    import skyweave2.drone.fullsim.readiness as readiness_module
    import skyweave2.drone.sitl as sitl_module

    path = _write_yaml(
        tmp_path / "plan.yaml",
        _plan_doc([_suite("hit-calm", "hit"), _suite("safe-calm", "safe", seeds=3)]),
    )
    plan = load_plan(path)
    assert list_suites(plan) == [
        {"name": "hit-calm", "runs": 2},
        {"name": "safe-calm", "runs": 3},
    ]

    def forbidden(*_args: Any, **_kwargs: Any) -> Any:
        raise AssertionError("--list crossed the SITL or runner boundary")

    monkeypatch.setattr(sitl_module, "ensure_sitl", forbidden)
    monkeypatch.setattr(readiness_module, "run_readiness", forbidden)
    status = cli.main(["readiness", "--plan", str(path), "--seed", "17", "--list"])
    assert status == 0
    assert json.loads(capsys.readouterr().out) == list_suites(plan)
    assert not (tmp_path / "out").exists()


def test_x16_strict_changes_only_the_exit_status(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X16]: a written failing report exits 0 normally and 1 under --strict."""
    import skyweave2.drone.fullsim.__main__ as cli
    import skyweave2.drone.fullsim.readiness as readiness_module
    import skyweave2.drone.sitl as sitl_module

    path = _write_yaml(tmp_path / "plan.yaml", _plan_doc())
    monkeypatch.setattr(
        sitl_module,
        "ensure_sitl",
        lambda: _sitl_paths(tmp_path),
    )

    def fake_readiness(*args: Any, **kwargs: Any) -> dict[str, Any]:
        del args
        out = Path(kwargs["out"])
        out.mkdir(parents=True, exist_ok=True)
        (out / "readiness.json").write_text('{"ready_in_sim":false}\n', encoding="utf-8")
        (out / "readiness.md").write_text("Overall: ready_in_sim false\n", encoding="utf-8")
        return {"ready_in_sim": False, "overall": "not_ready"}

    monkeypatch.setattr(readiness_module, "run_readiness", fake_readiness)
    base = [
        "readiness",
        "--plan",
        str(path),
        "--seed",
        "17",
        "--out",
        str(tmp_path / "out"),
    ]
    assert cli.main(base) == 0
    assert (tmp_path / "out" / "readiness.json").is_file()
    assert cli.main([*base, "--strict"]) == 1
    capsys.readouterr()


def test_x16_worker_retry_matches_the_sweep(tmp_path: Path) -> None:
    """[X16][X12]: the shared worker retries a retryable start failure once."""
    plan = plan_from_obj(
        _plan_doc([_suite("retry-case", "hit", seeds=1, min_hits=1)])
    )
    report, out = _fly(
        plan,
        tmp_path,
        runner=_retry_runner,
        jobs=1,
        in_process=False,
    )
    run_dir = out / "retry-case" / "S2" / str(probe_seeds("S2", 1)[0])
    assert (run_dir / "attempt.txt").read_text(encoding="utf-8") == "1"
    assert report["suites"][0]["verdict"] == "pass"
    assert report["suites"][0]["counts"]["normal"] == 1
