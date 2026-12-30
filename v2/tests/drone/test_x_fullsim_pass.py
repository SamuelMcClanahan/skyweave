"""X series: whole-pass approach reports beside the fullsim scorecard ([X12])."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from skyweave2.drone.fullsim.loop import FullsimLoop, PlantSpec, pass_report, run_fullsim
from skyweave2.drone.fullsim.sweep import (
    _row_from_result,
    load_plan,
    write_results_csv,
    write_summary,
)
from skyweave2.drone.harness.batch import DEFAULT_SPEEDUP
from skyweave2.drone.harness.camera_sim import Pose
from skyweave2.drone.harness.scorecard import END_LANDED, TruthSample
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import ClosedLoop, RunSpec
from skyweave2.drone.packets import (
    Event,
    MissionState,
    MissionStatePacket,
    TrialEcho,
    TrialType,
)
from skyweave2.drone.recording import Recorder
from skyweave2.drone.sitl import SitlPaths, free_instance

TARGET = "target"
PLAN_PATH = Path(__file__).resolve().parents[2] / "configs" / "fullsim_sweep_first.yaml"


def _sample(
    t_ms: int,
    position: tuple[float, float, float],
    target: tuple[float, float, float],
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> TruthSample:
    return TruthSample(
        t_ms=t_ms,
        pose=Pose(pos_ned=position),
        vel_ned=velocity,
        objects={TARGET: target},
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


def _trial() -> TrialEcho:
    return TrialEcho(
        trial_type=TrialType.TOUCH,
        v_max=2.5,
        alpha=0.4,
        beta=0.1,
        k=5,
        pass_budget=1,
        search_alt=10.0,
        d_s=5.0,
    )


def _mission_packet(t_ms: int, state: MissionState, *events: Event) -> MissionStatePacket:
    return MissionStatePacket(
        t=t_ms,
        mission_state=state,
        engaged_track_id=7 if state in (MissionState.ENGAGED, MissionState.TOUCH) else None,
        trial=_trial(),
        events=events,
    )


def _write_mission_recording(path: Path) -> None:
    recorder = Recorder(path)
    try:
        recorder.packet(
            1000,
            _mission_packet(
                1000,
                MissionState.ENGAGED,
                Event(t=1000, name="engaged:7"),
                Event(t=1000, name="transition:ACQUIRING->ENGAGED"),
            ),
        )
        recorder.packet(
            2000,
            _mission_packet(
                2000,
                MissionState.TOUCH,
                Event(t=2000, name="commit:7:1950"),
                Event(t=2000, name="transition:ENGAGED->TOUCH"),
            ),
        )
        recorder.packet(
            3000,
            _mission_packet(
                3000,
                MissionState.MISS,
                Event(t=3000, name="pass_done"),
                Event(t=3000, name="transition:TOUCH->MISS"),
            ),
        )
    finally:
        recorder.close()


def test_x12_pass_report_after_commit_is_positive() -> None:
    """[X12], XF-28: a whole-pass report keeps a closest approach after commit."""
    samples = [
        _sample(1000, (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(1500, (4.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(2000, (8.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(2500, (10.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(3000, (12.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
    ]

    report = pass_report(samples, TARGET, 1000, 2000, 3000)

    assert report["engaged_t_ms"] == 1000
    assert report["commit_t_ms"] == 2000
    assert report["pass_end_t_ms"] == 3000
    assert report["range_at_commit_m"] == pytest.approx(2.0)
    assert report["along_at_commit_m"] == pytest.approx(2.0)
    assert report["speed_at_commit_mps"] == pytest.approx(4.0)
    assert report["closest_run_m"] == pytest.approx(0.0)
    assert report["closest_run_t_ms"] == 2500
    assert report["closest_minus_commit_ms"] == 500
    assert report["samples"] == 5


def test_x12_pass_report_before_commit_is_negative() -> None:
    """[X12], XF-28: a pre-commit pass has negative along-range and closest time."""
    samples = [
        _sample(1000, (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(2000, (6.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(2500, (10.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(3000, (12.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(3500, (14.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
    ]

    report = pass_report(samples, TARGET, 1000, 3000, 3500)

    assert report["range_at_commit_m"] == pytest.approx(2.0)
    assert report["along_at_commit_m"] == pytest.approx(-2.0)
    assert report["closest_run_m"] == pytest.approx(0.0)
    assert report["closest_run_t_ms"] == 2500
    assert report["closest_minus_commit_ms"] == -500
    assert report["samples"] == 5


def test_x12_pass_report_uses_the_moving_target_position_at_each_sample() -> None:
    """[X12], XF-28: moving targets are measured against their truth at each time."""
    samples = [
        _sample(1000, (0.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(2000, (6.0, 4.0, 0.0), (8.0, 4.0, 0.0)),
        _sample(2500, (9.0, 4.0, 0.0), (9.0, 4.0, 0.0)),
        _sample(3000, (12.0, 4.0, 0.0), (10.0, 4.0, 0.0)),
    ]

    report = pass_report(samples, TARGET, 1000, 2000, 3000)

    assert report["range_at_commit_m"] == pytest.approx(2.0)
    assert report["along_at_commit_m"] == pytest.approx(2.0)
    assert report["closest_run_m"] == pytest.approx(0.0)
    assert report["closest_run_t_ms"] == 2500
    assert report["samples"] == 4


def test_x12_pass_report_without_a_commit_keeps_times_and_nulls() -> None:
    """[X12], XF-28: no commit leaves commit-derived values null."""
    samples = [_sample(1000, (0.0, 0.0, 0.0), (10.0, 0.0, 0.0))]

    report = pass_report(samples, TARGET, 1000, None, None)

    assert report["engaged_t_ms"] == 1000
    assert report["commit_t_ms"] is None
    assert report["pass_end_t_ms"] is None
    assert report["range_at_commit_m"] is None
    assert report["along_at_commit_m"] is None
    assert report["speed_at_commit_mps"] is None
    assert report["closest_run_m"] is None
    assert report["closest_run_t_ms"] is None
    assert report["closest_minus_commit_ms"] is None
    assert report["samples"] == 0


def test_x12_pass_report_without_an_engage_keeps_commit_values() -> None:
    """[X12], XF-28: no engage leaves the engage-relative values null."""
    samples = [
        _sample(2000, (8.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
    ]

    report = pass_report(samples, TARGET, None, 2000, 3000)

    assert report["engaged_t_ms"] is None
    assert report["range_at_commit_m"] == pytest.approx(2.0)
    assert report["along_at_commit_m"] is None
    assert report["speed_at_commit_mps"] == pytest.approx(4.0)
    assert report["closest_run_m"] is None
    assert report["samples"] == 1


def test_x12_pass_report_without_samples_keeps_event_times() -> None:
    """[X12], XF-28: no truth samples leaves every geometry value null."""
    report = pass_report([], TARGET, 1000, 2000, 3000)

    assert report == {
        "target": TARGET,
        "engaged_t_ms": 1000,
        "commit_t_ms": 2000,
        "pass_end_t_ms": 3000,
        "range_at_commit_m": None,
        "along_at_commit_m": None,
        "speed_at_commit_mps": None,
        "closest_run_m": None,
        "closest_run_t_ms": None,
        "closest_minus_commit_ms": None,
        "samples": 0,
    }


def test_x12_external_loop_writes_sorted_pass_report(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """[X12], XF-28: an external loop writes pass.json and preserves its result."""
    seed = probe_seeds("P2", 1)[0]
    spec = _run_spec(tmp_path, "P2", seed)
    loop = FullsimLoop(spec, PlantSpec(external=True))
    samples = [
        _sample(1000, (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(1500, (10.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(2000, (9.5, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
        _sample(3000, (12.0, 0.0, 0.0), (10.0, 0.0, 0.0), (4.0, 0.0, 0.0)),
    ]
    loop.truth_samples = samples
    recording = tmp_path / "recording.jsonl"
    _write_mission_recording(recording)
    result = SimpleNamespace(recording=recording, end_reason="error: RuntimeError: boom")
    monkeypatch.setattr(ClosedLoop, "run", lambda _self: result)

    returned = loop.run()

    assert returned is result
    pass_path = tmp_path / "pass.json"
    assert pass_path.is_file()
    text = pass_path.read_text(encoding="utf-8")
    report = json.loads(text)
    assert list(report) == sorted(report)
    assert report["commit_t_ms"] == 2000
    assert report["closest_minus_commit_ms"] == -500
    assert report["target"] == loop.world.target
    assert report["speed_at_commit_mps"] == pytest.approx(4.0)


def test_x12_pass_report_broken_input_writes_nulls_without_raising(
    tmp_path: Path,
) -> None:
    """[X12], XF-28: broken truth and recording inputs cannot fail the run report."""
    seed = probe_seeds("P2", 1)[0]
    loop = FullsimLoop(_run_spec(tmp_path, "P2", seed), PlantSpec(external=True))
    loop.truth_samples = None  # type: ignore[assignment]

    loop._write_pass(SimpleNamespace(recording=tmp_path / "missing.jsonl"))

    report = json.loads((tmp_path / "pass.json").read_text(encoding="utf-8"))
    assert list(report) == sorted(report)
    assert report["target"] == loop.world.target
    assert all(
        report[key] is None
        for key in (
            "engaged_t_ms",
            "commit_t_ms",
            "pass_end_t_ms",
            "range_at_commit_m",
            "along_at_commit_m",
            "speed_at_commit_mps",
            "closest_run_m",
            "closest_run_t_ms",
            "closest_minus_commit_ms",
        )
    )
    assert report["samples"] == 0


def test_x12_sweep_reads_pass_files_and_keeps_existing_outputs(tmp_path: Path) -> None:
    """[X12], XF-27/28: sweep rows add pass metrics without changing miss fields."""
    plan = load_plan(PLAN_PATH)

    def row(
        case: str,
        seed: int,
        *,
        passed: bool,
        miss: float | None,
        closest: float | None,
        pass_doc: dict[str, object] | None,
    ):
        out_dir = tmp_path / "runs" / case / str(seed)
        out_dir.mkdir(parents=True)
        if pass_doc is not None:
            (out_dir / "pass.json").write_text(
                json.dumps(pass_doc, sort_keys=True), encoding="utf-8"
            )
        task = SimpleNamespace(
            case=SimpleNamespace(name=case, values={}, camera_timing=None),
            scenario="S2",
            seed=seed,
            spec=SimpleNamespace(out_dir=out_dir),
        )
        result = SimpleNamespace(
            scorecard={
                "metrics": {
                    "commit_plane_miss": {
                        "miss_m": miss,
                        "closest_approach_m": closest,
                    }
                },
                "passed": passed,
                "final_state": "COMPLETE",
            },
            end_reason=END_LANDED,
            replay_ok=True,
        )
        return _row_from_result(task, result)

    rows = [
        row(
            "nominal",
            1,
            passed=True,
            miss=0.4,
            closest=0.6,
            pass_doc={
                "range_at_commit_m": 0.5,
                "along_at_commit_m": -0.5,
                "closest_run_m": 0.3,
                "closest_minus_commit_ms": -100,
            },
        ),
        row(
            "nominal",
            2,
            passed=True,
            miss=None,
            closest=1.5,
            pass_doc={
                "range_at_commit_m": 1.1,
                "along_at_commit_m": 1.0,
                "closest_run_m": 0.9,
                "closest_minus_commit_ms": 250,
            },
        ),
        row(
            "mass-low",
            1,
            passed=False,
            miss=None,
            closest=None,
            pass_doc=None,
        ),
    ]

    csv_path = tmp_path / "results.csv"
    write_results_csv(csv_path, plan, rows)
    with csv_path.open(encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        table = list(reader)
    assert reader.fieldnames is not None
    assert reader.fieldnames[-12:] == [
        "camera_timing",
        "end_reason",
        "replay_ok",
        "passed",
        "final_state",
        "miss_m",
        "closest_approach_m",
        "error",
        "range_at_commit_m",
        "along_at_commit_m",
        "closest_run_m",
        "closest_minus_commit_ms",
    ]
    assert [
        (
            row["passed"],
            row["miss_m"],
            row["closest_approach_m"],
            row["range_at_commit_m"],
            row["along_at_commit_m"],
            row["closest_run_m"],
            row["closest_minus_commit_ms"],
        )
        for row in table
    ] == [
        ("true", "0.4", "0.6", "0.5", "-0.5", "0.3", "-100"),
        ("true", "", "1.5", "1.1", "1.0", "0.9", "250"),
        ("false", "", "", "", "", "", ""),
    ]

    summary = write_summary(tmp_path / "summary.json", plan, rows)
    nominal = summary["cases"]["nominal"]["S2"]
    assert nominal["runs"] == 2
    assert nominal["passed"] == 2
    assert nominal["landed"] == 2
    assert nominal["miss_p95_m"] == pytest.approx(0.4)
    assert nominal["miss_max_m"] == pytest.approx(0.4)
    assert nominal["no_miss"] == 1
    assert nominal["no_crossing"] == 1
    assert nominal["closest_max_m"] == pytest.approx(1.5)
    assert nominal["closest_run_max_m"] == pytest.approx(0.9)
    assert nominal["closest_before_commit"] == 1

    missing = summary["cases"]["mass-low"]["S2"]
    assert missing["no_miss"] == 1
    assert missing["no_crossing"] == 0
    assert missing["closest_max_m"] is None
    assert missing["closest_run_max_m"] is None
    assert missing["closest_before_commit"] == 0
    assert summary["overall"]["miss_max_m"] == pytest.approx(0.4)
    assert summary["overall"]["closest_run_max_m"] == pytest.approx(0.9)
    assert summary["overall"]["closest_before_commit"] == 1

    missing_csv = tmp_path / "missing.csv"
    write_results_csv(missing_csv, plan, [rows[2]])
    with missing_csv.open(encoding="utf-8", newline="") as fh:
        missing_table = list(csv.DictReader(fh))
    assert missing_table[0]["range_at_commit_m"] == ""
    assert missing_table[0]["along_at_commit_m"] == ""
    assert missing_table[0]["closest_run_m"] == ""
    assert missing_table[0]["closest_minus_commit_ms"] == ""
    missing_summary = write_summary(tmp_path / "missing-summary.json", plan, [rows[2]])
    missing_stats = missing_summary["cases"]["mass-low"]["S2"]
    assert missing_stats["closest_run_max_m"] is None
    assert missing_stats["closest_before_commit"] == 0


@pytest.mark.slow
@pytest.mark.sitl
def test_x12_s2_writes_pass_report_with_commit_time(
    tmp_path: Path, sitl_paths: SitlPaths
) -> None:
    """[X12], XF-28: a real S2 loop writes pass.json with its commit timestamp."""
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
    pass_path = tmp_path / "pass.json"
    assert pass_path.is_file()
    report = json.loads(pass_path.read_text(encoding="utf-8"))
    assert report["target"] == "target"
    assert isinstance(report["commit_t_ms"], int)
