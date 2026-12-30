"""X series: full-loop balloon hits and their sweep values ([X12], Provisional)."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from skyweave2.drone.fullsim.loop import (
    FullsimLoop,
    hit_report,
    target_radius_m,
)
from skyweave2.drone.fullsim.sweep import (
    RunRow,
    _row_from_result,
    load_plan,
    write_results_csv,
    write_summary,
)
from skyweave2.drone.harness.camera_sim import Pose
from skyweave2.drone.harness.scorecard import END_LANDED, TruthSample

TARGET = "target"
PLAN_PATH = Path(__file__).resolve().parents[2] / "configs" / "fullsim_sweep_first.yaml"


def _sample(
    t_ms: int,
    position: tuple[float, float, float],
    target: tuple[float, float, float],
) -> TruthSample:
    return TruthSample(
        t_ms=t_ms,
        pose=Pose(pos_ned=position),
        vel_ned=(0.0, 0.0, 0.0),
        objects={TARGET: target},
    )


def test_x12_hit_through_balloon_centre_uses_first_inside_sample() -> None:
    """[X12] (Provisional): a centre pass has a hit at the first sample in range."""
    samples = [
        _sample(1000, (8.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(2000, (9.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(2100, (9.75, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(2200, (10.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(3000, (11.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
    ]

    report = hit_report(
        samples,
        TARGET,
        1000,
        2000,
        3000,
        target_radius_m=0.5,
    )

    assert set(report) == {
        "target",
        "target_radius_m",
        "hit",
        "hit_t_ms",
        "hit_minus_commit_ms",
        "hit_in_pass",
    }
    assert report["target_radius_m"] == pytest.approx(0.5)
    assert report["hit"] is True
    assert report["hit_t_ms"] == 2100
    assert report["hit_minus_commit_ms"] == 100
    assert report["hit_in_pass"] is True


def test_x12_pass_clear_of_balloon_is_not_a_hit() -> None:
    """[X12] (Provisional): staying 0.6 m from a 0.5 m balloon is a miss."""
    samples = [
        _sample(1000, (9.0, 0.6, 0.0), (10.0, 0.0, 0.0)),
        _sample(2000, (9.5, 0.6, 0.0), (10.0, 0.0, 0.0)),
        _sample(3000, (11.0, 0.6, 0.0), (10.0, 0.0, 0.0)),
    ]

    report = hit_report(
        samples,
        TARGET,
        1000,
        2000,
        3000,
        target_radius_m=0.5,
    )

    assert report["hit"] is False
    assert report["hit_in_pass"] is False
    assert report["hit_t_ms"] is None


def test_x12_hit_before_commit_is_not_hit_in_pass() -> None:
    """[X12], XF-29 (Provisional): a pursuit contact before commit is marked."""
    samples = [
        _sample(1000, (9.9, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(2000, (10.5, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(3000, (11.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
    ]

    report = hit_report(
        samples,
        TARGET,
        1000,
        2000,
        3000,
        target_radius_m=0.5,
    )

    assert report["hit"] is True
    assert report["hit_minus_commit_ms"] == -1000
    assert report["hit_in_pass"] is False


@pytest.mark.parametrize(
    "radius",
    (None, 0.0, -0.5, float("nan"), True),
    ids=("missing", "zero", "negative", "nan", "boolean"),
)
def test_x12_invalid_target_radius_leaves_hit_unknown(radius: object) -> None:
    """[X12] (Provisional): only a finite positive number judges a hit."""
    samples = [_sample(1000, (10.0, 0.0, 0.0), (10.0, 0.0, 0.0))]

    report = hit_report(
        samples,
        TARGET,
        1000,
        1000,
        1000,
        target_radius_m=radius,  # type: ignore[arg-type]
    )

    assert report["target_radius_m"] is None
    assert report["hit"] is None
    assert report["hit_t_ms"] is None
    assert report["hit_minus_commit_ms"] is None
    assert report["hit_in_pass"] is None


def test_x12_hit_without_commit_stays_judged_but_pass_membership_is_null() -> None:
    """[X12] (Provisional): a missing commit does not suppress the hit itself."""
    samples = [
        _sample(1000, (9.8, 0.0, 0.0), (10.0, 0.0, 0.0)),
        _sample(2000, (11.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
    ]

    report = hit_report(
        samples,
        TARGET,
        1000,
        None,
        2000,
        target_radius_m=0.5,
    )

    assert report["hit"] is True
    assert report["hit_t_ms"] == 1000
    assert report["hit_minus_commit_ms"] is None
    assert report["hit_in_pass"] is None


def test_x12_moving_target_uses_its_position_in_each_sample() -> None:
    """[X12] (Provisional): a moving target is tested where it is at that time."""
    samples = [
        _sample(1000, (0.0, 0.0, 0.0), (0.0, 5.0, 0.0)),
        _sample(2000, (5.0, 0.0, 0.0), (5.0, 0.0, 0.0)),
        _sample(3000, (10.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
    ]

    report = hit_report(
        samples,
        TARGET,
        1000,
        2000,
        3000,
        target_radius_m=0.5,
    )

    assert report["hit"] is True
    assert report["hit_t_ms"] == 2000
    assert report["hit_minus_commit_ms"] == 0
    assert report["hit_in_pass"] is True


def _row_with_reports(
    tmp_path: Path,
    seed: int,
    pass_doc: dict[str, object],
    hit_doc: dict[str, object] | None,
) -> RunRow:
    out_dir = tmp_path / "runs" / str(seed)
    out_dir.mkdir(parents=True)
    (out_dir / "pass.json").write_text(
        json.dumps(pass_doc, sort_keys=True),
        encoding="utf-8",
    )
    if hit_doc is not None:
        (out_dir / "hit.json").write_text(
            json.dumps(hit_doc, sort_keys=True),
            encoding="utf-8",
        )
    task = SimpleNamespace(
        case=SimpleNamespace(name="nominal", values={}, camera_timing=None),
        scenario="S2",
        seed=seed,
        spec=SimpleNamespace(out_dir=out_dir),
    )
    result = SimpleNamespace(
        scorecard={
            "metrics": {"commit_plane_miss": {"miss_m": None}},
            "passed": True,
            "final_state": "COMPLETE",
        },
        end_reason=END_LANDED,
        replay_ok=True,
    )
    return _row_from_result(task, result)


def test_x12_sweep_summarizes_hits_without_changing_results_csv(
    tmp_path: Path,
) -> None:
    """[X12] (Provisional): hit true, false and missing have separate counts."""
    plan = load_plan(PLAN_PATH)
    base_doc = {
        "range_at_commit_m": 0.5,
        "along_at_commit_m": 0.4,
        "closest_run_m": 0.2,
        "closest_minus_commit_ms": 100,
    }
    rows = [
        _row_with_reports(
            tmp_path,
            1,
            base_doc,
            {
                "hit": True,
                "hit_in_pass": True,
            },
        ),
        _row_with_reports(
            tmp_path,
            2,
            base_doc,
            {
                "hit": False,
                "hit_in_pass": False,
            },
        ),
        _row_with_reports(
            tmp_path,
            3,
            base_doc,
            {"hit": None, "hit_in_pass": None},
        ),
        _row_with_reports(tmp_path, 4, base_doc, None),
    ]

    assert [row.hit for row in rows] == [True, False, None, None]
    csv_path = tmp_path / "results.csv"
    write_results_csv(csv_path, plan, rows)
    with csv_path.open(encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        table = list(reader)
    assert reader.fieldnames is not None
    assert reader.fieldnames[-4:] == [
        "range_at_commit_m",
        "along_at_commit_m",
        "closest_run_m",
        "closest_minus_commit_ms",
    ]
    assert "hit" not in reader.fieldnames
    assert "hit_minus_commit_ms" not in reader.fieldnames
    assert "hit_in_pass" not in reader.fieldnames
    assert [row["closest_minus_commit_ms"] for row in table] == [
        "100",
        "100",
        "100",
        "100",
    ]

    summary = write_summary(tmp_path / "summary.json", plan, rows)
    for stats in (summary["cases"]["nominal"]["S2"], summary["overall"]):
        assert stats["hits"] == 1
        assert stats["hits_in_pass"] == 1
        assert stats["hit_unknown"] == 2

    plain_csv = tmp_path / "plain.csv"
    write_results_csv(
        plain_csv,
        plan,
        [RunRow(case="nominal", scenario="S2", seed=4)],
    )
    with plain_csv.open(encoding="utf-8", newline="") as fh:
        plain_header = csv.DictReader(fh).fieldnames
    assert plain_header is not None
    assert plain_header[-4:] != [
        "range_at_commit_m",
        "along_at_commit_m",
        "closest_run_m",
        "closest_minus_commit_ms",
    ]


def test_x12_write_hit_takes_radius_from_scene_target(tmp_path: Path) -> None:
    """[X12] (Provisional): hit.json uses half the smaller target dimension."""
    loop = SimpleNamespace(
        world=SimpleNamespace(
            target="balloon",
            scene=(
                SimpleNamespace(name="other", width_m=4.0, height_m=4.0),
                SimpleNamespace(name="balloon", width_m=1.6, height_m=0.8),
            ),
        ),
        truth_samples=[_sample(1000, (10.0, 0.0, 0.0), (10.0, 0.0, 0.0))],
        spec=SimpleNamespace(out_dir=tmp_path),
    )

    assert target_radius_m(loop.world) == pytest.approx(0.4)

    FullsimLoop._write_hit(
        loop,  # type: ignore[arg-type]
        SimpleNamespace(recording=tmp_path / "missing.jsonl"),
    )

    report = json.loads((tmp_path / "hit.json").read_text(encoding="utf-8"))
    assert list(report) == sorted(report)
    assert report["target"] == "balloon"
    assert report["target_radius_m"] == pytest.approx(0.4)
    assert report["hit"] is None
    assert not (tmp_path / "pass.json").exists()

    loop.world.scene = (SimpleNamespace(name="balloon", width_m=1.6),)
    FullsimLoop._write_hit(
        loop,  # type: ignore[arg-type]
        SimpleNamespace(recording=tmp_path / "missing.jsonl"),
    )
    report = json.loads((tmp_path / "hit.json").read_text(encoding="utf-8"))
    assert report["target_radius_m"] is None
    assert target_radius_m(object()) is None
