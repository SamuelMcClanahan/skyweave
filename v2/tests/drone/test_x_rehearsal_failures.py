"""[X17] Offline failure cases for the process rehearsal report."""

from pathlib import Path

import pytest

from skyweave2.drone.fullsim.rehearsal import recording_summary, rehearsal_report, replay_check

from .test_x_fullsim_rehearsal import _flight_log


def test_x17_no_truth_leaves_the_touch_unknown_and_fails() -> None:
    """[X17], [C1]: mission events alone cannot establish a hit in S2."""
    report = rehearsal_report(_flight_log(truth=[], truth_rx_board_ms=[]))

    assert report["pass"]["board_ms"]["commit"] is not None
    assert report["pass"]["sim_ms"]["commit"] is None
    assert report["hit_in_pass"] is None and report["closest_run_m"] is None
    assert report["passed"] is False
    (problem,) = report["problems"]
    assert "no hit in the pass" in problem and "closest unknown" in problem


@pytest.mark.parametrize(
    ("status", "early", "reason"),
    [(0, True, "exited by itself"), (None, False, "exit status after SIGTERM")],
)
def test_x17_only_a_confirmed_zero_exit_after_sigterm_is_clean(
    status: int | None, early: bool, reason: str
) -> None:
    """[X17]: an early zero exit or absent exit status is not a clean shutdown."""
    report = rehearsal_report(_flight_log(companion_exit=status, companion_exited_early=early))

    assert report["passed"] is False
    (problem,) = report["problems"]
    assert reason in problem


def test_x17_missing_recording_reports_both_failures(tmp_path: Path) -> None:
    """[X17], [R3]: a missing recording fails both completeness and replay."""
    path = tmp_path / "flight.jsonl"
    exact, mismatch = replay_check(path)
    report = rehearsal_report(
        _flight_log(recording=recording_summary(path), replay_exact=exact, replay_mismatch=mismatch)
    )

    assert report["passed"] is False
    assert report["recording"]["complete"] is False
    assert report["replay"]["exact"] is False and report["replay"]["mismatch"]
    assert any("recording is not complete" in p for p in report["problems"])
    assert any("does not replay exactly" in p for p in report["problems"])
