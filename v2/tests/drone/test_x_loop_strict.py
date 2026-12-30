"""[X12] Provisional: loop exit status without a flight."""

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from skyweave2.drone import sitl
from skyweave2.drone.fullsim import loop
from skyweave2.drone.fullsim.__main__ import main
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.sitl_loop import RunSpec


@pytest.mark.parametrize(
    ("end_reason", "replay_ok", "passed", "default_status", "strict_status"),
    [
        (END_LANDED, True, False, 0, 1),
        (END_LANDED, True, True, 0, 0),
        (END_LANDED, False, True, 1, 1),
        ("timeout", True, True, 1, 1),
    ],
)
def test_loop_strict_exit_status(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    end_reason: str,
    replay_ok: bool,
    passed: bool,
    default_status: int,
    strict_status: int,
) -> None:
    """[X12] Strict adds the scorecard requirement without changing the report."""
    paths = sitl.SitlPaths(binary=tmp_path / "arducopter", parm=tmp_path / "copter.parm")

    def fake_run(spec: RunSpec, plant: loop.PlantSpec) -> SimpleNamespace:
        spec.out_dir.mkdir(parents=True, exist_ok=True)
        (spec.out_dir / "plant.json").write_text("{}", encoding="utf-8")
        return SimpleNamespace(
            spec=spec,
            end_reason=end_reason,
            replay_ok=replay_ok,
            scorecard={"passed": passed, "final_state": "LAND", "checks": []},
        )

    monkeypatch.setattr(sitl, "ensure_sitl", lambda: paths)
    monkeypatch.setattr(loop, "run_fullsim", fake_run)
    args = ["loop", "--seed", "1", "--out", str(tmp_path)]
    assert main(args) == default_status
    report = json.loads(capsys.readouterr().out)
    assert report["passed"] is passed
    assert main([*args, "--strict"]) == strict_status
    assert json.loads(capsys.readouterr().out) == report
