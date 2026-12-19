"""B series: the thrust-test reduction, ``deploy/bench/thrust_curve.py`` (contract [S12];
findings SIM-F4 and SIM-F5 in DRONE_CONTRACTS_D0.md §11.7).

The tool turns hand-written scale readings into the two numbers the frame file and the
FC baseline hold for the motors: the thrust at full command and the curve exponent
(``propExpo``, ``MOT_THST_EXPO``). The fixture is a made-up test whose header gives the
curve it was made from, in whole grams as a scale shows them. The tool must give that
curve back, per motor and for all motors, with ``MOT_SPIN_MIN`` and ``MOT_SPIN_MAX`` read
from the FC baseline file. It talks to no hardware.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest

V2 = Path(__file__).resolve().parents[2]
TOOL = V2 / "deploy" / "bench" / "thrust_curve.py"
FIXTURE = Path(__file__).resolve().parent / "fixtures" / "b_thrust_readings.csv"

# From the fixture's header.
T_MAX_G = {"A": 1400.0, "B": 1380.0, "C": 1420.0, "D": 1400.0}
EXPO = 0.60


@pytest.fixture(scope="module")
def tool() -> ModuleType:
    spec = importlib.util.spec_from_file_location("thrust_curve", TOOL)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_b_fixture_curve_comes_back(tool: ModuleType, tmp_path: Path, capsys) -> None:
    out = tmp_path / "thrust.json"
    assert tool.main([str(FIXTURE), "--json", str(out)]) == 0
    result = json.loads(out.read_text(encoding="utf-8"))
    # The command range is the baseline's, not a number of the tool.
    assert (result["spin_min"], result["spin_max"]) == (0.15, 0.95)
    for motor, t_max in T_MAX_G.items():
        fit = result["per_motor"][motor]
        assert fit["t_max_g"] == pytest.approx(t_max, abs=2.0)
        assert fit["expo"] == pytest.approx(EXPO, abs=0.01)
        assert fit["rms_g"] < 1.0
    assert result["all"]["t_max_g"] == pytest.approx(1400.0, abs=2.0)
    assert result["all"]["expo"] == pytest.approx(EXPO, abs=0.01)
    assert "set nothing" in capsys.readouterr().out


def test_b_direction_is_not_guessed(tool: ModuleType, capsys) -> None:
    # The fixture's thrust pushes on the scale. Read as a lift it has no thrust: an error,
    # not a curve with the sign turned.
    assert tool.main([str(FIXTURE), "--direction", "up"]) == 2
    assert "direction" in capsys.readouterr().err


def test_b_a_motor_without_a_tare_is_refused(tool: ModuleType, tmp_path: Path, capsys) -> None:
    rows = [
        ln for ln in FIXTURE.read_text(encoding="utf-8").splitlines() if not ln.startswith("B,0,")
    ]
    cut = tmp_path / "no_tare.csv"
    cut.write_text("\n".join(rows) + "\n", encoding="utf-8")
    assert tool.main([str(cut)]) == 2
    assert "motor B: no tare row" in capsys.readouterr().err


def test_b_a_test_that_stops_early_says_so(tool: ModuleType, tmp_path: Path, capsys) -> None:
    # A run that stops at 60 % still gives a fit; the report says that t_max is an extension.
    rows = []
    for ln in FIXTURE.read_text(encoding="utf-8").splitlines():
        parts = ln.split(",")
        if ln.startswith(("#", "motor")) or float(parts[1]) <= 60:
            rows.append(ln)
    cut = tmp_path / "to_60.csv"
    cut.write_text("\n".join(rows) + "\n", encoding="utf-8")
    assert tool.main([str(cut)]) == 0
    assert "highest reading at 60.0 %" in capsys.readouterr().out
