"""B series: the trackpad thrust logger, ``deploy/bench/trackpad_scale.py`` (decision
SIM-D4; findings SIM-F9 to SIM-F11 in DRONE_CONTRACTS_D0.md §11.7).

Fast tier, no trackpad and no FC. The made-up trace is a rig at rest, a motor run and
rest again, as the pad's samples would be. The tool must find the run's rise above the
run's own tare, turn it into grams through the reference mass, and build the one command
it may send to an FC: a motor test in percent, one motor, with a time limit.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import pytest

TOOL = Path(__file__).resolve().parents[2] / "deploy" / "bench" / "trackpad_scale.py"


@pytest.fixture(scope="module")
def tool() -> ModuleType:
    spec = importlib.util.spec_from_file_location("trackpad_scale", TOOL)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def trace(tool: ModuleType, tare: float, rise: float) -> list:
    """100 Hz: 0.5 s at rest, 0.3 s of ramp, 3.7 s held, 1.5 s at rest. A +-0.5 ripple."""
    out = []
    for i in range(600):
        t = i / 100.0
        if t < 0.5 or t >= 4.5:
            level = 0.0
        elif t < 0.8:
            level = rise * (t - 0.5) / 0.3
        else:
            level = rise
        out.append(tool.Sample(t, 1, tare + level + (0.5 if i % 2 else -0.5)))
    return out


def test_b_run_rise_is_measured_from_its_own_tare(tool: ModuleType) -> None:
    # The tare of the run is 62, not the session's first tare: a slow drift of the pad
    # does not enter the thrust.
    p = tool.plateau(trace(tool, tare=62.0, rise=180.0), tool.REST_S, "down")
    assert p["tare"] == pytest.approx(62.0, abs=0.6)
    assert p["rise"] == pytest.approx(180.0, abs=1.0)
    assert 3.4 < p["held_s"] < 4.1
    # A lift (the reading falls) reads the same with the other direction.
    lifted = tool.plateau(trace(tool, tare=400.0, rise=-180.0), tool.REST_S, "up")
    assert lifted["rise"] == pytest.approx(180.0, abs=1.0)


def test_b_reference_mass_gives_grams_at_the_motor(tool: ModuleType) -> None:
    # 500 g at the motor reads 62.5 on the pad (a lever of 8 to 1): 180 then is 1440 g.
    assert tool.grams(180.0, ref_rise=62.5, ref_g=500.0) == pytest.approx(1440.0)
    assert tool.grams(180.0, None, None) == 180.0
    with pytest.raises(tool.ScaleError):
        tool.grams(180.0, ref_rise=-3.0, ref_g=500.0)


def test_b_no_touch_is_an_error_not_a_zero(tool: ModuleType) -> None:
    with pytest.raises(tool.ScaleError, match="only under a touch"):
        tool.still_value([])


def test_b_the_only_fc_command_is_a_limited_motor_test(tool: ModuleType) -> None:
    # MAV_CMD_DO_MOTOR_TEST: motor 3 of the test order, throttle type 0 (percent), 40 %,
    # 4 s, one motor. The FC ends the run at the time limit by itself.
    assert tool.MAV_CMD_DO_MOTOR_TEST == 209
    assert tool.motor_test_fields("C", 40.0, 4.0) == (3.0, 0.0, 40.0, 4.0, 1.0, 0.0, 0.0)
    for bad in (("E", 40.0, 4.0), ("A", 101.0, 4.0), ("A", 40.0, tool.MAX_RUN_S + 0.1),
                ("A", 40.0, 0.0)):
        with pytest.raises(tool.ScaleError):
            tool.motor_test_fields(*bad)
