"""F series: the transmitter side of the two-stage emergency stop (decision B-D13,
DRONE_CONTRACTS_D0.md §11.4; findings B-F75 to B-F82, and B-F87 to B-F89 after the
review; decision B-D16, a start with the arm switch high, and B-D17, the pilot's rules,
findings B-F93 and B-F94). One momentary button, pressed two times: press 1 lands the
vehicle (stage 1, RC channel 7), press 2 stops the motors (stage 2, RC channel 5). The FC
side is B-D12 and B-D10.

Four things live in four places, and this file ties them:

- ``deploy/radio/channel_contract.yaml``: what any transmitter must send.
- ``deploy/fc/skyweave_cone_x.param``: what the FC does with each channel. The companion's
  approve switch is ``LinkConfig`` ([F7]).
- ``deploy/radio/estop_reference.py``: our model of the press logic. It is not EdgeTX and
  it runs on no transmitter. Its series are the fixture ``f_radio_estop_sequences.json``.
- ``deploy/radio/pocket/``: the EdgeTX model file for the RadioMaster Pocket. It was not
  loaded on a radio and not run in the EdgeTX simulator. These tests check its key names,
  its enum spellings and its wiring against the contract. They cannot show what a radio
  does with it: that is the bench procedure of ``deploy/radio/README.md``.

Fast tier only. Nothing here is Measured.
"""

from __future__ import annotations

import copy
import importlib.util
import json
import re
import sys
from dataclasses import replace
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest
import yaml

from skyweave2.drone.vehicle_state import LinkConfig

DEPLOY_DIR = Path(__file__).resolve().parents[2] / "deploy"
FC_DIR = DEPLOY_DIR / "fc"
RADIO_DIR = DEPLOY_DIR / "radio"
POCKET_DIR = RADIO_DIR / "pocket"
BASELINE = FC_DIR / "skyweave_cone_x.param"
FIXTURE = Path(__file__).resolve().parent / "fixtures" / "f_radio_estop_sequences.json"


def _load(name: str, path: Path) -> ModuleType:
    """A script beside a deploy file, not a package module."""
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # dataclasses look the module up while it loads
    spec.loader.exec_module(module)
    return module


ref = _load("radio_estop_reference", RADIO_DIR / "estop_reference.py")
check_params = _load("fc_check_params", FC_DIR / "check_params.py")

CONTRACT: dict[str, Any] = ref.load_contract()
STOP = CONTRACT["stop_logic"]
US = CONTRACT["values_us"]
LOW, CENTRE, HIGH = US["low"], US["centre"], US["high"]
STEP_MS = round(STOP["step_s"] * 1000)
TICK_MS = round(STOP["tick_s"] * 1000)
LOCKOUT_MS = round(STOP["stage_2_lockout_s"] * 1000)
HOLD_MS = round(STOP["stage_2_hold_s"] * 1000)
RELEASE_MS = round(STOP["stage_2_release_min_s"] * 1000)
RESET_MS = round(STOP["reset_hold_s"] * 1000)
SAVE_MS = round(STOP["latch_save_delay_s"] * 1000)
STAGE_1_MAX_MS = round(STOP["stage_1_latency_max_s"] * 1000)
STAGE_2_MAX_MS = round(STOP["stage_2_latency_max_s"] * 1000)

FLY = ref.FLY
GROUND = ref.GROUND


def _baseline() -> dict[str, float]:
    return check_params.parse_param_file(BASELINE)


# ---------------------------------------------------------------------------
# 1. The contract against the FC parameter file and the companion
# ---------------------------------------------------------------------------


def channel_plan_problems(
    contract: dict[str, Any], params: dict[str, float], link: LinkConfig
) -> list[str]:
    """Why the FC or the companion would not do what the contract says for a channel.

    Each line starts with ``channel N``. An empty list means that the three agree."""
    problems: list[str] = []
    us, tol, thr = contract["values_us"], contract["tolerance_us"], contract["thresholds_us"]
    for number in (5, 7, 8):
        ch = contract["channels"][number]
        got = params.get(ch["fc_param"])
        if got != ch["fc_value"]:
            problems.append(
                f"channel {number}: {ch['fc_param']} is {got}, the contract says {ch['fc_value']}"
            )
        # A two-position channel must be clear of the FC's option thresholds.
        if not us["low"] + tol["low"] < thr["fc_switch_low_below"]:
            problems.append(f"channel {number}: a low value can reach the FC's low threshold")
        if not us["high"] - tol["high"] > thr["fc_switch_high_above"]:
            problems.append(f"channel {number}: a high value can reach the FC's high threshold")
    mode = contract["channels"][6]
    if params.get(mode["fc_param"]) != mode["fc_value"]:
        problems.append(
            f"channel 6: {mode['fc_param']} is {params.get(mode['fc_param'])}, "
            f"the contract says {mode['fc_value']}"
        )
    if params.get("RC6_OPTION") != 0:
        problems.append(f"channel 6: RC6_OPTION is {params.get('RC6_OPTION')}, expected 0")
    for position, want_mode in mode["states"].items():
        for value in (us[position] - tol[position], us[position], us[position] + tol[position]):
            slot = check_params._flight_mode_slot(value)
            got_mode = params.get(f"FLTMODE{slot}")
            if got_mode != want_mode:
                problems.append(
                    f"channel 6: {position} at {value} us is slot {slot}, mode {got_mode}; "
                    f"the contract says mode {want_mode}"
                )
    approve = contract["channels"][8]["companion"]
    if getattr(link, approve["field_channel"]) != 8:
        problems.append(
            f"channel 8: the companion reads channel {getattr(link, approve['field_channel'])}"
        )
    threshold = getattr(link, approve["field_threshold"])
    if not us["low"] + tol["low"] < threshold <= us["high"] - tol["high"]:
        problems.append(f"channel 8: the companion's threshold {threshold} us is not between")
    if not link.approve_pwm_valid_min <= us["low"] - tol["low"]:
        problems.append("channel 8: a low value can be below the companion's valid range")
    if not us["high"] + tol["high"] <= link.approve_pwm_valid_max:
        problems.append("channel 8: a high value can be above the companion's valid range")
    arm_bit = thr["elrs_arm_bit_above"]
    if not us["low"] + tol["low"] < arm_bit < us["high"] - tol["high"]:
        problems.append("channel 5: a value can cross the ExpressLRS arm bit")
    return problems


def _not_channel_7(problems: list[str]) -> list[str]:
    return [p for p in problems if not p.startswith("channel 7:")]


def test_bd13_contract_matches_the_fc_baseline_and_the_companion() -> None:
    """B-D13, B-D10, [F7]: channel 5 is option 165, channel 6 is the mode channel with
    ALT_HOLD / GUIDED / RTL at low / centre / high, channel 8 has no FC function and is
    the companion's approve channel. The channel 7 line has its own test below."""
    problems = channel_plan_problems(CONTRACT, _baseline(), LinkConfig())
    assert _not_channel_7(problems) == []


def test_bd13_channel_7_is_the_land_switch_in_the_fc_baseline() -> None:
    """B-D13, B-D12: the FC file gives channel 7 the option the contract names (18, LAND)."""
    problems = channel_plan_problems(CONTRACT, _baseline(), LinkConfig())
    assert [p for p in problems if p.startswith("channel 7:")] == []


@pytest.mark.parametrize(
    ("name", "value", "holds"),
    [
        ("RC7_OPTION", 18, True),  # the baseline value (B-D12)
        ("RC7_OPTION", 0, False),  # the value before B-D12
        ("RC7_OPTION", 31, False),  # Motor Emergency Stop: the stop of before B-D10
        ("RC5_OPTION", 153, False),  # ArmDisarm: arms, but does not stop the motors in the air
        ("RC5_OPTION", 0, False),
        ("RC8_OPTION", 18, False),  # an FC function on the approve channel
        ("RC6_OPTION", 18, False),  # a second function on the mode channel
        ("FLTMODE_CH", 5, False),  # the SITL default; channel 5 is the arm switch here
        ("FLTMODE4", 2, False),  # centre would be ALT_HOLD
        ("FLTMODE1", 4, False),  # low would be GUIDED
        ("FLTMODE6", 9, False),  # high would be LAND, not RTL
        ("FLTMODE2", 6, True),  # slot 2 is not a position of a 3-position switch
    ],
)
def test_bd13_fc_check_discriminates(name: str, value: float, holds: bool) -> None:
    """B-D13: the tie fails for each FC line that gives a channel a different job."""
    params = dict(_baseline())
    params["RC7_OPTION"] = 18.0  # the merged file; the line under test may change it again
    params[name] = float(value)
    assert (channel_plan_problems(CONTRACT, params, LinkConfig()) == []) is holds


@pytest.mark.parametrize(
    ("path", "value", "holds"),
    [
        (("tolerance_us", "centre"), 8, True),
        (("tolerance_us", "centre"), 10, False),  # 1490 us is slot 3: ALT_HOLD, not GUIDED
        (("tolerance_us", "high"), 200, False),  # 1800 us is not high for the FC
        (("values_us", "centre"), 1700, False),  # slot 5 is RTL
        (("channels", 7, "fc_value"), 31, False),
        (("channels", 6, "states", "centre"), 5, False),  # LOITER is not what the FC flies
        (("thresholds_us", "elrs_arm_bit_above"), 1990, False),
    ],
)
def test_bd13_contract_check_discriminates(path: tuple[Any, ...], value: int, holds: bool) -> None:
    """B-D13: the tie works from the contract side too."""
    contract = copy.deepcopy(CONTRACT)
    node = contract
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = value
    params = dict(_baseline())
    params["RC7_OPTION"] = 18.0
    assert (channel_plan_problems(contract, params, LinkConfig()) == []) is holds


@pytest.mark.parametrize(
    ("link", "holds"),
    [
        (LinkConfig(), True),
        (LinkConfig(approve_channel=7), False),  # the companion would read the LAND channel
        (LinkConfig(approve_pwm_high=1971), False),  # 1970 us would be no approve
        (LinkConfig(approve_pwm_high=1030, approve_pwm_valid_min=800), False),  # low approves
        (LinkConfig(approve_pwm_valid_min=975), False),  # 970 us would be an invalid sample
    ],
)
def test_bd13_companion_check_discriminates(link: LinkConfig, holds: bool) -> None:
    """B-D13, [F7]: the tie fails when the companion reads a different channel or cannot
    tell the contract's low from its high."""
    params = dict(_baseline())
    params["RC7_OPTION"] = 18.0
    assert (channel_plan_problems(CONTRACT, params, link) == []) is holds


@pytest.mark.parametrize(
    ("disarm_delay_s", "holds"), [(10.0, True), (10.9, True), (11.0, False), (20.0, False)]
)
def test_bd13_reset_time_is_above_the_fc_disarm_time(disarm_delay_s: float, holds: bool) -> None:
    """B-D13, B-D10: a latch clears only after the FC has disarmed. The FC disarms half of
    ``DISARM_DELAY`` after a motor stop (B-F46). The baseline's own value must hold, and
    a longer ``DISARM_DELAY`` must fail until the reset time follows (10.9 / 11.0 pin the
    margin against the contract's 6 s)."""
    assert _baseline()["DISARM_DELAY"] == 10.0
    floor_s = disarm_delay_s / 2 + CONTRACT["reset_margin_over_fc_disarm_s"]
    assert (STOP["reset_hold_s"] > floor_s) is holds


# ---------------------------------------------------------------------------
# 2. The reference model of the press logic
# ---------------------------------------------------------------------------


def _trace(
    events: tuple[Any, ...],
    end_ms: int,
    start: Any = FLY,
    saved=(False, False),
    power_on: bool = False,
    contract: dict[str, Any] = CONTRACT,
):
    """``power_on`` False: the series begins after a normal start (the arm switch was low
    before t = 0). True: t = 0 is a start of the transmitter (B-D16)."""
    seq = ref.Sequence("test", "", end_ms, tuple(events), start, saved, not power_on)
    return ref.trace(seq, contract)


def _press(t_ms: int, held_ms: int) -> tuple[Any, Any]:
    return (t_ms, {"button": True}), (t_ms + held_ms, {"button": False})


def _frame_at(trace: list[Any], t_ms: int) -> Any:
    return trace[t_ms // STEP_MS][2]


def _first(trace: list[Any], predicate: Any) -> int | None:
    return next((t for t, _, f in trace if f is not None and predicate(f)), None)


def test_bd13_idle_sends_the_switches_and_nothing_else() -> None:
    """B-D13: with no press, channel 5 is the arm switch, channel 6 is the mode switch and
    channel 7 is low."""
    events = ((1000, {"arm_high": False}), (2000, {"arm_high": True, "mode": "high"}))
    trace = _trace(events, 3000)
    for t_ms, controls, frame in trace:
        assert frame.ch5 == (HIGH if controls.arm_high else LOW), t_ms
        assert frame.ch6 == US[controls.mode], t_ms
        assert (frame.ch7, frame.stage_1, frame.stage_2, frame.announce) == (LOW, False, False, "")


@pytest.mark.parametrize("held_ms", [20, 30, 100, 500, 3000])
@pytest.mark.parametrize("phase_ms", range(0, TICK_MS, STEP_MS))
def test_bd13_press_1_latches_stage_1(held_ms: int, phase_ms: int) -> None:
    """B-D13: a press of any length, at any moment of the logic tick, latches stage 1.
    Channel 7 goes high with the press and never goes low again. The latch is set within
    ``stage_1_latency_max_s``. Channel 5 stays high: the vehicle lands, it does not fall."""
    assert held_ms >= round(STOP["press_min_s"] * 1000)
    t0 = 2000 + phase_ms
    trace = _trace(_press(t0, held_ms), 8000)
    assert _first(trace, lambda f: f.ch7 == HIGH) == t0
    assert all(f.ch7 == HIGH for t, _, f in trace if t >= t0)
    latched = _first(trace, lambda f: f.stage_1)
    assert latched is not None and latched - t0 <= STAGE_1_MAX_MS
    assert all(f.ch5 == HIGH and not f.stage_2 for _, _, f in trace)
    assert _frame_at(trace, 8000).announce == "landing"


@pytest.mark.parametrize(
    "events",
    [
        (*_press(2000, 100), *_press(2200, 100)),  # a double tap
        (*_press(2000, 60), *_press(2100, 60), *_press(2200, 60), *_press(2300, 60)),  # bounce
        (*_press(2000, 100), *_press(2300, 100), *_press(4500, 100), *_press(4700, 100)),  # taps
        _press(2000, 6000),  # the first press stays down
        (*_press(2000, 100), *_press(2400, 1200)),  # a held press that ends inside the lockout
        (*_press(2000, 100), *_press(3000, 4000)),  # a held press that began inside the lockout
        (*_press(2000, 100), *_press(5000, 300)),  # a second press that is too short
    ],
    ids=["double_tap", "bounce", "taps_later", "held", "early_hold", "across_lockout", "short"],
)
def test_bd13_no_fall_from_taps_or_a_held_button(events: tuple[Any, ...]) -> None:
    """B-D13: a panic double tap, switch bounce, a button that stays down and a second
    press that is too early or too short all give stage 1 only. Channel 5 never moves."""
    trace = _trace(events, 12000)
    assert _frame_at(trace, 12000).stage_1
    assert all(f.ch5 == HIGH and not f.stage_2 for _, _, f in trace)


@pytest.mark.parametrize("phase_ms", range(0, TICK_MS, STEP_MS))
def test_bd13_press_2_latches_stage_2(phase_ms: int) -> None:
    """B-D13: after the lockout, a new press held for the hold time puts channel 5 low
    within ``stage_2_latency_max_s`` of its start, and never sooner than the hold time.
    Channel 5 stays low after the release and channel 7 stays high."""
    t2 = 6000 + phase_ms
    trace = _trace((*_press(2000, 200), *_press(t2, 1000)), 10000)
    low = _first(trace, lambda f: f.ch5 == LOW)
    assert low is not None and HOLD_MS <= low - t2 <= STAGE_2_MAX_MS
    assert all(f.ch5 == LOW and f.ch7 == HIGH for t, _, f in trace if t >= low)
    assert _frame_at(trace, 10000).announce == "motor_off"


@pytest.mark.parametrize(
    ("held_ms", "stage_2"),
    [(HOLD_MS - 100, False), (HOLD_MS + 200, True)],  # between the two the tick phase decides
)
def test_bd13_hold_time_of_press_2(held_ms: int, stage_2: bool) -> None:
    """B-D13: the hold time is load-bearing. 0.1 s less never gives stage 2 and 0.2 s more
    always does, at every phase of the tick."""
    for phase_ms in range(0, TICK_MS, STEP_MS):
        trace = _trace((*_press(2000, 200), *_press(6000 + phase_ms, held_ms)), 9000)
        assert _frame_at(trace, 9000).stage_2 is stage_2, phase_ms


@pytest.mark.parametrize(
    ("start_after_ms", "stage_2"),
    [(LOCKOUT_MS - HOLD_MS - 300, False), (LOCKOUT_MS - HOLD_MS + 300, True)],
)
def test_bd13_lockout_after_press_1(start_after_ms: int, stage_2: bool) -> None:
    """B-D13: the lockout is load-bearing. A second press whose hold time ends 0.3 s
    before the lockout gives nothing, even when it stays down. One that ends 0.3 s after
    it gives stage 2."""
    for phase_ms in range(0, TICK_MS, STEP_MS):
        t1 = 2000 + phase_ms
        trace = _trace((*_press(t1, 100), *_press(t1 + start_after_ms, 3000)), 9000)
        assert _frame_at(trace, 9000).stage_2 is stage_2, phase_ms


PHASES_MS = range(0, TICK_MS, STEP_MS)


def _taps(t_ms: int, down_ms: int, up_ms: int, until_ms: int) -> list[Any]:
    """Taps of ``down_ms`` with releases of ``up_ms``, from ``t_ms`` on. The last tap
    starts before ``until_ms``."""
    events: list[Any] = []
    while t_ms < until_ms:
        events += _press(t_ms, down_ms)
        t_ms += down_ms + up_ms
    return events


def _squeeze(t_ms: int, held_ms: int, break_after_ms: int, break_ms: int) -> list[Any]:
    """One press of ``held_ms`` with one contact break in it."""
    again_ms = break_after_ms + break_ms
    return [*_press(t_ms, break_after_ms), *_press(t_ms + again_ms, held_ms - again_ms)]


def _stage_1_only(events: list[Any], end_ms: int) -> bool:
    """Stage 1 is latched at the end, and channel 5 never moved."""
    trace = _trace(tuple(events), end_ms)
    return _frame_at(trace, end_ms).stage_1 and all(
        f.ch5 == HIGH and not f.stage_2 for _, _, f in trace
    )


@pytest.mark.parametrize("break_ms", [30, 100])
@pytest.mark.parametrize(
    "break_after_ms", [LOCKOUT_MS - 400, LOCKOUT_MS + 1000], ids=["in_lockout", "after_lockout"]
)
def test_bf87_no_fall_from_one_squeeze_with_a_contact_break(
    break_after_ms: int, break_ms: int
) -> None:
    """B-F87, B-D13: the first press is held for 6 s, and the contact opens one time for
    30 or 100 ms, inside the lockout or after it. That is one press, at every phase of
    the tick. Before B-F87 the break of 100 ms gave stage 2 in 10 of 10 phases."""
    for phase_ms in PHASES_MS:
        events = _squeeze(2000 + phase_ms, 6000, break_after_ms, break_ms)
        assert _stage_1_only(events, 12000), phase_ms


@pytest.mark.parametrize(
    ("down_ms", "up_ms"), [(90, 20), (70, 30), (150, 50), (300, 90), (450, 90)]
)
def test_bf87_no_fall_from_fast_taps_after_the_lockout(down_ms: int, up_ms: int) -> None:
    """B-F87, B-D13: press 1 is a tap. 3 s later the pilot taps fast for 2 s, with
    releases under 0.1 s. No tap is down for the hold time, so there is no stage 2, at
    every phase of the tick. Before B-F87 the taps of 90 ms gave stage 2 in 10 of 10
    phases, and the taps of 150 ms in 5 of 10."""
    for phase_ms in PHASES_MS:
        t1 = 2000 + phase_ms
        events = [*_press(t1, 100), *_taps(t1 + 3000, down_ms, up_ms, t1 + 5000)]
        assert _stage_1_only(events, 12000), phase_ms


@pytest.mark.parametrize("up_ms", [20, 50, 100, 150])
@pytest.mark.parametrize("down_ms", [90, 150])
def test_bf87_no_fall_from_hammering_the_button(down_ms: int, up_ms: int) -> None:
    """B-F87, B-D13: the pilot hammers the button from press 1 until 5 s after it, past
    the lockout. No release is a real release, so all of it is press 1. The last tap is
    then held for 2 s more: still press 1, at every phase of the tick. Before B-F87
    this gave stage 2 in each of the 8 cases (150 / 50 ms: in 5 of 10 phases)."""
    for phase_ms in PHASES_MS:
        t1 = 2000 + phase_ms
        events = _taps(t1, down_ms, up_ms, t1 + 5000)
        assert _stage_1_only(events, 12000), phase_ms
        events[-1] = (events[-1][0] + 2000, {"button": False})
        assert _stage_1_only(events, 14000), phase_ms


@pytest.mark.parametrize(
    ("up_ms", "stage_2"),
    [(RELEASE_MS, False), (RELEASE_MS + 200, True)],  # between the two the tick phase decides
)
def test_bf87_release_time_before_press_2(up_ms: int, stage_2: bool) -> None:
    """B-F87: the release time is load-bearing. Press 1 is held past the lockout. A
    release of ``stage_2_release_min_s`` and a new hold never give stage 2. A release
    that is 0.2 s longer always does, at every phase of the tick."""
    for phase_ms in PHASES_MS:
        t1 = 2000 + phase_ms
        events = (*_press(t1, 3000), *_press(t1 + 3000 + up_ms, 1500))
        assert _frame_at(_trace(events, 10000), 10000).stage_2 is stage_2, phase_ms


@pytest.mark.parametrize("break_ms", [10, 30, 100, RELEASE_MS - 10])
def test_bf87_a_break_restarts_the_hold_and_keeps_the_press(break_ms: int) -> None:
    """B-F87: a valid press 2 whose contact opens after 0.3 s still gives stage 2. The
    hold time starts again at the end of the break: channel 5 goes low within
    ``stage_2_latency_max_s`` of that moment and not sooner than the hold time."""
    for phase_ms in PHASES_MS:
        t2 = 6000 + phase_ms
        trace = _trace((*_press(2000, 200), *_squeeze(t2, 2000, 300, break_ms)), 10000)
        low = _first(trace, lambda f: f.ch5 == LOW)
        assert low is not None, phase_ms
        assert HOLD_MS <= low - (t2 + 300 + break_ms) <= STAGE_2_MAX_MS, phase_ms


def test_bf87_a_used_press_needs_a_real_release() -> None:
    """B-F87, B-D13: a second press reaches its hold time inside the lockout and is used
    up. It stays down past the lockout, and the contact opens for 100 ms: no stage 2,
    at every phase of the tick (before B-F87: stage 2 in 10 of 10). After a real
    release, a new hold gives stage 2."""
    for phase_ms in PHASES_MS:
        t1 = 2000 + phase_ms
        used = [*_press(t1, 100), *_squeeze(t1 + 1000, 4000, 2000, 100)]
        assert _stage_1_only(used, 12000), phase_ms
        again = (*used, *_press(t1 + 5000 + RELEASE_MS + 200, 1000))
        assert _frame_at(_trace(again, 12000), 12000).stage_2, phase_ms


def test_bf87_a_second_press_inside_the_lockout_gives_stage_2_only_with_a_contact_break() -> None:
    """B-F87, second review pass: the result as it is. A second press that starts 1.1 s
    after press 1 and stays down gives nothing with a clean contact: its hold ends
    inside the lockout and the press is used up. With one contact break of 20 ms, 0.4 s
    into that press, the hold starts again and ends after the lockout: stage 2, at every
    phase of the tick, and never sooner than the lockout."""
    for phase_ms in PHASES_MS:
        t1 = 2000 + phase_ms
        clean = [*_press(t1, 100), *_press(t1 + 1100, 4000)]
        assert _stage_1_only(clean, 12000), phase_ms
        broken = (*_press(t1, 100), *_squeeze(t1 + 1100, 4000, 400, 20))
        low = _first(_trace(broken, 12000), lambda f: f.ch5 == LOW)
        assert low is not None, phase_ms
        assert low - t1 >= LOCKOUT_MS, phase_ms


def test_bf87_a_new_press_does_not_outlive_the_reset() -> None:
    """B-F87: a real release in stage 1 makes a new press. The reset on the ground ends
    it with stage 1. In the next flight the pilot hammers the button from press 1 on and
    then holds it: that is press 1 again, with no stage 2."""
    for phase_ms in PHASES_MS:
        t1 = 13000 + phase_ms
        hammer = _taps(t1, 90, 20, t1 + 5000)
        hammer[-1] = (hammer[-1][0] + 2000, {"button": False})
        events = (
            *_press(2000, 100),
            (4000, {"arm_high": False, "throttle_us": 1000}),
            (12000, {"arm_high": True, "throttle_us": 1500}),
            *hammer,
        )
        trace = _trace(events, 22000)
        assert not _frame_at(trace, 12000).stage_1, phase_ms
        assert _frame_at(trace, 22000).stage_1, phase_ms
        assert all(not f.stage_2 for _, _, f in trace), phase_ms


def test_bf87_the_contract_refuses_a_release_time_of_zero() -> None:
    """B-F87: with no release time each contact break would be a new press. The model
    refuses such a contract."""
    contract = copy.deepcopy(CONTRACT)
    contract["stop_logic"]["stage_2_release_min_s"] = 0.0
    with pytest.raises(ValueError):
        ref.Timing.from_contract(contract)


def test_bf89_a_press_in_the_tick_after_the_reset_is_not_latched() -> None:
    """B-F89: the latch keeps one "last value" bit for the input it watches, as the
    EdgeTX sticky switch does. On the first tick after the reset cleared the latch the
    bit still holds the reset's value. A press that starts less than 0.1 s after the
    clear is therefore not latched: channel 7 is high only while the button is down.
    A press that starts 0.1 s after the clear, or later, latches."""
    reset = _trace(_press(2000, 200), 12000, GROUND)
    assert _frame_at(reset, 8000).stage_1
    idle_ms = next(t for t, _, f in reset if t > 2500 and not f.stage_1)
    for after_ms in range(0, 300, STEP_MS):
        t2 = idle_ms + after_ms
        trace = _trace((*_press(2000, 200), *_press(t2, 1000)), t2 + 3000, GROUND)
        assert all(f.ch7 == HIGH for t, _, f in trace if t2 <= t < t2 + 1000), after_ms
        end = _frame_at(trace, t2 + 3000)
        assert end.stage_1 is (after_ms >= TICK_MS), after_ms
        assert end.ch7 == (HIGH if after_ms >= TICK_MS else LOW), after_ms


def test_bd13_the_contract_refuses_a_lockout_that_one_press_could_pass() -> None:
    """B-D13: with a lockout at or below the hold time, one long press would give both
    stages. The model refuses such a contract, and a press pulse shorter than two ticks."""
    for key, value in (("stage_2_lockout_s", 0.5), ("press_pulse_s", 0.1), ("tick_s", 0.015)):
        contract = copy.deepcopy(CONTRACT)
        contract["stop_logic"][key] = value
        with pytest.raises(ValueError):
            ref.Timing.from_contract(contract)


def test_bd13_the_arm_switch_is_a_direct_path_in_every_sequence() -> None:
    """B-D13, B-D10: in every named sequence, at every step, the arm switch low gives
    channel 5 low in that same step, whatever the press logic holds. And channel 5 is high
    only when the arm switch is high and stage 2 is not latched."""
    for seq in ref.SEQUENCES:
        for t_ms, controls, frame in ref.trace(seq, CONTRACT):
            if frame is None:
                continue
            if not controls.arm_high:
                assert frame.ch5 == LOW, (seq.name, t_ms)
            assert (frame.ch5 == HIGH) == (controls.arm_high and not frame.stage_2), seq.name


@pytest.mark.parametrize(
    "change",
    [
        {"mode": "low"},
        {"mode": "high"},
        {"throttle_us": 1000},
        {"throttle_us": 2000},
        {"arm_high": False, "throttle_us": 1500},  # the arm switch with the throttle at centre
    ],
)
def test_bd13_latches_hold_against_every_other_control(change: dict[str, Any]) -> None:
    """B-D13: after stage 2 no other control releases a latch. The arm switch can still
    hold channel 5 low, and it cannot bring it back."""
    events = (*_press(2000, 200), *_press(6000, 1000), (8000, change), (15000, {"arm_high": True}))
    trace = _trace(events, 18000)
    assert all(f.stage_1 and f.stage_2 and f.ch5 == LOW for t, _, f in trace if t >= 7000)


@pytest.mark.parametrize(
    ("missing", "resets"),
    [
        ({}, True),
        ({"arm_high": True}, False),
        ({"throttle_us": 1100}, False),
        ({"button": True}, False),
    ],
    ids=["all_three", "arm_high", "throttle_up", "button_down"],
)
def test_bd13_reset_needs_three_conditions(missing: dict[str, Any], resets: bool) -> None:
    """B-D13: the latches clear only with the arm switch low, the throttle low and the
    button up, all three for the reset time. Then channel 7 is low, and channel 5 follows
    the arm switch again."""
    held = {"arm_high": False, "throttle_us": 1000, "button": False, **missing}
    events = (*_press(2000, 200), *_press(6000, 1000), (8000, held), (20000, {"arm_high": True}))
    trace = _trace(events, 22000)
    end = _frame_at(trace, 22000)
    assert (end.stage_1 or end.stage_2) is not resets
    if resets:
        assert (end.ch5, end.ch7, end.announce) == (HIGH, LOW, "")


@pytest.mark.parametrize(
    ("low_for_ms", "resets"), [(RESET_MS - 300, False), (RESET_MS + 300, True)]
)
def test_bd13_reset_time(low_for_ms: int, resets: bool) -> None:
    """B-D13: the reset time is load-bearing. 0.3 s less keeps both latches."""
    events = (
        *_press(2000, 200),
        *_press(6000, 1000),
        (8000, {"arm_high": False, "throttle_us": 1000}),
        (8000 + low_for_ms, {"throttle_us": 1500}),
    )
    end = _frame_at(_trace(events, 20000), 20000)
    assert (end.stage_1, end.stage_2) == ((False, False) if resets else (True, True))


def test_bd13_power_on_states() -> None:
    """B-D13, B-D16: at power-on channel 5 is the arm switch. It is low with the switch
    low, and the transmitter is idle. It is high from the first frame with the switch high:
    a transmitter that restarts in flight must not stop the motors. Since B-D16 a start
    with the switch high is stage 1: channel 7 is high from the first frame too (before
    B-D16 it was low)."""
    low = _trace((), 1000, GROUND, power_on=True)
    assert all((f.ch5, f.ch7, f.stage_1) == (LOW, LOW, False) for _, _, f in low)
    first = _frame_at(_trace((), 1000, replace(GROUND, arm_high=True), power_on=True), 0)
    assert (first.ch5, first.ch7, first.stage_2) == (HIGH, HIGH, False)


def test_bd13_a_stuck_button_at_power_on_is_stage_1_and_is_reported() -> None:
    """B-D13: a button that is down at power-on latches stage 1. It cannot give stage 2,
    it blocks the reset, and the transmitter reports it after ``button_stuck_warn_s``."""
    trace = _trace((), 15000, replace(GROUND, button=True))
    assert _first(trace, lambda f: f.stage_1) <= STAGE_1_MAX_MS
    assert all(f.ch7 == HIGH and not f.stage_2 for _, _, f in trace)
    assert _frame_at(trace, 15000).stage_1
    warned = _first(trace, lambda f: f.button_stuck)
    assert warned is not None and abs(warned - round(STOP["button_stuck_warn_s"] * 1000)) <= TICK_MS


def test_bd13_saved_latches_come_back_at_power_on() -> None:
    """B-D13: latches that the card holds are set again at power-on: channel 7 high and
    channel 5 low, with the arm switch high too. They clear after the reset time."""
    events = ((1000, {"arm_high": True}), (2000, {"arm_high": False}))
    trace = _trace(events, 12000, GROUND, saved=(True, True))
    assert all(f.ch5 == LOW and f.ch7 == HIGH for t, _, f in trace if t <= 2000 + RESET_MS - 300)
    end = _frame_at(trace, 12000)
    assert (end.stage_1, end.stage_2, end.ch7) == (False, False, LOW)


@pytest.mark.parametrize("arm_high_at_restart", [True, False], ids=["arm_high", "arm_low"])
@pytest.mark.parametrize(
    ("lost_after_ms", "kept"), [(SAVE_MS - 300, False), (SAVE_MS + 300, True)]
)
def test_bd13_restart_keeps_a_latch_that_was_saved(
    lost_after_ms: int, kept: bool, arm_high_at_restart: bool
) -> None:
    """B-D13, B-D16, B-F93: a transmitter that restarts later than ``latch_save_delay_s``
    after press 1 comes back with the latch from the card: channel 7 high. One that
    restarts sooner has no latch on the card. With the arm switch low at the restart it
    comes back with channel 7 LOW. With the arm switch high (a flight) B-D16 latches stage
    1 at the start: channel 7 is high again. In each case the press after the restart is
    the first press since the start: it lands, and it does not stop the motors."""
    t_lost = 2000 + lost_after_ms
    events = (
        *_press(2000, 200),
        (t_lost, {"power": "lost"}),
        (t_lost + 2000, {"arm_high": arm_high_at_restart}),
        (t_lost + 4000, {"power": "on"}),
        *_press(t_lost + 8000, 1000),
    )
    trace = _trace(events, t_lost + 12000)
    assert all(f is None for t, _, f in trace if t_lost <= t < t_lost + 4000)
    back = _frame_at(trace, t_lost + 4000)
    assert back.stage_1 is kept  # the card, before the first tick after the start
    assert back.ch7 == (HIGH if kept or arm_high_at_restart else LOW)
    end = _frame_at(trace, t_lost + 12000)
    assert end.stage_1 and not end.stage_2


@pytest.mark.parametrize(
    ("press_after_ms", "stale"), [(SAVE_MS - 300, True), (SAVE_MS + 300, False)]
)
def test_bf89_the_card_can_hold_the_state_of_before_the_reset(
    press_after_ms: int, stale: bool
) -> None:
    """B-F89: the save delay starts again at each latch change. Both latches are on the
    card. The reset clears them. A press comes before the save delay of the reset is
    over, and the transmitter loses power before the delay of that press is over. The
    card then still holds both latches, and the transmitter comes back with channel 5
    low. This is a known hazard, not a wanted result. With a press after the save
    delay the transmitter comes back idle."""
    on_ground = {"arm_high": False, "throttle_us": 1000}
    events = (*_press(2000, 200), *_press(6000, 1000), (8000, on_ground))
    cleared_ms = next(
        t for t, _, f in _trace(events, 20000) if t > 8000 and not f.stage_1 and not f.stage_2
    )
    t_press = cleared_ms + press_after_ms
    t_lost = t_press + SAVE_MS - 300
    events = (
        *events,
        (t_press - 500, {"arm_high": True, "throttle_us": 1500}),
        *_press(t_press, 100),
        (t_lost, {"power": "lost"}),
        (t_lost + 4000, {"power": "on"}),
    )
    trace = _trace(events, t_lost + 5000)
    before = _frame_at(trace, t_lost - STEP_MS)
    assert (before.stage_1, before.stage_2, before.ch5) == (True, False, HIGH)
    back = _frame_at(trace, t_lost + 4000)
    assert (back.stage_1, back.stage_2) == ((True, True) if stale else (False, False))
    assert back.ch5 == (LOW if stale else HIGH)


def test_bd13_a_normal_switch_off_saves_the_latch_at_once() -> None:
    """B-D13: when the pilot switches the transmitter off, the latch is saved, however
    young it is."""
    events = (*_press(2000, 200), (2500, {"power": "off"}), (6000, {"power": "on"}))
    assert _frame_at(_trace(events, 7000), 6000).ch7 == HIGH


SEQ = {seq.name: seq for seq in ref.SEQUENCES}


def _back(seq_name: str) -> tuple[Any, Any, int]:
    """The first frame of the last start in a named series, the last frame, and the time
    of that start."""
    trace = ref.trace(SEQ[seq_name], CONTRACT)
    starts = [
        t
        for n, (t, _, f) in enumerate(trace)
        if f is not None and (n == 0 or trace[n - 1][2] is None)
    ]
    return _frame_at(trace, starts[-1]), trace[-1][2], starts[-1]


@pytest.mark.parametrize(
    ("name", "first", "end"),
    [
        # (name, (ch5, ch7) in the first frame of the last start, (stage 1, stage 2) at the end)
        ("tx_restart_idle", (HIGH, HIGH), (True, False)),  # normal flight: now a landing
        ("tx_restart_stage_1_lost", (HIGH, HIGH), (True, False)),  # the case it is for
        ("tx_watchdog_restart_stage_1", (HIGH, HIGH), (True, False)),
        ("tx_restart_stage_1_kept", (HIGH, HIGH), (True, False)),  # as before B-D16
        ("tx_off_and_on_stage_1", (HIGH, HIGH), (True, False)),  # as before B-D16
        ("tx_restart_stage_2_kept", (LOW, HIGH), (True, True)),  # as before B-D16
        ("tx_restart_stage_2_lost", (HIGH, HIGH), (True, False)),  # B-F84: channel 5 high
        ("tx_restart_stage_2_lost_arm_low", (LOW, LOW), (False, False)),  # the pilot's rule
        ("power_on_arm_high", (HIGH, HIGH), (True, False)),  # on the ground: stage 1
        ("power_on_arm_low", (LOW, LOW), (False, False)),  # as before B-D16
        ("power_on_arm_high_then_reset", (HIGH, HIGH), (False, False)),  # the reset clears it
    ],
)
def test_bd16_what_a_start_sends_in_each_case(
    name: str, first: tuple[int, int], end: tuple[bool, bool]
) -> None:
    """B-D16, B-F84: the cases of the radio README section 3.5, on the named series. A
    start with the arm switch high sends channel 7 high from its first frame and latches
    stage 1. Channel 5 follows the arm switch and the stage 2 latch, as before. A start
    with the arm switch low is as before. The press of ``tx_restart_stage_1_lost`` 4 s
    after the restart is held for 1 s: it is the first press since the start, so it gives
    no stage 2 (B-F93)."""
    back, last, t_start = _back(name)
    assert (back.ch5, back.ch7) == first
    assert (last.stage_1, last.stage_2) == end
    trace = ref.trace(SEQ[name], CONTRACT)
    if first[1] == HIGH and not back.stage_1:  # stage 1 from the rule, not from the card
        latched = _first([x for x in trace if x[0] >= t_start], lambda f: f.stage_1)
        assert latched is not None and latched - t_start <= STAGE_1_MAX_MS


@pytest.mark.parametrize("high_after_ms", [STEP_MS, TICK_MS, 1000, LOCKOUT_MS + 3000])
def test_bd16_a_start_with_the_arm_switch_low_never_latches_stage_1(high_after_ms: int) -> None:
    """B-D16: a start with the arm switch low is as before. The rule sees the switch low in
    the first frame, and the arm switch high later, even one step later, latches nothing
    and leaves channel 7 low. The same after a restart with the arm switch low."""
    for start in (GROUND, replace(FLY, arm_high=False)):
        trace = _trace(((high_after_ms, {"arm_high": True}),), high_after_ms + 3000, start,
                       power_on=True)
        assert all(f.ch7 == LOW and not f.stage_1 for _, _, f in trace), start
    events = ((1000, {"power": "lost"}), (2000, {"arm_high": False}), (3000, {"power": "on"}),
              (3000 + high_after_ms, {"arm_high": True}))
    trace = _trace(events, 3000 + high_after_ms + 3000)
    assert all(f.ch7 == LOW and not f.stage_1 for _, _, f in trace if f is not None)


def test_bd16_the_rule_ends_when_the_arm_switch_was_low_once() -> None:
    """B-D16: the rule acts from the start until the arm switch is low for the first time.
    A short low (a motor stop in flight) does not clear the latch: stage 1 stays until the
    normal reset. After the reset the arm switch high again latches nothing."""
    high = replace(GROUND, arm_high=True)
    short = _trace(((3000, {"arm_high": False}), (3100, {"arm_high": True})), 12000, high,
                   power_on=True)
    assert all(f.stage_1 and f.ch7 == HIGH for t, _, f in short if t >= TICK_MS)
    reset = ref.trace(SEQ["power_on_arm_high_then_reset"], CONTRACT)
    cleared = _first(reset, lambda f: f.ch7 == LOW)
    assert cleared is not None and cleared - 2000 >= RESET_MS
    assert all(f.ch7 == LOW and not f.stage_1 for t, _, f in reset if t >= cleared)


def _no_press_series(rng: Any) -> tuple[Any, ...]:
    """Random arm switch moves, throttle moves, power losses and switch-offs. No press."""
    t, events, on = 0, [], True
    for _ in range(rng.randint(1, 8)):
        t += rng.choice([10, 50, 100, 300, 1000, 2500, 5100])
        kind = rng.random()
        if not on:
            events.append((t, {"power": "on"}))
            on = True
        elif kind < 0.5:
            events.append((t, {"arm_high": rng.random() < 0.5}))
        elif kind < 0.7:
            events.append((t, {"throttle_us": rng.choice([1000, 1500])}))
        else:
            events.append((t, {"power": rng.choice(["off", "lost"])}))
            on = False
    if not on:
        events.append((t + 500, {"power": "on"}))
    return tuple(events)


def test_bd16_the_rule_never_gives_stage_2_and_the_arm_switch_path_does_not_use_it() -> None:
    """B-D16: the rule sets stage 1 only. In 60 random series with power losses and arm
    switch moves but no press, stage 2 never latches and channel 5 is the arm switch at
    every step. With no press, channel 5 is the same frame by frame with the rule on and
    off in the contract, in the named series and in the random ones: the arm switch path
    does not use the rule. (With a press it can differ: a hold after a start in stage 1 is
    a press 2, see the next tests.) Seeded."""
    import random

    rng = random.Random(20261129)
    off = copy.deepcopy(CONTRACT)
    off["stop_logic"]["stage_1_at_start_with_arm_high"] = False
    cases = [(seq.events, seq.end_ms, seq.start, seq.saved, not seq.arm_seen_low)
             for seq in ref.SEQUENCES
             if not seq.start.button and all("button" not in c for _, c in seq.events)]
    assert len(cases) >= 7
    for _ in range(60):
        events = _no_press_series(rng)
        start = rng.choice([FLY, GROUND, replace(GROUND, arm_high=True)])
        trace = _trace(events, events[-1][0] + 1000, start, power_on=rng.random() < 0.5)
        for _, controls, frame in trace:
            if frame is not None:
                assert not frame.stage_2 and frame.ch5 == (HIGH if controls.arm_high else LOW)
        cases.append((events, events[-1][0] + 1000, start, (False, False), True))
    for events, end_ms, start, saved, power_on in cases:
        on = _trace(events, end_ms, start, saved, power_on)
        without = _trace(events, end_ms, start, saved, power_on, off)
        assert [f and f.ch5 for _, _, f in on] == [f and f.ch5 for _, _, f in without]


def test_bd16_the_contract_line_is_load_bearing() -> None:
    """B-D16: with ``stage_1_at_start_with_arm_high`` false the model is as before B-D16: a
    power-on with the arm switch high sends channel 7 low and latches nothing."""
    off = copy.deepcopy(CONTRACT)
    off["stop_logic"]["stage_1_at_start_with_arm_high"] = False
    high = replace(GROUND, arm_high=True)
    assert all(f.ch7 == LOW and not f.stage_1 for _, _, f in _trace((), 3000, high, power_on=True,
                                                                    contract=off))
    assert _frame_at(_trace((), 3000, high, power_on=True), 3000).stage_1


SETTLE_MS = round(STOP["start_settle_s"] * 1000)
HIGH_START = replace(FLY, arm_high=True)
STARTS = {
    # (controls at the start, saved latches): each kind of start
    "arm_high": (HIGH_START, (False, False)),  # B-D16 latches stage 1
    "saved_stage_1": (HIGH_START, (True, False)),  # stage 1 from the card
    "saved_stage_1_arm_low": (GROUND, (True, False)),
    "arm_low": (GROUND, (False, False)),  # no stage 1: the press is press 1
}


@pytest.mark.parametrize("kind", list(STARTS))
@pytest.mark.parametrize("t_press", [0, TICK_MS, 500, 3500], ids=lambda t: f"at_{t}")
def test_bf93_the_first_press_after_a_start_never_gives_stage_2(kind: str, t_press: int) -> None:
    """B-F93, B-D17: after a start the button starts again. The first press after a start,
    held for 4 s, also with a contact break shorter than the release time, gives no stage
    2, at every phase of the tick, after each kind of start: with the arm switch high
    (B-D16), with a saved stage 1 latch, and with the arm switch low. Stage 1 is latched at
    the end (from the start, the card, or that press)."""
    start, saved = STARTS[kind]
    for phase_ms in PHASES_MS:
        t0 = t_press + phase_ms
        for events in (_press(t0, 4000), _squeeze(t0, 4000, 1500, RELEASE_MS - 10)):
            trace = _trace(tuple(events), t0 + 4500, start, saved, power_on=True)
            assert all(not f.stage_2 for _, _, f in trace), (kind, phase_ms)
            assert _frame_at(trace, t0 + 4500).stage_1, (kind, phase_ms)


@pytest.mark.parametrize("kind", list(STARTS))
def test_bf93_no_fall_from_hammering_right_after_a_start(kind: str) -> None:
    """B-F93, B-F87: the pilot hammers the button from the moment of a start for 6 s, with
    releases shorter than the release time, and then holds the last tap for 2 s. That is
    one press: no stage 2, at every phase of the tick, after each kind of start."""
    start, saved = STARTS[kind]
    for down_ms, up_ms in ((90, 20), (150, 50), (300, 90)):
        for phase_ms in PHASES_MS:
            events = _taps(phase_ms, down_ms, up_ms, phase_ms + 6000)
            events[-1] = (events[-1][0] + 2000, {"button": False})
            trace = _trace(tuple(events), 9000, start, saved, power_on=True)
            assert all(not f.stage_2 for _, _, f in trace), (kind, down_ms, up_ms, phase_ms)


@pytest.mark.parametrize("kind", ["arm_high", "saved_stage_1", "saved_stage_1_arm_low"])
def test_bf93_a_tap_a_release_and_a_hold_after_a_start_give_stage_2(kind: str) -> None:
    """B-F93, B-D17: after a start in stage 1 the button works as in any stage 1 once a
    first press was made: a tap, a real release, then a hold gives stage 2, at every phase
    of the tick. It comes no sooner than the lockout after the latest of the tap and the
    settle time, and the hold time after the start of the hold."""
    start, saved = STARTS[kind]
    for t_tap in (500, SETTLE_MS + 500):
        for phase_ms in PHASES_MS:
            t1 = t_tap + phase_ms
            t2 = max(t1, SETTLE_MS) + LOCKOUT_MS
            events = (*_press(t1, 100), *_press(t2, 1000))
            trace = _trace(events, t2 + 2000, start, saved, power_on=True)
            latched = _first(trace, lambda f: f.stage_2)
            assert latched is not None, (kind, t_tap, phase_ms)
            assert latched - max(t1, SETTLE_MS) >= LOCKOUT_MS, (kind, t_tap, phase_ms)
            assert HOLD_MS <= latched - t2 <= STAGE_2_MAX_MS, (kind, t_tap, phase_ms)


LOCKOUT_EDGES = [(LOCKOUT_MS - HOLD_MS - 300, False), (LOCKOUT_MS - HOLD_MS + 300, True)]


@pytest.mark.parametrize(("after_ms", "stage_2"), LOCKOUT_EDGES)
def test_bf93_the_lockout_after_a_start_counts_from_the_first_press(
    after_ms: int, stage_2: bool
) -> None:
    """B-F93: after a start with the arm switch high, the lockout counts from the first
    press, not from the stage 1 latch. A tap 1 s after the settle time, then a hold whose
    hold time ends 0.3 s before the lockout after the tap gives nothing; one that ends 0.3 s
    after it gives stage 2, at every phase of the tick."""
    for phase_ms in PHASES_MS:
        t1 = SETTLE_MS + 1000 + phase_ms
        events = (*_press(t1, 100), *_press(t1 + after_ms, 3000))
        trace = _trace(events, t1 + 6000, HIGH_START, power_on=True)
        assert _frame_at(trace, t1 + 6000).stage_2 is stage_2, phase_ms


@pytest.mark.parametrize(("after_ms", "stage_2"), LOCKOUT_EDGES)
def test_bf95_the_settle_time_is_load_bearing(after_ms: int, stage_2: bool) -> None:
    """B-F95, B-F93: a tap right after a start, then a hold whose hold time ends 0.3 s
    before the lockout after the settle time gives nothing; 0.3 s after it, stage 2. So no
    timer of press 2 counts before ``start_settle_s``. The model refuses a settle time that
    is not a whole number of ticks."""
    for phase_ms in PHASES_MS:
        events = (*_press(100 + phase_ms, 100), *_press(SETTLE_MS + after_ms + phase_ms, 3000))
        trace = _trace(events, SETTLE_MS + 6000, HIGH_START, power_on=True)
        assert _frame_at(trace, SETTLE_MS + 6000).stage_2 is stage_2, phase_ms
    contract = copy.deepcopy(CONTRACT)
    contract["stop_logic"]["start_settle_s"] = 2.95
    with pytest.raises(ValueError):
        ref.Timing.from_contract(contract)


def test_bd13_fixture_is_what_the_model_writes() -> None:
    """B-D13: the committed series are the model's present output for the present
    contract. Every value is a contract value, or null while the transmitter is off."""
    assert FIXTURE.read_text(encoding="utf-8") == ref.fixture_text()
    fixture = json.loads(FIXTURE.read_text(encoding="utf-8"))
    names = [s["name"] for s in fixture["sequences"]]
    assert len(names) == len(set(names)) == len(ref.SEQUENCES)
    for seq in fixture["sequences"]:
        assert seq["series"][0][0] == 0
        times = [row[0] for row in seq["series"]]
        assert times == sorted(times) and times[-1] <= seq["end_ms"]
        for row in seq["series"]:
            assert row[1:] == [None, None, None] or set(row[1:]) <= {LOW, CENTRE, HIGH}


def _changes(series: list[list[Any]], column: int) -> list[Any]:
    """The values of one column of a fixture series, one entry for each change."""
    values = [row[column] for row in series]
    return [v for n, v in enumerate(values) if n == 0 or v != values[n - 1]]


def test_bf87_fixture_series_that_the_fc_test_plays_keep_their_shape() -> None:
    """B-F87, B-D12: a slow SITL test of the FC side reads two series from the fixture by
    name and asserts the FC's answer at each channel change. ``stage_1_then_stage_2``
    has one change of channel 7 to high and, later, one change of channel 5 to low.
    ``tx_off_and_on_stage_1`` has its change of channel 7 to high, a gap with no frames,
    and channel 7 high again after the gap, with channel 5 high all the time."""
    fixture = json.loads(FIXTURE.read_text(encoding="utf-8"))
    series = {s["name"]: s["series"] for s in fixture["sequences"]}
    both = series["stage_1_then_stage_2"]
    assert _changes(both, 3) == [LOW, HIGH] and _changes(both, 1) == [HIGH, LOW]
    t_ch7 = next(row[0] for row in both if row[3] == HIGH)
    t_ch5 = next(row[0] for row in both if row[1] == LOW)
    assert t_ch5 - t_ch7 >= LOCKOUT_MS
    gap = series["tx_off_and_on_stage_1"]
    assert _changes(gap, 3) == [LOW, HIGH, None, HIGH]
    assert _changes(gap, 1) == [HIGH, None, HIGH]


# ---------------------------------------------------------------------------
# 3. The Pocket model file (EdgeTX). Not loaded on a radio, not simulated.
# ---------------------------------------------------------------------------

ASSIGNMENT = yaml.safe_load((POCKET_DIR / "assignment.yaml").read_text(encoding="utf-8"))
MODEL = yaml.safe_load((POCKET_DIR / ASSIGNMENT["model_file"]).read_text(encoding="utf-8"))
KEYS = json.loads((POCKET_DIR / "edgetx_keys.json").read_text(encoding="utf-8"))
CONTROLS = ASSIGNMENT["controls"]
LS = ASSIGNMENT["logical_switches"]

SWITCH = r"!?(?:S[A-E][012]|L[1-9][0-9]?|NONE)"
LS_DEF = {
    "FUNC_AND": re.compile(rf"{SWITCH},{SWITCH}"),
    "FUNC_OR": re.compile(rf"{SWITCH},{SWITCH}"),
    "FUNC_STICKY": re.compile(rf"{SWITCH},{SWITCH}"),
    "FUNC_EDGE": re.compile(rf"{SWITCH},\d+,(?:<|-|\d+)"),
    "FUNC_VNEG": re.compile(r"(?:Ail|Ele|Thr|Rud),-?\d+"),
}
"""The ``def`` strings this model uses, as ``r_logicSw`` of EdgeTX 2.12.5 reads them."""
FN_DEF = {
    "PLAY_TRACK": re.compile(r"[a-z0-9]{1,6},[01],(?:1x|!1x|\d+)"),
    "PLAY_SOUND": re.compile(r"(?P<sound>\w+),[01],(?:1x|!1x|\d+)"),
    "HAPTIC": re.compile(r"[0-3],[01],(?:1x|!1x|\d+)"),
}


def model_key_problems(node: Any, struct: str, where: str = "") -> list[str]:
    """Keys and enum values of the model file that EdgeTX 2.12.5 does not have."""
    problems: list[str] = []
    table = KEYS["structs"][struct]
    for key, value in node.items():
        entry = table.get(key)
        if entry is None:
            problems.append(f"{where}{key}: not a key of {struct}")
            continue
        kind, target = entry["kind"], entry["ref"]
        if kind == "ENUM" and str(value) not in KEYS["enums"][target]:
            problems.append(f"{where}{key}: {value!r} is not in {target}")
        elif kind in ("STRUCT", "UNION"):
            problems += model_key_problems(value, target, f"{where}{key}.")
        elif kind == "ARRAY":
            items = value if isinstance(value, list) else list(value.values())
            for n, item in enumerate(items):
                problems += model_key_problems(item, target, f"{where}{key}[{n}].")
    return problems


def test_bd13_pocket_model_uses_only_edgetx_2_12_5_keys_and_enums() -> None:
    """B-D13: every key of the model file is a key of EdgeTX 2.12.5's model table for
    128x64 radios at the same place, and every enum value is spelled as there
    (``edgetx_keys.json``, taken from the EdgeTX source). The custom strings are checked
    against the forms that the EdgeTX reader takes."""
    assert KEYS["source"]["tag"] == "v2.12.5" and MODEL["semver"] == "2.12.5"
    assert model_key_problems(MODEL, KEYS["root"]) == []
    for module in MODEL["moduleData"].values():
        assert module["type"] in KEYS["enums"]["enum_ModuleType"]
    for mix in MODEL["mixData"]:
        assert re.fullmatch(rf"I[0-3]|S[A-E]|MAX|{SWITCH}", mix["srcRaw"]), mix
        assert re.fullmatch(SWITCH, mix["swtch"]), mix
    for n, switch in MODEL["logicalSw"].items():
        assert LS_DEF[switch["func"]].fullmatch(switch["def"]), n
        assert re.fullmatch(SWITCH, switch["andsw"]), n
    for n, function in MODEL["customFn"].items():
        match = FN_DEF[function["func"]].fullmatch(function["def"])
        assert match and re.fullmatch(SWITCH, function["swtch"]), n
        if function["func"] == "PLAY_SOUND":
            assert match["sound"] in KEYS["play_sound_names"], n


def test_bd13_pocket_model_check_sees_a_wrong_key_and_a_wrong_enum() -> None:
    """B-D13: the key check discriminates: a misspelled key, a key at the wrong place and
    a misspelled enum value are each reported."""
    for path, key, value in (
        ((), "logicalSW", {}),
        (("logicalSw", 0), "swtch", "L1"),
        (("logicalSw", 0), "func", "FUNC_STICKEY"),
        (("mixData", 5), "mltpx", "REPLACE"),
        (("moduleData", 0, "mod", "crsf"), "armingMode", 0),
    ):
        model = copy.deepcopy(MODEL)
        node = model
        for step in path:
            node = node[step]
        node[key] = value
        assert len(model_key_problems(model, KEYS["root"])) == 1, (path, key)


def _switch(name: str, position: int) -> str:
    return f"{CONTROLS[name]['switch']}{position}"


def _lines(channel: int) -> list[dict[str, Any]]:
    return [m for m in MODEL["mixData"] if m["destCh"] == channel - 1]


def _ls(name: str) -> dict[str, Any]:
    return MODEL["logicalSw"][int(LS[name][1:]) - 1]


def test_bd13_pocket_channel_5_can_be_high_only_from_the_arm_switch() -> None:
    """B-D13: the first line of channel 5 is the arm switch itself, with no condition.
    Every other line replaces the value with -100 %. So no logical switch can make channel
    5 high, and the arm switch low is low whatever the logic holds. The one replace line
    is the stage 2 latch. ExpressLRS takes channel 5 from the mixer, not from a switch."""
    first, *others = _lines(5)
    assert (first["srcRaw"], first["weight"], first["swtch"]) == (
        CONTROLS["arm_switch"]["switch"],
        100,
        "NONE",
    )
    assert [(m["srcRaw"], m["weight"], m["mltpx"], m["swtch"]) for m in others] == [
        ("MAX", -100, "REPL", LS["stage_2"])
    ]
    crsf = MODEL["moduleData"][0]["mod"]["crsf"]
    assert MODEL["moduleData"][0]["type"] == "TYPE_CROSSFIRE" and crsf["crsfArmingMode"] == 0
    # EdgeTX: position 0 of a switch is -100 % as a source. That must be the "low" position.
    assert (CONTROLS["arm_switch"]["low"], CONTROLS["arm_switch"]["high"]) == (0, 2)


def test_bd13_pocket_channel_7_is_the_button_the_pulse_and_the_latch() -> None:
    """B-D13, B-D16: channel 7 rests at -100 %. It is +100 % while the button is down (no
    logical switch in that path), while the press pulse runs, while stage 1 is latched,
    and from the first frame of a start with the arm switch high (the latch comes one tick
    later)."""
    first, *others = _lines(7)
    assert (first["srcRaw"], first["weight"], first["swtch"]) == ("MAX", -100, "NONE")
    assert [(m["srcRaw"], m["weight"], m["mltpx"]) for m in others] == [("MAX", 100, "REPL")] * 4
    assert [m["swtch"] for m in others] == [
        _switch("stop_button", CONTROLS["stop_button"]["pressed"]),
        LS["press"],
        LS["stage_1"],
        LS["start_arm_high"],
    ]


def test_bd13_pocket_other_channels_are_plain() -> None:
    """B-D13: channels 1 to 4 are the stick inputs in the order the FC maps them. Channel
    6 is the mode switch alone and channel 8 is the approve switch alone. No model line
    writes another channel, and the radio's global functions are off for this model."""
    assert [(m["srcRaw"], m["weight"], m["swtch"]) for ch in (1, 2, 3, 4) for m in _lines(ch)] == [
        (f"I{n}", 100, "NONE") for n in range(4)
    ]
    assert [e["srcRaw"] for e in MODEL["expoData"]] == ["Ail", "Ele", "Thr", "Rud"]
    params = _baseline()
    assert [params[f"RCMAP_{k}"] for k in ("ROLL", "PITCH", "THROTTLE", "YAW")] == [1, 2, 3, 4]
    for channel, control in ((6, "mode_switch"), (8, "approve_switch")):
        assert [(m["srcRaw"], m["weight"], m["swtch"]) for m in _lines(channel)] == [
            (CONTROLS[control]["switch"], 100, "NONE")
        ]
    assert {m["destCh"] for m in MODEL["mixData"]} == set(range(8))
    assert all(f["func"] != "OVERRIDE_CHANNEL" for f in MODEL["customFn"].values())
    assert MODEL["noGlobalFunctions"] == 1


def test_bd13_pocket_logic_is_wired_as_the_design_says() -> None:
    """B-D13, B-F87, B-D16: the two latches are sticky switches that the card keeps. Stage 1
    is set by the press pulse or by a start with the arm switch high. Stage 2 is set by the
    hold pulse of a new press, and only inside the window. Both clear on the reset switch
    only. The reset needs the arm
    switch low, the button up and the throttle low. A new press exists after the button
    was up in stage 1 for the release time, until a hold pulse or the end of stage 1."""
    button = _switch("stop_button", CONTROLS["stop_button"]["pressed"])
    arm_low = _switch("arm_switch", CONTROLS["arm_switch"]["low"])
    plain = {"delay": 0, "duration": 0, "andsw": "NONE"}
    for latch, set_by in (("stage_1", "stage_1_set"), ("stage_2", "press_2")):
        switch = _ls(latch)
        assert (switch["func"], switch["def"]) == ("FUNC_STICKY", f"{LS[set_by]},{LS['reset']}")
        assert switch["lsPersist"] == 1 and switch["lsState"] == 0
        assert {k: switch[k] for k in plain} == plain  # a gate or a time would unlatch it
    assert (_ls("press")["func"], _ls("press")["def"]) == ("FUNC_AND", f"{button},NONE")
    assert _ls("stage_2_window")["def"] == f"{LS['press_2_ready']},NONE"
    # Press 2 (B-F87). No Edge switch: its hold count goes on over a release that falls
    # between two ticks. Each of the switches below is worked out every 10 ms.
    assert all(switch["func"] != "FUNC_EDGE" for switch in MODEL["logicalSw"].values())
    hold, release, new_press, keep = (
        _ls(name) for name in ("hold", "release", "new_press", "new_press_keep")
    )
    assert (_ls("press_2")["func"], _ls("press_2")["def"]) == (
        "FUNC_AND",
        f"{LS['hold']},{LS['new_press']}",
    )
    assert _ls("press_2")["andsw"] == LS["stage_2_window"]
    assert (hold["func"], hold["def"], hold["andsw"]) == ("FUNC_AND", f"{button},NONE", "NONE")
    assert (release["func"], release["def"], release["andsw"]) == (
        "FUNC_AND",
        f"!{button},{LS['press_2_ready']}",
        "NONE",
    )
    # The new press holds itself through its own state, and its AND switch ends it.
    assert (new_press["func"], new_press["def"], new_press["andsw"]) == (
        "FUNC_OR",
        f"{LS['release']},{LS['new_press']}",
        LS["new_press_keep"],
    )
    assert (keep["func"], keep["def"]) == ("FUNC_AND", f"{LS['stage_1']},!{LS['hold']}")
    assert {k: keep[k] for k in plain} == plain
    # EdgeTX works the switches out in number order. The keep switch must read the hold
    # pulse one pass late, so that press 2 sees the pulse and the new press together.
    assert int(LS["new_press_keep"][1:]) < int(LS["hold"][1:])
    # A third sticky switch would start the 5 s save delay of the latches again (B-F89).
    stickies = {f"L{n + 1}" for n, sw in MODEL["logicalSw"].items() if sw["func"] == "FUNC_STICKY"}
    assert stickies == {LS["stage_1"], LS["stage_2"]}
    assert _ls("reset")["def"] == f"{arm_low},!{button}"
    assert _ls("reset")["andsw"] == LS["throttle_low"]
    assert _ls("announce_landing")["def"] == f"{LS['stage_1']},!{LS['stage_2']}"
    assert _ls("idle")["def"] == f"!{LS['stage_1']},!{LS['stage_2']}"
    used = {n + 1 for n in MODEL["logicalSw"]}
    assert used == {int(v[1:]) for v in LS.values()}


def _readers(name: str) -> set[str]:
    """The logical switches (``L<n>``) and mix lines (``mix:<name>``) of the Pocket file
    that read the switch ``name``, with or without ``!``."""
    out = {f"L{n + 1}" for n, sw in MODEL["logicalSw"].items()
           if name in {x.lstrip("!") for x in (*sw["def"].split(","), sw["andsw"])}}
    return out | {f"mix:{m['name']}" for m in MODEL["mixData"] if m["swtch"].lstrip("!") == name}


def test_bd16_pocket_start_with_the_arm_switch_high_is_wired_as_the_design_says() -> None:
    """B-D16: "arm low seen" is an OR of the arm switch low and itself, with no time and no
    AND switch: only a start clears it. "Start high" is the arm switch high AND not "arm low
    seen". The stage 1 latch is set by an OR of the press pulse and "start high". All three
    are plain switches, so they do not mark the model for saving (B-F89). Only the set
    switch and one channel 7 line read "start high", and only the stage 1 latch reads the
    set switch: the rule has no path to stage 2 or to channel 5 but through stage 1."""
    arm_low = _switch("arm_switch", CONTROLS["arm_switch"]["low"])
    plain = {"delay": 0, "duration": 0, "andsw": "NONE", "lsPersist": 0}
    seen, start, set_1 = (_ls(n) for n in ("arm_low_seen", "start_arm_high", "stage_1_set"))
    assert (seen["func"], seen["def"]) == ("FUNC_OR", f"{arm_low},{LS['arm_low_seen']}")
    assert (start["func"], start["def"]) == ("FUNC_AND", f"!{arm_low},!{LS['arm_low_seen']}")
    assert (set_1["func"], set_1["def"]) == ("FUNC_OR", f"{LS['press']},{LS['start_arm_high']}")
    for switch in (seen, start, set_1):
        assert {k: switch[k] for k in plain} == plain
    assert _readers(LS["arm_low_seen"]) == {LS["arm_low_seen"], LS["start_arm_high"]}
    assert _readers(LS["start_arm_high"]) == {LS["stage_1_set"], "mix:Start"}
    assert _readers(LS["stage_1_set"]) == {LS["stage_1"]}
    assert [m["destCh"] + 1 for m in MODEL["mixData"] if m["name"] == "Start"] == [7]


def test_bf93_pocket_the_button_starts_again_after_a_start() -> None:
    """B-F93, B-F95: the window and the release of press 2 read one switch, "ready": stage
    1 AND "pressed since the start", with the settle switch as its AND switch. "Pressed
    since the start" is an OR of the button and itself, and only a start clears it. The
    settle switch is always true after its delay, and its delay is the contract's settle
    time. That delay must be 29 ticks or more: at most 28 ticks of the 0.1 s tick come in
    the first 0.28 s after a start (B-F95, ``mixer.cpp``), so the 29th and every later
    one comes at the normal rate. The three are plain switches, and nothing else reads
    them: no new path to channel 5."""
    button = _switch("stop_button", CONTROLS["stop_button"]["pressed"])
    arm_low = _switch("arm_switch", CONTROLS["arm_switch"]["low"])
    pressed, settled, ready = (_ls(n) for n in ("pressed_since_start", "start_settled",
                                                 "press_2_ready"))
    assert (pressed["func"], pressed["def"]) == ("FUNC_OR", f"{button},{LS['pressed_since_start']}")
    assert (settled["func"], settled["def"]) == ("FUNC_OR", f"{arm_low},!{arm_low}")
    assert (ready["func"], ready["def"], ready["andsw"]) == (
        "FUNC_AND", f"{LS['stage_1']},{LS['pressed_since_start']}", LS["start_settled"]
    )
    assert settled["delay"] == round(STOP["start_settle_s"] * 10) >= 29
    for switch in (pressed, settled, ready):
        assert switch["lsPersist"] == 0 and switch["duration"] == 0
    assert (pressed["delay"], pressed["andsw"], settled["andsw"], ready["delay"]) == (
        0, "NONE", "NONE", 0
    )
    assert _readers(LS["pressed_since_start"]) == {LS["pressed_since_start"], LS["press_2_ready"]}
    assert _readers(LS["start_settled"]) == {LS["press_2_ready"]}
    assert _readers(LS["press_2_ready"]) == {LS["stage_2_window"], LS["release"]}


def test_bd13_pocket_times_are_the_contract_times() -> None:
    """B-D13: each time in the model file is the contract's time. EdgeTX counts delay,
    duration and the edge time in tenths of a second, on the 0.1 s tick."""
    assert STOP["tick_s"] == 0.1
    assert _ls("press")["duration"] == round(STOP["press_pulse_s"] * 10)
    assert _ls("stage_2_window")["delay"] == round(STOP["stage_2_lockout_s"] * 10)
    # The button is not in step with the tick: a delay of N is over after N-1 to N
    # tenths. One tenth more makes the contract time the shortest time that can pass.
    assert _ls("hold")["delay"] == round(STOP["stage_2_hold_s"] * 10) + 1
    assert _ls("release")["delay"] == round(STOP["stage_2_release_min_s"] * 10) + 1
    # One tick each: the hold pulse reaches the press 2 switch, and that one the latch.
    assert (_ls("hold")["duration"], _ls("press_2")["duration"]) == (1, 1)
    assert (_ls("press_2")["delay"], _ls("release")["duration"]) == (0, 0)
    assert _ls("reset")["delay"] == round(STOP["reset_hold_s"] * 10)
    assert _ls("button_stuck")["delay"] == round(STOP["button_stuck_warn_s"] * 10)
    source, percent = _ls("throttle_low")["def"].split(",")
    assert (_ls("throttle_low")["func"], source) == ("FUNC_VNEG", "Thr")
    assert abs(1500 + 5.12 * int(percent) - STOP["reset_throttle_below_us"]) <= 1


def test_bd13_pocket_pre_flight_checks_and_feedback() -> None:
    """B-D13: at model start the radio checks that the arm switch, the mode switch and the
    approve switch are at their low positions and that the throttle is low, and it shows
    the checklist. Stage 1 and stage 2 each have a voice, a tone and a haptic of their
    own, and a button that stays down has a tone."""
    assert MODEL["switchWarning"] == {
        CONTROLS[c]["switch"]: {"pos": "up"}
        for c in ("approve_switch", "mode_switch", "arm_switch")
    }
    assert (MODEL["disableThrottleWarning"], MODEL["displayChecklist"]) == (0, 1)
    assert (POCKET_DIR / f"{MODEL['header']['name']}.txt").is_file()
    by_switch: dict[str, set[tuple[str, str]]] = {}
    for function in MODEL["customFn"].values():
        name, active = function["def"].split(",")[:2]
        assert active == "1"
        by_switch.setdefault(function["swtch"], set()).add((function["func"], name))
    landing, stopped = by_switch[LS["announce_landing"]], by_switch[LS["stage_2"]]
    kinds = {"PLAY_TRACK", "PLAY_SOUND", "HAPTIC"}
    assert {f for f, _ in landing} == {f for f, _ in stopped} == kinds
    assert not landing & stopped
    assert {f for f, _ in by_switch[LS["button_stuck"]]} == {"PLAY_SOUND"}


def test_bf88_pocket_checklist_does_not_block_a_restart_in_flight() -> None:
    """B-F88: the checklist is not interactive, so the EXIT key (RTN on the Pocket)
    leaves it. With the interactive form EXIT does nothing, and the radio sends nothing
    until the pilot has pressed ENTER for each line. The first two lines tell a pilot in
    flight what to do. No line starts with ``=`` (a tick box in the interactive form,
    plain text here), and each line fits the 21 columns of the screen."""
    assert (MODEL["displayChecklist"], MODEL["checklistInteractive"]) == (1, 0)
    lines = (POCKET_DIR / f"{MODEL['header']['name']}.txt").read_text(encoding="utf-8").splitlines()
    assert "IN FLIGHT" in lines[0] and "RTN" in lines[0]
    assert "NO switch" in lines[1]
    assert all(line and not line.startswith("=") and len(line) <= 21 for line in lines)
    text = " ".join(lines)
    assert "tap, let go" in text  # press 1 is a tap (B-F87)
    assert "MOTOR OFF by SE: then SD up too" in text  # a lost stage 2 latch (B-F84)
    assert text.index("ALT_HOLD") < text.index("wait 6 s")  # the mode switch before the reset


def test_bf88_pocket_voices_do_not_depend_on_a_radio_setting() -> None:
    """B-F88: EdgeTX runs the model's special functions when the model says ON, or when
    the model says GLOBAL and the radio setting allows them. The file says ON. The
    radio's global functions are OFF for this model with the key that EdgeTX reads
    (``noGlobalFunctions`` works only through a conversion at model load)."""
    assert MODEL["modelSFDisabled"] == "ON"
    assert MODEL["radioGFDisabled"] == "OFF"
    assert {"GLOBAL", "OFF", "ON"} == set(KEYS["enums"]["enum_ModelOverridableEnable"])


def def_before_func_problems(model: dict[str, Any]) -> list[str]:
    """Logical switches and special functions whose ``def`` comes before ``func``. The
    EdgeTX reader parses ``def`` with the ``func`` it has read so far."""
    problems = []
    for table in ("logicalSw", "customFn"):
        for n, entry in model[table].items():
            keys = list(entry)
            if keys.index("func") > keys.index("def"):
                problems.append(f"{table}[{n}]")
    return problems


def test_bf88_pocket_func_comes_before_def() -> None:
    """B-F88: in each logical switch and each special function of the file ``func`` is
    written before ``def`` (``r_logicSw`` and ``r_customFn`` of EdgeTX 2.12.5 read the
    function from the entry as it is at that moment). The check reports an entry with
    the other order."""
    assert def_before_func_problems(MODEL) == []
    model = copy.deepcopy(MODEL)
    for table, n in (("logicalSw", 3), ("customFn", 0)):
        entry = model[table][n]
        model[table][n] = {"def": entry["def"], **{k: v for k, v in entry.items() if k != "def"}}
    assert def_before_func_problems(model) == ["logicalSw[3]", "customFn[0]"]


# ---------------------------------------------------------------------------
# 4. The pilot's rules: one table, the same words everywhere (decision B-D17)
# ---------------------------------------------------------------------------

RULE_DOCS = {
    "radio README section 6": (RADIO_DIR / "README.md", "## 6. ", "## 7. "),
    "FC README section 12.3": (FC_DIR / "README.md", "### 12.3 ", "**Before power.**"),
}


def _section(path: Path, start: str, end: str) -> str:
    text = path.read_text(encoding="utf-8")
    i = text.index(start)
    return text[i : text.index(end, i + len(start))]


def _rows(text: str) -> list[list[str]]:
    return [[c.strip() for c in line.strip().strip("|").split("|")]
            for line in text.splitlines() if line.strip().startswith("|")]


def pilot_rule_problems(
    rules: list[dict[str, Any]], docs: dict[str, str], checklist: list[str]
) -> list[str]:
    """Each rule whose words a document does not hold: a table row that starts with the
    rule's stage, do and result, in each README section, and the rule's short form as
    lines that follow each other in the checklist."""
    problems = []
    for n, rule in enumerate(rules):
        words = [rule["stage"], rule["do"], rule["result"]]
        for name, text in docs.items():
            if not any(row[:3] == words for row in _rows(text)):
                problems.append(f"rule {n + 1}: not a row of the {name}")
        short = rule["checklist"]
        if not any(checklist[i : i + len(short)] == short for i in range(len(checklist))):
            problems.append(f"rule {n + 1}: not in the checklist")
    return problems


def _rule_docs() -> tuple[dict[str, str], list[str]]:
    docs = {name: _section(*where) for name, where in RULE_DOCS.items()}
    checklist = (POCKET_DIR / f"{MODEL['header']['name']}.txt").read_text(encoding="utf-8")
    return docs, checklist.splitlines()


def test_bd17_the_pilot_rules_are_the_same_words_everywhere() -> None:
    """B-D17: the pilot's rules for the stop are one short table, stage by stage, in
    ``channel_contract.yaml``. The radio README section 6 and the table at the start of
    the FC README section 12.3 hold each rule as a row with the same words, and the
    checklist holds each rule's short form, which fits the radio's 21 columns. The table
    has the rules that B-D17 names, and the rule of B-D16."""
    rules = CONTRACT["pilot_rules"]
    docs, checklist = _rule_docs()
    assert pilot_rule_problems(rules, docs, checklist) == []
    assert all(len(line) <= 21 for rule in rules for line in rule["checklist"])
    text = " ".join(f"{r['do']} {r['result']}".lower() for r in rules)
    for words in ("tap", "press and hold", "2 s", "arm switch to disarmed", "at once",
                  "also set the arm switch to disarmed", "move no other switch", "reset",
                  "b-d16", "the button starts again", "the first press never stops the motors"):
        assert words in text, words


def test_bd17_the_rule_check_sees_a_changed_word() -> None:
    """B-D17: the check fails when one word of a rule changes in one document, or when a
    line of the checklist's short form is missing."""
    rules = CONTRACT["pilot_rules"]
    docs, checklist = _rule_docs()
    for name in docs:
        changed = dict(docs)
        changed[name] = changed[name].replace("Tap the stop button", "Press the stop button", 1)
        want = [f"rule 1: not a row of the {name}"]
        assert pilot_rule_problems(rules, changed, checklist) == want
    short = rules[2]["checklist"]
    cut = [line for line in checklist if line != short[1]]
    assert pilot_rule_problems(rules, docs, cut) == ["rule 3: not in the checklist"]
