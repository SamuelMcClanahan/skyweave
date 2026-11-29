"""F series: the transmitter side of the two-stage emergency stop (decision B-D13,
DRONE_CONTRACTS_D0.md §11.4; findings B-F75 to B-F82). One momentary button, pressed two
times: press 1 lands the vehicle (stage 1, RC channel 7), press 2 stops the motors
(stage 2, RC channel 5). The FC side is B-D12 and B-D10.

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


@pytest.mark.xfail(
    strict=True,
    reason="This branch starts at 6ecc822, where the FC file still holds RC7_OPTION 0. "
    "The FC-side branch of B-D12 sets 18. After the two branches are merged this test "
    "passes: remove this mark then.",
)
def test_bd13_channel_7_is_the_land_switch_in_the_fc_baseline() -> None:
    """B-D13, B-D12: the FC file gives channel 7 the option the contract names (18, LAND)."""
    problems = channel_plan_problems(CONTRACT, _baseline(), LinkConfig())
    assert [p for p in problems if p.startswith("channel 7:")] == []


@pytest.mark.parametrize(
    ("name", "value", "holds"),
    [
        ("RC7_OPTION", 18, True),  # what the FC-side branch sets
        ("RC7_OPTION", 0, False),  # the value at 6ecc822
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


def _trace(events: tuple[Any, ...], end_ms: int, start: Any = FLY, saved=(False, False)):
    seq = ref.Sequence("test", "", end_ms, tuple(events), start, saved)
    return ref.trace(seq, CONTRACT)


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
    """B-D13: at power-on the transmitter is idle and channel 5 is the arm switch. It is
    low with the switch low. It is high from the first frame with the switch high: a
    transmitter that restarts in flight must not stop the motors."""
    assert _frame_at(_trace((), 1000, GROUND), 0).ch5 == LOW
    first = _frame_at(_trace((), 1000, replace(GROUND, arm_high=True)), 0)
    assert (first.ch5, first.ch7, first.stage_1) == (HIGH, LOW, False)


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


@pytest.mark.parametrize(
    ("lost_after_ms", "kept"), [(SAVE_MS - 300, False), (SAVE_MS + 300, True)]
)
def test_bd13_restart_keeps_a_latch_that_was_saved(lost_after_ms: int, kept: bool) -> None:
    """B-D13: a transmitter that restarts later than ``latch_save_delay_s`` after press 1
    comes back with channel 7 high. One that restarts sooner comes back with channel 7
    LOW: the case the transmitter cannot close. A new press is then press 1 again: it
    lands, and it does not stop the motors."""
    t_lost = 2000 + lost_after_ms
    events = (
        *_press(2000, 200),
        (t_lost, {"power": "lost"}),
        (t_lost + 4000, {"power": "on"}),
        *_press(t_lost + 8000, 1000),
    )
    trace = _trace(events, t_lost + 12000)
    assert all(f is None for t, _, f in trace if t_lost <= t < t_lost + 4000)
    back = _frame_at(trace, t_lost + 4000)
    assert (back.ch5, back.ch7) == (HIGH, HIGH if kept else LOW)
    end = _frame_at(trace, t_lost + 12000)
    assert end.stage_1 and end.stage_2 is kept
    assert (end.ch5 == LOW) is kept


def test_bd13_a_normal_switch_off_saves_the_latch_at_once() -> None:
    """B-D13: when the pilot switches the transmitter off, the latch is saved, however
    young it is."""
    events = (*_press(2000, 200), (2500, {"power": "off"}), (6000, {"power": "on"}))
    assert _frame_at(_trace(events, 7000), 6000).ch7 == HIGH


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
    """B-D13: channel 7 rests at -100 %. It is +100 % while the button is down (no logical
    switch in that path), while the press pulse runs, and while stage 1 is latched."""
    first, *others = _lines(7)
    assert (first["srcRaw"], first["weight"], first["swtch"]) == ("MAX", -100, "NONE")
    assert [(m["srcRaw"], m["weight"], m["mltpx"]) for m in others] == [("MAX", 100, "REPL")] * 3
    assert [m["swtch"] for m in others] == [
        _switch("stop_button", CONTROLS["stop_button"]["pressed"]),
        LS["press"],
        LS["stage_1"],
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
    """B-D13: the two latches are sticky switches that the card keeps. Stage 1 is set by
    the press pulse. Stage 2 is set by the held press, and only inside the window. Both
    clear on the reset switch only. The reset needs the arm switch low, the button up and
    the throttle low."""
    button = _switch("stop_button", CONTROLS["stop_button"]["pressed"])
    arm_low = _switch("arm_switch", CONTROLS["arm_switch"]["low"])
    plain = {"delay": 0, "duration": 0, "andsw": "NONE"}
    for latch, set_by in (("stage_1", "press"), ("stage_2", "press_2")):
        switch = _ls(latch)
        assert (switch["func"], switch["def"]) == ("FUNC_STICKY", f"{LS[set_by]},{LS['reset']}")
        assert switch["lsPersist"] == 1 and switch["lsState"] == 0
        assert {k: switch[k] for k in plain} == plain  # a gate or a time would unlatch it
    assert (_ls("press")["func"], _ls("press")["def"]) == ("FUNC_AND", f"{button},NONE")
    assert _ls("stage_2_window")["def"] == f"{LS['stage_1']},NONE"
    assert _ls("press_2")["func"] == "FUNC_EDGE" and _ls("press_2")["def"].startswith(button)
    assert _ls("press_2")["andsw"] == LS["stage_2_window"]
    assert _ls("reset")["def"] == f"{arm_low},!{button}"
    assert _ls("reset")["andsw"] == LS["throttle_low"]
    assert _ls("announce_landing")["def"] == f"{LS['stage_1']},!{LS['stage_2']}"
    assert _ls("idle")["def"] == f"!{LS['stage_1']},!{LS['stage_2']}"
    used = {n + 1 for n in MODEL["logicalSw"]}
    assert used == {int(v[1:]) for v in LS.values()}


def test_bd13_pocket_times_are_the_contract_times() -> None:
    """B-D13: each time in the model file is the contract's time. EdgeTX counts delay,
    duration and the edge time in tenths of a second, on the 0.1 s tick."""
    assert STOP["tick_s"] == 0.1
    assert _ls("press")["duration"] == round(STOP["press_pulse_s"] * 10)
    assert _ls("stage_2_window")["delay"] == round(STOP["stage_2_lockout_s"] * 10)
    held, instant = _ls("press_2")["def"].split(",")[1:]
    assert (int(held), instant) == (round(STOP["stage_2_hold_s"] * 10), "<")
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
