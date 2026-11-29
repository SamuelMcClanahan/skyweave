#!/usr/bin/env python3
"""Reference model of the transmitter's two-stage stop logic (contract B-D13).

One momentary button gives both stages of the emergency stop (B-D12). Press 1 latches
stage 1: channel 7 goes high and the FC lands (``RC7_OPTION 18``). Press 2 latches
stage 2: channel 5 goes low and the FC stops the motors (``RC5_OPTION 165``).

This file is OUR model of the logic we intend. It is not EdgeTX, it is not flight code,
and nothing installs it on a transmitter, on the FC or on the Cubie. It has two jobs:

1. The fast tests in ``tests/drone/test_f_radio_estop.py`` check every transition and
   fault case of the design on it.
2. It writes channel time series for a list of named press sequences. They are
   committed as ``tests/drone/fixtures/f_radio_estop_sequences.json``, so that an FC-side
   SITL test can play what the transmitter is designed to send.

The values and times come from ``channel_contract.yaml`` beside this file. The model
reads its inputs every ``step_s`` and moves its latches and timers every ``tick_s``,
because the Pocket's EdgeTX model does the same (sticky switches and every delay act
on a 0.1 s tick). A different transmitter may be faster. It may not be slower than the
``*_latency_max_s`` lines of the contract.

Press 2 (finding B-F87). A press counts as press 2 only after a real release: stage 1
is latched and the button was up, without a break, for ``stage_2_release_min_s``. A
shorter release makes no new press. The new press must then be down, without a break,
for ``stage_2_hold_s``, and that hold must end when stage 1 is older than
``stage_2_lockout_s``. A break restarts the hold time. It does not make a new press. A
hold that reaches its time uses the press up, whatever it gave.

A start with the arm switch high (decision B-D16). At the transmitter's start the model
has not seen the arm switch low. While that holds and the arm switch is high, channel 7 is
high and the stage 1 latch is set on the next tick. The first frame of such a start has
channel 7 high. A start with the arm switch low sees it low in the first step, so the
rule never acts on it. Once the arm switch was low, the rule cannot act again until the
next start. It sets stage 1 only. Channel 5 still follows the arm switch.

After a start the button starts again (B-D17, B-F93). The first press after a start never
gives stage 2, whatever stage 1 came from: the B-D16 rule, the card, or that press. Press
2 needs a release that follows a press made since the start, and the lockout counts from
the latest of three moments: the stage 1 latch, the first press since the start, and the
end of ``start_settle_s`` after the start. The settle time exists because the Pocket's
0.1 s tick can run in each 10 ms cycle for a moment after a start (B-F95): no timer of
press 2 counts before it ends.

The model has no random input and reads no clock. Its output depends only on the
contract file and on the sequence list below.

Usage, from ``v2/``::

    python deploy/radio/estop_reference.py write   # writes the fixture
    python deploy/radio/estop_reference.py check   # exit 1 if the fixture is out of date
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import yaml

HERE = Path(__file__).resolve().parent
CONTRACT_FILE = HERE / "channel_contract.yaml"
FIXTURE_FILE = HERE.parents[1] / "tests" / "drone" / "fixtures" / "f_radio_estop_sequences.json"

MODE_POSITIONS = ("low", "centre", "high")


def load_contract(path: Path = CONTRACT_FILE) -> dict[str, Any]:
    with path.open(encoding="utf-8") as fh:
        contract = yaml.safe_load(fh)
    if contract.get("version") != 1:
        raise ValueError(f"{path}: this model reads contract version 1")
    return contract


def _ms(seconds: float) -> int:
    return round(seconds * 1000)


@dataclass(frozen=True)
class Timing:
    """The ``stop_logic`` block of the contract, in milliseconds."""

    step_ms: int
    tick_ms: int
    press_pulse_ms: int
    lockout_ms: int
    hold_ms: int
    release_ms: int
    reset_hold_ms: int
    reset_throttle_below_us: int
    latch_save_delay_ms: int
    button_stuck_warn_ms: int
    stage_1_at_start_with_arm_high: bool
    start_settle_ms: int

    @classmethod
    def from_contract(cls, contract: dict[str, Any]) -> Timing:
        s = contract["stop_logic"]
        timing = cls(
            step_ms=_ms(s["step_s"]),
            tick_ms=_ms(s["tick_s"]),
            press_pulse_ms=_ms(s["press_pulse_s"]),
            lockout_ms=_ms(s["stage_2_lockout_s"]),
            hold_ms=_ms(s["stage_2_hold_s"]),
            release_ms=_ms(s["stage_2_release_min_s"]),
            reset_hold_ms=_ms(s["reset_hold_s"]),
            reset_throttle_below_us=int(s["reset_throttle_below_us"]),
            latch_save_delay_ms=_ms(s["latch_save_delay_s"]),
            button_stuck_warn_ms=_ms(s["button_stuck_warn_s"]),
            stage_1_at_start_with_arm_high=bool(s["stage_1_at_start_with_arm_high"]),
            start_settle_ms=_ms(s["start_settle_s"]),
        )
        if timing.tick_ms % timing.step_ms:
            raise ValueError("tick_s must be a whole number of steps")
        for name in (
            "press_pulse_ms", "lockout_ms", "hold_ms", "release_ms", "reset_hold_ms",
            "start_settle_ms",
        ):
            if getattr(timing, name) % timing.tick_ms:
                raise ValueError(f"{name} must be a whole number of ticks")
        if timing.release_ms < timing.tick_ms:
            # With no release time every contact break would make a new press, and one
            # squeeze with a break in it would give both stages (finding B-F87).
            raise ValueError("stage_2_release_min_s must be one tick or more")
        if timing.press_pulse_ms < 2 * timing.tick_ms:
            raise ValueError("the press pulse must cover two ticks, or a short press is lost")
        if timing.lockout_ms <= timing.hold_ms:
            # A first press that the pilot keeps down reaches the hold time while the
            # lockout still runs. With a shorter lockout one long press would give both stages.
            raise ValueError("stage_2_lockout_s must be above stage_2_hold_s")
        return timing


@dataclass(frozen=True)
class Controls:
    """The physical controls at one moment."""

    button: bool = False
    arm_high: bool = False
    mode: str = "low"
    throttle_us: int = 1000


@dataclass(frozen=True)
class Frame:
    """What the transmitter sends, and what it tells the pilot."""

    ch5: int
    ch6: int
    ch7: int
    stage_1: bool
    stage_2: bool
    announce: str  # "", "landing", "motor_off"
    button_stuck: bool


class _OnDelay:
    """True after its input was true for ``ticks`` ticks without a break."""

    def __init__(self, ticks: int) -> None:
        self._ticks = ticks
        self._left: int | None = None

    def read(self, raw: bool) -> bool:
        if not raw:
            self._left = None
            return False
        if self._left is None:
            self._left = self._ticks
        return self._left == 0

    def tick(self) -> None:
        if self._left:
            self._left -= 1


class _Latch:
    """Set by a rising edge of ``set_`` and cleared by a rising edge of ``clear``.

    Both inputs are read on the tick only. A level does nothing. The latch watches one
    input at a time: ``set_`` while it is clear and ``clear`` while it is set. It keeps
    ONE "last value" bit for the input it watches, as the EdgeTX sticky switch does
    (``switches.cpp``, ``logicalSwitchesTimerTick``). So the bit still holds the old
    input's value on the first tick after a change. An input that is already true on
    that tick is not seen as an edge: it must go false and true again (finding B-F89)."""

    def __init__(self, state: bool) -> None:
        self.state = state
        self._last = False

    def tick(self, set_: bool, clear: bool) -> None:
        now = clear if self.state else set_
        if now != self._last:
            self._last = now
            if now:
                self.state = not self.state


class StopLogic:
    """The stop logic of one powered transmitter. ``saved`` is what its storage held when
    it got power: (stage 1, stage 2). ``arm_seen_low`` is False at a start of the
    transmitter. True means that the logic began before this moment, after a normal start:
    it has seen the arm switch low (B-D16), its settle time is over, and no press was made
    since that start (a flight that began in the normal way)."""

    def __init__(
        self,
        timing: Timing,
        values_us: dict[str, int],
        saved: tuple[bool, bool] = (False, False),
        arm_seen_low: bool = False,
    ) -> None:
        self.timing = timing
        self._us = {k: int(values_us[k]) for k in MODE_POSITIONS}
        self._t_ms = 0
        self._stage_1 = _Latch(saved[0])
        self._stage_2 = _Latch(saved[1])
        self.saved = saved
        self._shown = saved  # the latches as the last frame showed them
        self._save_left_ms: int | None = None
        ticks = timing.tick_ms
        self._window = _OnDelay(timing.lockout_ms // ticks)
        self._reset = _OnDelay(timing.reset_hold_ms // ticks)
        self._stuck = _OnDelay(timing.button_stuck_warn_ms // ticks)
        # The button is not in step with the tick. A count of N ticks is over after N-1
        # to N tick periods. The hold and the release count one tick more than their
        # times, so that the time in the contract is the shortest time that can pass.
        self._hold = _OnDelay(timing.hold_ms // ticks + 1)
        self._release = _OnDelay(timing.release_ms // ticks + 1)
        self._pulse_left = 0  # ticks of the press pulse that remain
        self._pulse_armed = True  # the button was up since the last pulse began
        self._new_press = False  # a real release came in stage 1, and no hold has used it
        self._held = False  # the button has been down for the hold time, at the last step
        self._hold_reached = False  # from the step the hold time is reached to the next tick
        # B-D16: the arm switch was low at some step since the start. With the rule off in
        # the contract the model acts as if it had always seen the switch low.
        self._arm_seen_low = arm_seen_low or not timing.stage_1_at_start_with_arm_high
        # After a start the button starts again (B-F93): a press since the start, and the
        # settle time over, before a release or the lockout can count for press 2. Both
        # are read one step late, as the Pocket's L3 and L13 read L20 (a higher number).
        self._pressed = False
        self._settled = arm_seen_low
        self._settle = _OnDelay(timing.start_settle_ms // ticks)
        self._ready_prev = False

    @property
    def stage_1(self) -> bool:
        return self._stage_1.state

    @property
    def stage_2(self) -> bool:
        return self._stage_2.state

    def step(self, c: Controls) -> Frame:
        """Read the controls, give the frame for this moment, then advance one step."""
        t = self.timing
        if c.mode not in MODE_POSITIONS:
            raise ValueError(f"mode switch position {c.mode!r}")

        # 1. Values that follow the controls at once.
        if c.button and self._pulse_armed:
            self._pulse_left = t.press_pulse_ms // t.tick_ms
            self._pulse_armed = False
        elif not c.button and self._pulse_left == 0:
            self._pulse_armed = True
        press = self._pulse_left > 0
        # B-D16: from the start until the arm switch is low for the first time.
        if not c.arm_high:
            self._arm_seen_low = True
        start_high = c.arm_high and not self._arm_seen_low
        window_open = self._window.read(self._ready_prev)
        # Press 2: a new press, held, with the window open. Every step with the button up
        # restarts the hold time. Only a real release makes a new press, and only after a
        # press since the start.
        if self._release.read(self._ready_prev and not c.button):
            self._new_press = True
        if not self.stage_1:
            self._new_press = False
        held = self._hold.read(c.button)
        if held and not self._held:
            self._hold_reached = True
        self._held = held
        press_2 = self._hold_reached and self._new_press and window_open
        reset = self._reset.read(
            not c.arm_high and not c.button and c.throttle_us < t.reset_throttle_below_us
        )
        stuck = self._stuck.read(c.button)

        # 2. The frame. Channel 5 can be high only when the arm switch itself is high:
        #    the latch can pull it low and can never push it high.
        frame = Frame(
            ch5=self._us["high"] if c.arm_high and not self.stage_2 else self._us["low"],
            ch6=self._us[c.mode],
            ch7=(
                self._us["high"]
                if c.button or press or start_high or self.stage_1
                else self._us["low"]
            ),
            stage_1=self.stage_1,
            stage_2=self.stage_2,
            announce="motor_off" if self.stage_2 else ("landing" if self.stage_1 else ""),
            button_stuck=stuck,
        )
        # What the next step reads for press 2 (the Pocket's L18, L19 and L20).
        self._pressed = self._pressed or c.button
        if not self._settled:
            self._settled = self._settle.read(True)
        self._ready_prev = self.stage_1 and self._pressed and self._settled

        # The save delay runs from the first frame that shows a latch change, and each
        # change starts it again (EdgeTX marks the model in the pass that shows it).
        if (self.stage_1, self.stage_2) != self._shown:
            self._shown = (self.stage_1, self.stage_2)
            self._save_left_ms = t.latch_save_delay_ms

        # 3. The tick: the latches and the timers. A hold that reached its time is used
        #    up here, and the press with it, whether it gave stage 2 or not.
        if self._t_ms % t.tick_ms == 0:
            self._stage_1.tick(press or start_high, reset)
            self._stage_2.tick(press_2, reset)
            if self._hold_reached:
                self._hold_reached = False
                self._new_press = False
            for timer in (
                self._window, self._reset, self._stuck, self._hold, self._release, self._settle
            ):
                timer.tick()
            if self._pulse_left:
                self._pulse_left -= 1

        # 4. Storage: the card gets what the frames showed, when the save delay is over.
        if self._save_left_ms is not None:
            if self._save_left_ms <= 0:
                self.saved = self._shown
                self._save_left_ms = None
            else:
                self._save_left_ms -= t.step_ms
        self._t_ms += t.step_ms
        return frame

    def switch_off(self) -> tuple[bool, bool]:
        """A normal switch-off writes the latches at once, as the last frame showed them.
        Returns what the card holds."""
        self.saved = self._shown
        return self.saved


# ---------------------------------------------------------------------------
# Named press sequences
# ---------------------------------------------------------------------------

Event = tuple[int, dict[str, Any]]
"""(time in ms, changes). Keys: ``button``, ``arm_high``, ``mode``, ``throttle_us``, and
``power``: "on", "off" (the pilot switches the transmitter off) or "lost" (it loses
power or restarts by itself, and writes nothing)."""


@dataclass(frozen=True)
class Sequence:
    name: str
    purpose: str
    end_ms: int
    events: tuple[Event, ...]
    start: Controls = field(default_factory=Controls)
    saved: tuple[bool, bool] = (False, False)
    arm_seen_low: bool = True
    """False: t = 0 is a start of the transmitter. True: the series begins in a flight
    or on the ground after a normal start, with the arm switch low before t = 0 (B-D16)."""


FLY = Controls(arm_high=True, mode="centre", throttle_us=1500)
"""A flight in GUIDED: arm switch high, mode switch at centre, throttle stick at centre."""
GROUND = Controls(arm_high=False, mode="low", throttle_us=1000)


def _press(t_ms: int, held_ms: int) -> tuple[Event, Event]:
    return (t_ms, {"button": True}), (t_ms + held_ms, {"button": False})


SEQUENCES: tuple[Sequence, ...] = (
    Sequence("flight_no_press", "Control: nothing is pressed.", 5000, (), FLY),
    Sequence("stage_1_press", "Press 1: channel 7 goes high and stays high.", 9000,
             _press(2000, 200), FLY),
    Sequence("stage_1_short_tap", "A 30 ms tap between two ticks still latches stage 1.", 6000,
             _press(2010, 30), FLY),
    Sequence("double_tap", "A panic double tap gives stage 1 only.", 9000,
             (*_press(2000, 100), *_press(2300, 100)), FLY),
    Sequence("tap_then_early_hold", "A second press, held, that ends inside the lockout: "
             "stage 1 only.", 9000, (*_press(2000, 100), *_press(2400, 1200)), FLY),
    Sequence("first_press_held", "The first press is held for 6 s (a stuck button or a tight "
             "grip): stage 1 only.", 12000, _press(2000, 6000), FLY),
    Sequence("second_press_across_lockout", "A second press reaches the hold time inside the "
             "lockout and stays down past it: no stage 2. A third press gives stage 2.", 14000,
             (*_press(2000, 100), *_press(3000, 3000), *_press(8000, 1000)), FLY),
    Sequence("stage_1_then_stage_2", "Press 1, then press 2 held for 1 s after the lockout: "
             "channel 5 goes low and stays low.", 12000,
             (*_press(2000, 200), *_press(6000, 1000)), FLY),
    Sequence("second_press_too_short", "Press 2 is held for 0.3 s: no stage 2.", 10000,
             (*_press(2000, 200), *_press(6000, 300)), FLY),
    Sequence("arm_switch_stop", "The arm switch alone: channel 5 goes low at once. No latch.",
             8000, ((2000, {"arm_high": False}),), FLY),
    Sequence("stage_1_then_arm_switch", "Stage 1, then the arm switch: channel 5 low at once.",
             9000, (*_press(2000, 200), (4000, {"arm_high": False})), FLY),
    Sequence("stage_2_arm_switch_cycled", "Stage 2 is latched. With the throttle low the arm "
             "switch goes low for 2 s and high again: channel 5 stays low.", 16000,
             (*_press(2000, 200), *_press(6000, 1000), (8500, {"throttle_us": 1000}),
              (9000, {"arm_high": False}), (11000, {"arm_high": True})), FLY),
    Sequence("reset_on_the_ground", "Stage 2 is latched. Arm switch low and throttle low for "
             "the reset time: both latches clear. Then the arm switch arms again.", 24000,
             (*_press(2000, 200), *_press(6000, 1000), (9000, {"arm_high": False}),
              (9500, {"throttle_us": 1000}), (20000, {"arm_high": True})), FLY),
    Sequence("reset_blocked_by_throttle", "As above, but the throttle stick stays at centre: "
             "no reset.", 20000,
             (*_press(2000, 200), (5000, {"arm_high": False})), FLY),
    Sequence("reset_blocked_by_button", "Arm switch low and throttle low, but the button is "
             "down: no reset, and no stage 2.", 20000,
             ((2000, {"button": True}), (3000, {"arm_high": False, "throttle_us": 1000})), FLY),
    Sequence("ground_button_test", "On the ground with the arm switch low: a press latches "
             "stage 1, and it clears by itself after the reset time.", 14000,
             _press(2000, 200), GROUND),
    Sequence("power_on_arm_low", "Normal power-on: idle, channel 5 low.", 4000, (), GROUND,
             arm_seen_low=False),
    Sequence("power_on_arm_high", "Power-on with the arm switch high: channel 5 is high from "
             "the first frame. The transmitter cannot know that it is not in flight. By B-D16 "
             "it comes up in stage 1: channel 7 is high from the first frame too.", 4000,
             (), replace(GROUND, arm_high=True), arm_seen_low=False),
    Sequence("power_on_button_stuck", "Power-on with the button down: stage 1 at once, no "
             "reset and no stage 2 while it stays down.", 12000, (),
             replace(GROUND, button=True), arm_seen_low=False),
    Sequence("power_on_latches_saved", "Power-on with both latches on the card: channel 7 "
             "high and channel 5 low until the reset time has passed.", 12000,
             ((1000, {"arm_high": True}), (2000, {"arm_high": False})), GROUND, (True, True),
             arm_seen_low=False),
    Sequence("power_on_arm_high_then_reset", "Power-on with the arm switch high: stage 1 by "
             "B-D16. Then the arm switch goes low with the throttle low: the reset clears "
             "stage 1 after the reset time. The arm switch high again gives channel 5 high and "
             "no new stage 1.", 16000,
             ((2000, {"arm_high": False}), (12000, {"arm_high": True})),
             replace(GROUND, arm_high=True), arm_seen_low=False),
    Sequence("tx_restart_idle", "The transmitter restarts in a flight with no stop. By B-D16 it "
             "comes back in stage 1: channel 7 high and channel 5 high.", 12000,
             ((3000, {"power": "lost"}), (7000, {"power": "on"})), FLY),
    Sequence("tx_restart_stage_1_kept", "The transmitter restarts 8 s after press 1: the latch "
             "was saved, and channel 7 is high again when it comes back.", 20000,
             (*_press(2000, 200), (10000, {"power": "lost"}), (14000, {"power": "on"})), FLY),
    Sequence("tx_restart_stage_1_lost", "The transmitter restarts 2 s after press 1: the latch "
             "was not saved yet. By B-D16 it comes back in stage 1, because the arm switch is "
             "high: channel 7 is high in the first frame. The press 4 s after the restart is "
             "held for 1 s. It is the first press after the start, so it gives no stage 2: "
             "channel 5 stays high.", 20000,
             (*_press(2000, 200), (4000, {"power": "lost"}), (8000, {"power": "on"}),
              *_press(12000, 1000)), FLY),
    Sequence("tx_restart_stage_2_kept", "The transmitter restarts 8 s after stage 2: channel 5 "
             "is low again when it comes back.", 24000,
             (*_press(2000, 200), *_press(6000, 1000), (15000, {"power": "lost"}),
              (19000, {"power": "on"})), FLY),
    Sequence("tx_restart_stage_2_lost", "Both stages from the button, then the transmitter "
             "restarts 1.4 s after stage 2: neither latch was saved. The arm switch stays high. "
             "By B-D16 it comes back in stage 1: channel 7 high, and channel 5 high again "
             "(B-F84).", 16000,
             (*_press(2000, 200), *_press(6000, 1000), (8000, {"power": "lost"}),
              (12000, {"power": "on"})), FLY),
    Sequence("tx_restart_stage_2_lost_arm_low", "As above, but the pilot sets the arm switch "
             "to disarmed after the siren, as the pilot's rule says. The transmitter comes back "
             "with channel 5 low and channel 7 low: a start with the arm switch low is not "
             "stage 1.", 16000,
             (*_press(2000, 200), *_press(6000, 1000), (7000, {"arm_high": False}),
              (8000, {"power": "lost"}), (12000, {"power": "on"})), FLY),
    Sequence("tx_watchdog_restart_stage_1", "A fast restart 1 s after press 1, as after a "
             "watchdog reset: no frames for 0.3 s (a guess). The latch was not saved. By B-D16 "
             "channel 7 is high again in the first frame back.", 8000,
             (*_press(2000, 200), (3000, {"power": "lost"}), (3300, {"power": "on"})), FLY),
    Sequence("tx_off_and_on_stage_1", "The pilot switches the transmitter off 1 s after press "
             "1 and on again: a normal switch-off saves the latch.", 14000,
             (*_press(2000, 200), (3200, {"power": "off"}), (8000, {"power": "on"})), FLY),
    Sequence("mode_switch_moved_in_stage_1", "Stage 1, then the pilot moves the mode switch: "
             "channel 6 follows the switch and channel 7 stays high.", 12000,
             (*_press(2000, 200), (5000, {"mode": "low"}), (8000, {"mode": "high"})), FLY),
)


def trace(seq: Sequence, contract: dict[str, Any]) -> list[tuple[int, Controls, Frame | None]]:
    """(time in ms, controls, frame) for each step from 0 to ``end_ms``. The frame is
    ``None`` while the transmitter has no power."""
    timing = Timing.from_contract(contract)
    events = sorted(seq.events, key=lambda e: e[0])
    for t_ms, _ in events:
        if t_ms % timing.step_ms or not 0 <= t_ms < seq.end_ms:
            raise ValueError(f"{seq.name}: event time {t_ms} ms")
    controls = seq.start
    logic: StopLogic | None = StopLogic(
        timing, contract["values_us"], seq.saved, arm_seen_low=seq.arm_seen_low
    )
    saved = seq.saved
    out: list[tuple[int, Controls, Frame | None]] = []
    todo = list(events)
    for t_ms in range(0, seq.end_ms + timing.step_ms, timing.step_ms):
        while todo and todo[0][0] == t_ms:
            change = dict(todo.pop(0)[1])
            power = change.pop("power", None)
            controls = replace(controls, **change)
            if power in ("off", "lost"):
                if logic is None:
                    raise ValueError(f"{seq.name}: the transmitter is already off")
                saved = logic.switch_off() if power == "off" else logic.saved
                logic = None
            elif power == "on":
                logic = StopLogic(timing, contract["values_us"], saved)
            elif power is not None:
                raise ValueError(f"{seq.name}: power {power!r}")
        out.append((t_ms, controls, None if logic is None else logic.step(controls)))
    return out


def run(seq: Sequence, contract: dict[str, Any]) -> list[list[int | None]]:
    """Rows ``[t_ms, ch5, ch6, ch7]`` for each moment a value changes, from 0 to
    ``end_ms``. ``None`` means that the transmitter sends nothing."""
    rows: list[list[int | None]] = []
    for t_ms, _, frame in trace(seq, contract):
        row = [t_ms, None, None, None] if frame is None else [t_ms, frame.ch5, frame.ch6, frame.ch7]
        if not rows or rows[-1][1:] != row[1:]:
            rows.append(row)
    return rows


def build_fixture(contract_file: Path = CONTRACT_FILE) -> dict[str, Any]:
    contract = load_contract(contract_file)
    return {
        "what": "Channel series that the transmitter is designed to send (B-D13). Written "
        "by v2/deploy/radio/estop_reference.py, our model of the logic. Not recorded "
        "from a radio. Nothing is Measured.",
        "contract_sha256": hashlib.sha256(contract_file.read_bytes()).hexdigest(),
        "columns": ["t_ms", "ch5_us", "ch6_us", "ch7_us"],
        "null_means": "the transmitter sends nothing",
        "sequences": [
            {
                "name": seq.name,
                "purpose": seq.purpose,
                "end_ms": seq.end_ms,
                "start": {
                    "button": seq.start.button,
                    "arm_high": seq.start.arm_high,
                    "mode": seq.start.mode,
                    "throttle_us": seq.start.throttle_us,
                    "saved_stage_1": seq.saved[0],
                    "saved_stage_2": seq.saved[1],
                    "arm_seen_low": seq.arm_seen_low,
                },
                "events": [[t, change] for t, change in sorted(seq.events, key=lambda e: e[0])],
                "series": run(seq, contract),
            }
            for seq in SEQUENCES
        ],
    }


def fixture_text() -> str:
    return json.dumps(build_fixture(), indent=1, sort_keys=True) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("command", choices=("write", "check"))
    parser.add_argument("--out", type=Path, default=FIXTURE_FILE)
    args = parser.parse_args(argv)
    text = fixture_text()
    if args.command == "write":
        args.out.write_text(text, encoding="utf-8")
        print(f"wrote {args.out} ({len(SEQUENCES)} sequences)")
        return 0
    if not args.out.is_file() or args.out.read_text(encoding="utf-8") != text:
        print(f"{args.out} is out of date: run 'estop_reference.py write'")
        return 1
    print(f"{args.out} is up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
