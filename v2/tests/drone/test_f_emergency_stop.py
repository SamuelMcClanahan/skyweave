"""F series: the pilot's emergency stop in two stages (decisions B-D10, B-D12 to B-D15,
DRONE_CONTRACTS_D0.md §11.4; findings B-F46, B-F55 to B-F59, B-F65 to B-F74, B-F86, B-F90
and B-F91).

The setting lives in the FC parameter baseline (``v2/deploy/fc/skyweave_cone_x.param``).
Stage 1 (B-D12): ``RC7_OPTION 18`` (LAND Mode), with ``FS_OPTIONS 24`` and
``PILOT_THR_BHV 0`` so that a failsafe or a stick does not end the landing. Stage 2
(B-D10): ``RC5_OPTION 165`` (Arm / Emergency Motor Stop) and ``DISARM_DELAY 10``.
Nothing in fc_link changes, and nothing here writes a parameter: the SITL tests give the
lines to SITL in its launch defaults file ([F1]).

Fast tier: lint rules R07, R08, R11 and R21 to R26 of ``check_params.py`` discriminate.
R23 holds ``RC_OPTIONS`` 8738 since B-D14 (bit 1: the FC ignores RC overrides). R26 holds
``FLTMODE_GCSBLOCK`` 16 (B-D15: MAVLink cannot select GUIDED).
Each fails on the values the baseline had before its decision and on near misses, and on
nothing else.

Slow tier (pinned ArduCopter 4.7.0 SITL). The radio is SITL's own RC input port, and the
defaults file holds the same baseline lines in each test: the switch lines, the radio
lines, the companion-loss lines and the fence option (B-F59, B-F86). Each bound on a time
is on the FC's own clock (``time_boot_ms`` / ``time_usec`` of the frames the test reads);
wall-clock waits are process control only (testing doctrine, rule 8). Stage 2: with the
arm switch low the FC refuses the arm that fc_link itself writes ([M12]); with the switch
high it accepts it; switch low in a hover stops the motors, and the FC then disarms by
itself after half of ``DISARM_DELAY``. Stage 1: the LAND switch in a GUIDED hover gives
LAND; the landing continues when fc_link's heartbeat stops; the FC disarms by itself on
the ground. The transmitter's series (B-D13): two series of the fixture
``f_radio_estop_sequences.json`` are played by name, and the FC must go to LAND when
channel 7 goes high and stop the motors when channel 5 goes low. RC overrides (B-D14): a
stand-in for a faulty Cubie on SERIAL1 (system 1) and a ground station (system 255) send
``RC_CHANNELS_OVERRIDE`` that holds channel 7 low and channel 5 high; the override does not
arm, and both stages act while the overrides run. GUIDED over MAVLink (B-D15): a GUIDED
mode command from system 1 and from system 255 is refused, on the ground, in RTL and in a
stage 1 landing; the mode switch still selects GUIDED; RTL and LAND over MAVLink pass.
"""

from __future__ import annotations

import importlib.util
import json
import socket
import struct
import sys
import time
from collections.abc import Callable
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.fc_link import FcLink, MavTransport
from skyweave2.drone.sitl import PilotLink, SitlInstance, SitlPaths, free_instance
from skyweave2.drone.types import FcRequest, FcRequestKind
from skyweave2.drone.vehicle_state import ARDUCOPTER_MODES, LinkConfig

FC_DIR = Path(__file__).resolve().parents[2] / "deploy" / "fc"
BASELINE = FC_DIR / "skyweave_cone_x.param"

SWITCH_LINES = ("RC5_OPTION", "RC7_OPTION", "DISARM_DELAY")
"""The baseline lines B-D10 set. B-D12 changes the value of ``RC7_OPTION``."""

STAGE1_LINES = (
    "PILOT_THR_BHV",
    "FS_GCS_ENABLE",
    "FS_GCS_TIMEOUT",
    "MAV_GCS_SYSID",
    "MAV_GCS_SYSID_HI",
    "FS_OPTIONS",
)
"""The companion-loss lines of B-D5 with the ``FS_OPTIONS`` value of B-D12, and the
throttle-stick line."""

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "f_radio_estop_sequences.json"
"""The transmitter's channel series (B-D13, ``v2/deploy/radio/estop_reference.py``)."""

RADIO_LINES = (
    "FLTMODE_CH",
    "FLTMODE1",
    "FLTMODE2",
    "FLTMODE3",
    "FLTMODE4",
    "FLTMODE5",
    "FLTMODE6",
    "RC6_OPTION",
    "RC8_OPTION",
    "ARMING_RUDDER",
    "GUID_OPTIONS",
    "FLTMODE_GCSBLOCK",
)
"""The other baseline radio lines the SITL test loads. SITL's ``copter.parm`` has the
mode switch on channel 5; the baseline has it on channel 6, and channel 5 is the arm
switch. ``FLTMODE_GCSBLOCK`` (B-D15) blocks GUIDED over MAVLink only; each test here
selects GUIDED with the mode switch."""

FAILSAFE_LINES = ("RC_OPTIONS", "FS_THR_ENABLE", "FS_THR_VALUE", "RC_FS_TIMEOUT", "FENCE_OPTIONS")
"""The receiver options, the radio failsafe and the fence option of the baseline."""

SITL_LINES = (*SWITCH_LINES, *RADIO_LINES, *STAGE1_LINES, *FAILSAFE_LINES)
"""The baseline lines that each slow test here gives to SITL. The whole file cannot be
a defaults file for these flights: its battery, sensor and tuning lines change how
SITL itself runs (fc README section 10)."""

ARM_SWITCH_CHANNEL = 5
MODE_SWITCH_CHANNEL = 6
LAND_SWITCH_CHANNEL = 7
SWITCH_LOW_PWM, SWITCH_HIGH_PWM = 1000, 2000
MODE_GUIDED_PWM = 1500  # the centre slot of the baseline's mode switch (lint rule R04)
THROTTLE_CHANNEL = 3
THROTTLE_CENTRE_PWM = 1500
RADIO_FAILSAFE_PWM = 900  # below FS_THR_VALUE: the FC's radio failsafe
SWITCH_LOW_BELOW, SWITCH_HIGH_ABOVE = 1200, 1800  # ArduCopter 4.7.0, RC_Channel.h
EKF_GPS_TIMEOUT_S = 90.0
PROOF_TIMEOUT_S = 20.0


def _check_params() -> ModuleType:
    """``check_params.py`` is a script beside the parameter file, not a package module."""
    spec = importlib.util.spec_from_file_location("fc_check_params", FC_DIR / "check_params.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # its dataclass looks the module up while it loads
    spec.loader.exec_module(module)
    return module


# ---------------------------------------------------------------------------
# Fast tier
# ---------------------------------------------------------------------------


def _failing_rules(change: dict[str, float | None]) -> list[str]:
    """The lint rules that fail on the baseline with ``change`` applied. ``None`` takes the
    line out of the file. The baseline itself must hold every rule."""
    module = _check_params()
    good = module.parse_param_file(BASELINE)
    assert [rid for rid, _, fn in module.RULES if fn(good) is not None] == []
    bad = {**good, **{k: v for k, v in change.items() if v is not None}}
    for name in (k for k, v in change.items() if v is None):
        del bad[name]
    return [rid for rid, _, fn in module.RULES if fn(bad) is not None]


@pytest.mark.parametrize(
    ("change", "rules"),
    [
        # R07: the values before B-D10, one at a time and together. Channel 7 is the
        # stage 1 switch since B-D12, so a wrong value there fails R21 too.
        ({"RC5_OPTION": 0.0}, ["R07"]),  # no arm switch, so no stop
        ({"RC7_OPTION": 31.0}, ["R07", "R21"]),  # the old stop: it clears a stop of 165 (B-F46)
        ({"DISARM_DELAY": None}, ["R07"]),  # not in the file: an old value on the FC stays
        ({"RC5_OPTION": 0.0, "RC7_OPTION": 31.0, "DISARM_DELAY": None}, ["R07", "R21"]),
        # R07: near misses.
        ({"RC5_OPTION": 153.0}, ["R07"]),  # ArmDisarm: a MAVLink arm passes with the switch low
        ({"RC5_OPTION": 31.0}, ["R07"]),  # a stop that arms nothing and does not disarm
        ({"RC7_OPTION": None}, ["R21"]),  # not in the file: an old 31 on the FC stays
        ({"RC9_OPTION": 31.0}, ["R07", "R25"]),  # option 31 on any channel shares the stop flag
        ({"DISARM_DELAY": 0.0}, ["R07"]),  # the FC never disarms by itself
        ({"DISARM_DELAY": 9.0}, ["R07"]),
        ({"DISARM_DELAY": 11.0}, ["R07"]),
        # R08: a second switch that arms, and transmitter arming in GUIDED. Channel 9 has
        # no function in the channel plan, so an option there fails R25 too (B-F86).
        ({"RC9_OPTION": 165.0}, ["R08", "R25"]),
        ({"RC9_OPTION": 153.0}, ["R08", "R25"]),
        ({"RC9_OPTION": 154.0}, ["R08", "R25"]),
        ({"RC9_OPTION": 41.0}, ["R08", "R25"]),
        ({"GUID_OPTIONS": 1.0}, ["R08"]),
    ],
)
def test_bd10_lint_rules_discriminate(change: dict[str, float | None], rules: list[str]) -> None:
    """B-D10 (R07, R08): the baseline holds every lint rule, and each wrong switch value
    fails exactly its own rules. ``None`` takes the line out of the file."""
    assert _failing_rules(change) == rules


@pytest.mark.parametrize(
    ("change", "rules"),
    [
        # The three values before B-D12, one at a time and together.
        ({"RC7_OPTION": 0.0}, ["R21"]),  # no stage 1 switch
        ({"FS_OPTIONS": 16.0}, ["R11"]),  # a failsafe changes a landing into RTL (B-F38, B-F67)
        ({"PILOT_THR_BHV": None}, ["R22"]),  # not in the file: an old value on the FC stays
        ({"RC7_OPTION": 0.0, "FS_OPTIONS": 16.0, "PILOT_THR_BHV": None}, ["R11", "R21", "R22"]),
        # R21: near misses.
        ({"RC7_OPTION": 4.0}, ["R21"]),  # the RTL option: a mode switch, not a landing
        ({"RC9_OPTION": 18.0}, ["R21", "R25"]),  # a second LAND switch: one cancels the other
        # R11: near misses around bits 3 and 4.
        ({"FS_OPTIONS": 8.0}, ["R11"]),  # bit 4 gone: companion loss takes ALT_HOLD (B-F34)
        ({"FS_OPTIONS": 28.0}, ["R11"]),  # bit 2: a radio failsafe would continue in GUIDED
        ({"FS_OPTIONS": 56.0}, ["R11"]),  # bit 5: an option nobody chose
        # R22: bit 1 cancels a landing (B-F72). Bit 0 alone (a sprung throttle stick) is
        # the owner's choice and fails nothing.
        ({"PILOT_THR_BHV": 2.0}, ["R22"]),
        ({"PILOT_THR_BHV": 3.0}, ["R22"]),
        ({"PILOT_THR_BHV": 1.0}, []),
    ],
)
def test_bd12_lint_rules_discriminate(change: dict[str, float | None], rules: list[str]) -> None:
    """B-D12 (R11, R21, R22): each wrong stage 1 value fails exactly its own rules, and a
    value the decision does not touch fails none."""
    assert _failing_rules(change) == rules


@pytest.mark.parametrize(
    ("change", "rules"),
    [
        # R23: RC_OPTIONS is the baseline value and no other. The first three are the files
        # that the review of PR #17 saw pass the lint.
        ({"RC_OPTIONS": 8737.0}, ["R23"]),  # bit 0: the FC ignores the receiver, no stop at all
        ({"RC_OPTIONS": 8864.0}, ["R23"]),  # bit 7: a reversed switch reads low as high
        ({"RC_OPTIONS": 8740.0}, ["R23"]),  # bit 2: the receiver's failsafe bit is ignored
        ({"RC_OPTIONS": 8736.0}, ["R23"]),  # bit 1 gone: the FC takes RC overrides (B-D14)
        ({"RC_OPTIONS": 32.0}, ["R23"]),  # the firmware default: the CRSF bits are gone
        ({"RC_OPTIONS": None}, ["R23"]),  # not in the file: an old value on the FC stays
        # R24: after a fence action the mode stays free (bit 0 refuses LAND, B-F86).
        ({"FENCE_OPTIONS": None}, ["R24"]),  # the file before the review: an old value stays
        ({"FENCE_OPTIONS": 1.0}, ["R24"]),
        ({"FENCE_OPTIONS": 3.0}, ["R24"]),
        ({"FENCE_OPTIONS": 4.0}, []),  # bit 2 (notify on a margin breach) locks nothing
        # R25: no FC function on a channel that the channel plan does not use. The four
        # options on channel 9 are the ones the review saw pass.
        ({"RC9_OPTION": 32.0}, ["R25"]),  # Motor Interlock
        ({"RC9_OPTION": 4.0}, ["R25"]),  # RTL
        ({"RC9_OPTION": 46.0}, ["R25"]),  # RC Override Enable
        ({"RC9_OPTION": 56.0}, ["R25"]),  # LOITER Mode
        ({"RC1_OPTION": 4.0}, ["R25"]),  # a function on a stick channel
        ({"RC16_OPTION": 55.0}, ["R25"]),  # GUIDED Mode from a spare channel
        ({"RC9_OPTION": 0.0}, []),  # "Do Nothing" on a spare channel is no function
    ],
)
def test_bf86_lint_rules_discriminate(change: dict[str, float | None], rules: list[str]) -> None:
    """B-F86 (R23, R24, R25): each file that the review of PR #17 saw pass the lint now
    fails exactly its own rule, and a value that harms no stage fails none."""
    assert _failing_rules(change) == rules


@pytest.mark.parametrize(
    ("change", "rules"),
    [
        # R23 after B-D14: 8738 exactly. The value before the decision fails.
        ({"RC_OPTIONS": 8736.0}, ["R23"]),  # bit 1 gone: a Cubie fault can block both stages
        ({"RC_OPTIONS": 34.0}, ["R23"]),  # bit 1 on the firmware default: the CRSF bits are gone
        # Near misses: one more bit on 8738.
        ({"RC_OPTIONS": 8739.0}, ["R23"]),  # bit 0: the FC ignores the receiver
        ({"RC_OPTIONS": 8742.0}, ["R23"]),  # bit 2: the receiver's failsafe bit is ignored
        ({"RC_OPTIONS": 8866.0}, ["R23"]),  # bit 7: a reversed switch reads low as high
        ({"RC_OPTIONS": 8738.5}, ["R23"]),  # not a bitmask
        # RC_OVERRIDE_TIME has no rule (B-F90): with bit 1 the FC uses no override value.
        ({"RC_OVERRIDE_TIME": -1.0}, []),  # "never time out" (B-F86): no effect with bit 1
        ({"RC_OVERRIDE_TIME": 0.0}, []),
    ],
)
def test_bd14_lint_rule_r23_holds_the_override_bit(
    change: dict[str, float | None], rules: list[str]
) -> None:
    """B-D14 (R23): the baseline holds ``RC_OPTIONS`` 8738 (bit 1, "Ignore MAVLink
    Overrides"); 8736, the value before the decision, fails, and so does each value with
    one bit more. ``RC_OVERRIDE_TIME`` fails no rule, because bit 1 makes it unused."""
    assert _failing_rules(change) == rules


@pytest.mark.parametrize(
    ("change", "rules"),
    [
        # The file before B-D15: no line, so an old value on the FC stays.
        ({"FLTMODE_GCSBLOCK": None}, ["R26"]),
        ({"FLTMODE_GCSBLOCK": 0.0}, ["R26"]),  # the firmware default: MAVLink selects GUIDED
        # Wrong bits for GUIDED.
        ({"FLTMODE_GCSBLOCK": 4.0}, ["R26"]),  # bit 2 (ALT_HOLD): the mode number 4 as a value
        ({"FLTMODE_GCSBLOCK": 32.0}, ["R26"]),  # bit 5 (LOITER)
        ({"FLTMODE_GCSBLOCK": 32768.0}, ["R26"]),  # bit 15 (GUIDED_NOGPS), not GUIDED
        # The GUIDED bit and more: only GUIDED is decided (B-D15, B-F91).
        ({"FLTMODE_GCSBLOCK": 17.0}, ["R26"]),  # and STABILIZE
        ({"FLTMODE_GCSBLOCK": 32784.0}, ["R26"]),  # and GUIDED_NOGPS
        ({"FLTMODE_GCSBLOCK": 16777200.0}, ["R26"]),  # bits 4 to 23: the scratch value of B-F69
        ({"FLTMODE_GCSBLOCK": 16.5}, ["R26"]),  # not a bitmask
        ({"FLTMODE_GCSBLOCK": -16.0}, ["R26"]),
    ],
)
def test_bd15_lint_rule_r26_blocks_guided_over_mavlink(
    change: dict[str, float | None], rules: list[str]
) -> None:
    """B-D15 (R26): the baseline holds ``FLTMODE_GCSBLOCK`` 16 (bit 4, GUIDED); a file with
    no line, the firmware default, a wrong bit, or the GUIDED bit with others fails."""
    assert _failing_rules(change) == rules


# ---------------------------------------------------------------------------
# Slow tier: the pinned SITL
# ---------------------------------------------------------------------------


class RcPort:
    """SITL's own RC input port (UDP 5501 + 10 x instance; 16 values of 2 bytes): a
    receiver input, no MAVLink. With the companion-loss lines the FC ignores an RC
    override from system 255 and takes one from system 1 for the companion (B-F59), so
    a test that has those lines plays the radio here."""

    def __init__(self, instance: int) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._addr = ("127.0.0.1", 5501 + 10 * instance)
        # Sticks at centre, throttle low; arm, mode, LAND and approve switches low.
        self.pwm = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000] + [1000] * 8
        self._next_s = 0.0

    def set(self, channel: int, pwm: int) -> None:
        self.pwm[channel - 1] = pwm
        self._next_s = 0.0

    def pump(self) -> None:
        now = time.monotonic()
        if now >= self._next_s:
            self._sock.sendto(struct.pack("<16H", *self.pwm), self._addr)
            self._next_s = now + 0.05

    def close(self) -> None:
        self._sock.close()


class FcWatch:
    """What the FC reports on SERIAL0, each with the FC's own time in ms, so that a test
    bounds no time on the wall clock (testing doctrine, rule 8). ``RC_CHANNELS`` and
    ``GLOBAL_POSITION_INT`` carry ``time_boot_ms`` and ``SERVO_OUTPUT_RAW`` carries
    ``time_usec``; a ``HEARTBEAT`` carries no time and gets the newest FC time seen, which
    is at most one 20 ms frame old. Call :meth:`pump` after each ``PilotLink.poll``."""

    STREAMS = (
        (mavlink2.MAVLINK_MSG_ID_RC_CHANNELS, 50.0),
        (mavlink2.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 50.0),
        (mavlink2.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10.0),
        (mavlink2.MAVLINK_MSG_ID_HEARTBEAT, 10.0),
    )

    def __init__(self, pilot: PilotLink) -> None:
        self.pilot = pilot
        self.fc_ms = 0
        self.rc: list[tuple[int, tuple[int, ...]]] = []  # (FC ms, channels 1 to 8)
        self.motors: list[tuple[int, tuple[int, ...]]] = []  # (FC ms, outputs 1 to 4)
        self.modes: list[tuple[int, str | None]] = []  # on change
        self.armed: list[tuple[int, bool]] = []  # on change
        self.alt_m: float | None = None
        self._next_request_s = 0.0

    def pump(self) -> None:
        latest = self.pilot.latest
        rc, out, pos = (
            latest.get(k) for k in ("RC_CHANNELS", "SERVO_OUTPUT_RAW", "GLOBAL_POSITION_INT")
        )
        now = time.monotonic()
        if None in (rc, out, pos) and now >= self._next_request_s:
            self.pilot.heartbeat()  # one request can be lost early in the boot
            for msg_id, hz in self.STREAMS:
                self.pilot.request_interval(msg_id, hz)
            self._next_request_s = now + 2.0
        if rc is not None and (not self.rc or rc.time_boot_ms != self.rc[-1][0]):
            self.fc_ms = max(self.fc_ms, int(rc.time_boot_ms))
            chans = tuple(int(getattr(rc, f"chan{i}_raw")) for i in range(1, 9))
            self.rc.append((int(rc.time_boot_ms), chans))
        if out is not None and (not self.motors or out.time_usec // 1000 != self.motors[-1][0]):
            self.fc_ms = max(self.fc_ms, int(out.time_usec // 1000))
            outs = (out.servo1_raw, out.servo2_raw, out.servo3_raw, out.servo4_raw)
            self.motors.append((int(out.time_usec // 1000), outs))
        if pos is not None:
            self.fc_ms = max(self.fc_ms, int(pos.time_boot_ms))
            self.alt_m = pos.relative_alt / 1000.0
        mode, armed = self.pilot.mode, self.pilot.armed
        if mode is not None and (not self.modes or mode != self.modes[-1][1]):
            self.modes.append((self.fc_ms, mode))
        if armed is not None and (not self.armed or armed != self.armed[-1][1]):
            self.armed.append((self.fc_ms, armed))

    def channel_read_ms(self, channel: int, ok: Callable[[int], bool], since_ms: int) -> int | None:
        """FC time of the first ``RC_CHANNELS`` at or after ``since_ms`` whose channel holds."""
        return next((t for t, v in self.rc if t >= since_ms and ok(v[channel - 1])), None)

    def mode_ms(self, name: str, since_ms: int) -> int | None:
        return next((t for t, m in self.modes if t >= since_ms and m == name), None)

    def armed_ms(self, value: bool, since_ms: int) -> int | None:
        return next((t for t, a in self.armed if t >= since_ms and a is value), None)

    def motors_ms(self, outputs: tuple[int, ...], since_ms: int) -> int | None:
        return next((t for t, v in self.motors if t >= since_ms and v == outputs), None)

    def modes_since(self, since_ms: int) -> list[str | None]:
        return [m for t, m in self.modes if t >= since_ms]


CUBIE_SYSID, CUBIE_COMPID = 1, 191
"""The system ID and component of fc_link's ``HEARTBEAT`` ([F1] (c), B-F3)."""

OVERRIDE_HZ = 5.0
"""The rate of the stand-in's overrides, as in B-F73."""


def _override(ch5: int, ch7: int) -> Any:
    """An ``RC_CHANNELS_OVERRIDE`` of channels 5 and 7 only. 65535 leaves channels 1 to 8
    alone, 0 leaves channels 9 to 18 alone (MAVLink)."""
    vals = [65535] * 8 + [0] * 10
    vals[ARM_SWITCH_CHANNEL - 1], vals[LAND_SWITCH_CHANNEL - 1] = ch5, ch7
    return mavlink2.MAVLink_rc_channels_override_message(1, 1, *vals)


class CubieStandIn:
    """A stand-in for a faulty Cubie on SERIAL1, where the Cubie is wired: it sends the
    ``HEARTBEAT`` of fc_link (system 1, component 191) at 1 Hz, and what no code of ours
    sends. Its heartbeat keeps the companion-loss failsafe quiet, as a live Cubie does."""

    def __init__(self, endpoint: str) -> None:
        self._transport = MavTransport(endpoint, timeout_s=5.0)
        self._mav = mavlink2.MAVLink(None, srcSystem=CUBIE_SYSID, srcComponent=CUBIE_COMPID)
        self._parser = mavlink2.MAVLink(None)
        self._parser.robust_parsing = True
        self.acks: list[tuple[int, int]] = []  # (command, result) of each COMMAND_ACK
        self.override: Any = None  # sent at OVERRIDE_HZ while set
        self.overrides_sent = 0
        self._next_beat_s = 0.0
        self._next_override_s = 0.0

    def send(self, msg: Any) -> None:
        self._transport.send(bytes(msg.pack(self._mav)))

    def pump(self) -> None:
        for msg in self._parser.parse_buffer(self._transport.recv()) or []:
            if msg.get_type() == "COMMAND_ACK":
                self.acks.append((int(msg.command), int(msg.result)))
        now = time.monotonic()
        if now >= self._next_beat_s:
            self.send(
                self._mav.heartbeat_encode(
                    mavlink2.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavlink2.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    mavlink2.MAV_STATE_ACTIVE,
                )
            )
            self._next_beat_s = now + 1.0
        if self.override is not None and now >= self._next_override_s:
            self.send(self.override)
            self.overrides_sent += 1
            self._next_override_s = now + 1.0 / OVERRIDE_HZ

    def set_mode(self, name: str) -> None:
        """A mode command as fc_link writes one (``MAV_CMD_DO_SET_MODE``), to any mode."""
        self.send(_set_mode_command(name))

    def close(self) -> None:
        self._transport.close()


def _mode_number(name: str) -> int:
    return {v: k for k, v in ARDUCOPTER_MODES.items()}[name]


def _set_mode_command(name: str) -> Any:
    flag = float(mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
    return mavlink2.MAVLink_command_long_message(
        1, 1, mavlink2.MAV_CMD_DO_SET_MODE, 0, flag, float(_mode_number(name)), 0, 0, 0, 0, 0
    )


def _set_mode_message(name: str) -> Any:
    """The other MAVLink path to a mode change: the ``SET_MODE`` message."""
    flag = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    return mavlink2.MAVLink_set_mode_message(1, flag, _mode_number(name))


def _wait_fc(
    pilot: PilotLink,
    watch: FcWatch,
    pump: Callable[[], None],
    done: Callable[[], bool],
    fc_s: float,
) -> bool:
    """Run ``pump`` until ``done()`` or until ``fc_s`` of FC time have passed. The wall
    clock only guards against an FC that stopped (process control)."""
    end_ms = watch.fc_ms + int(fc_s * 1000)
    pilot.wait_for(lambda: done() or watch.fc_ms >= end_ms, 3.0 * fc_s + 20.0, pump)
    return done()


def _sitl_lines() -> dict[str, float]:
    params = _check_params().parse_param_file(BASELINE)
    return {name: params[name] for name in SITL_LINES}


def _fly_guided(
    pilot: PilotLink, radio: RcPort, watch: FcWatch, pump: Callable[[], None], alt_m: float
) -> tuple[int, ...]:
    """The pilot's mode switch to GUIDED, arm switch high, then a ground station arms and
    asks for the takeoff. The radio stays on the RC input port. Returns the motor outputs
    that the FC showed while it was disarmed."""
    ok = pilot.wait_for(
        lambda: any("is using GPS" in s for s in pilot.statustext), EKF_GPS_TIMEOUT_S, pump
    )
    assert ok, f"EKF never used GPS; statustext: {pilot.statustext[-10:]}"
    radio.set(MODE_SWITCH_CHANNEL, MODE_GUIDED_PWM)
    assert pilot.wait_for(lambda: pilot.mode == "GUIDED", 10, pump), pilot.mode
    radio.set(ARM_SWITCH_CHANNEL, SWITCH_HIGH_PWM)  # the stop is released; no arm in GUIDED
    assert _wait_fc(pilot, watch, pump, lambda: pilot.armed is True, 1.5) is False
    assert watch.motors
    disarmed_outputs = watch.motors[-1][1]
    armed = False
    for _ in range(10):  # a refused arm (EKF settling) is retried
        pilot.command(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
        pilot.command(mavlink2.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)
        armed = pilot.wait_for(lambda: pilot.armed is True, 3, pump)
        if armed:
            break
    assert armed, f"never armed; statustext: {pilot.statustext[-10:]}"
    assert pilot.wait_for(lambda: (watch.alt_m or 0.0) >= alt_m - 0.5, 45, pump), watch.alt_m
    assert pilot.mode == "GUIDED"
    return disarmed_outputs


@pytest.mark.slow
@pytest.mark.sitl
def test_bd10_sitl_arm_switch_gates_the_companion_arm_and_stops_the_motors_in_flight(
    sitl_paths: SitlPaths, wall_clock: Callable[[], int]
) -> None:
    """B-D10 (stage 2 of B-D12): with the baseline's lines as SITL defaults and the radio on
    SITL's RC input port, (1) while the arm switch is low the FC refuses the
    arm-and-takeoff that fc_link writes ([M12]) and names the stop; (2) switch high in
    GUIDED does not arm by itself (E1-D4) and the same request then arms and takes off;
    (3) a hover longer than ``DISARM_DELAY`` stays armed; (4) switch low in the hover puts
    the motor outputs at their disarmed value while the FC is still armed; (5) the FC
    disarms by itself about half of ``DISARM_DELAY`` later and the motors stay stopped.

    The companion-loss lines of B-D5 are loaded. fc_link is in its SITL mode here, so it
    sends no ``HEARTBEAT`` and the FC's companion-loss failsafe never becomes active
    (B-F35, B-F36). Times are FC time."""
    lines = _sitl_lines()
    half_delay_s = lines["DISARM_DELAY"] / 2.0
    sitl = SitlInstance(sitl_paths, instance=free_instance(), extra_params=lines)
    pilot = sitl.start(timeout_s=60.0)
    radio = RcPort(sitl.instance)
    watch = FcWatch(pilot)
    link = FcLink(sitl.companion_endpoint, wall_clock, LinkConfig(setpoints_enabled=True))

    def pump() -> None:
        link.poll()
        radio.pump()
        watch.pump()

    def arm_and_takeoff() -> bool:
        assert link.request(FcRequest(kind=FcRequestKind.ARM_AND_TAKEOFF, value=5.0))
        return _wait_fc(pilot, watch, pump, lambda: pilot.armed is True, 3.0)

    try:
        link.connect(timeout_s=5.0)
        assert pilot.wait_for(lambda: link.sitl_proven, PROOF_TIMEOUT_S, pump)
        ok = pilot.wait_for(
            lambda: any("is using GPS" in s for s in pilot.statustext), EKF_GPS_TIMEOUT_S, pump
        )
        assert ok, f"EKF never used GPS; statustext: {pilot.statustext[-10:]}"
        radio.set(MODE_SWITCH_CHANNEL, MODE_GUIDED_PWM)  # the pilot's mode switch
        assert pilot.wait_for(lambda: pilot.mode == "GUIDED", 10, pump)
        assert _wait_fc(pilot, watch, pump, lambda: False, 1.5) is False  # GUIDED must hold
        assert pilot.mode == "GUIDED" and watch.motors
        disarmed_outputs = watch.motors[-1][1]

        # (1) Switch low: every arm fc_link asks for is refused, and the FC says why.
        for _ in range(5):
            assert arm_and_takeoff() is False, "armed with the arm switch low"
            if "Arm: Motors Emergency Stopped" in pilot.statustext:
                break
        assert "Arm: Motors Emergency Stopped" in pilot.statustext, pilot.statustext[-10:]

        # (2) Switch high in GUIDED: no arm from the transmitter; then fc_link's arm passes.
        radio.set(ARM_SWITCH_CHANNEL, SWITCH_HIGH_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: pilot.armed is True, 2.0) is False
        assert "Arm: Guided mode not armable" in pilot.statustext, pilot.statustext[-10:]
        armed = False
        for _ in range(10):  # a refused arm (EKF settling) is retried
            armed = arm_and_takeoff()
            if armed:
                break
        assert armed, f"never armed; statustext: {pilot.statustext[-10:]}"
        assert pilot.wait_for(lambda: (watch.alt_m or 0.0) >= 4.5, 45, pump), watch.alt_m

        # (3) Longer than DISARM_DELAY in the hover (FC time): nothing disarms in flight.
        in_flight_s = lines["DISARM_DELAY"] + 1.0
        t_hover = watch.fc_ms
        assert _wait_fc(pilot, watch, pump, lambda: pilot.armed is not True, in_flight_s) is False
        assert watch.fc_ms - t_hover >= in_flight_s * 1000
        assert min(watch.motors[-1][1]) > max(disarmed_outputs) and (watch.alt_m or 0.0) >= 4.5

        # (4) Switch low in the hover: the outputs go to the disarmed value, still armed.
        t_sent = watch.fc_ms
        radio.set(ARM_SWITCH_CHANNEL, SWITCH_LOW_PWM)
        assert _wait_fc(
            pilot, watch, pump, lambda: watch.motors_ms(disarmed_outputs, t_sent) is not None, 3.0
        ), watch.motors[-1]
        t_low = watch.channel_read_ms(ARM_SWITCH_CHANNEL, lambda v: v < SWITCH_LOW_BELOW, t_sent)
        t_stop = watch.motors_ms(disarmed_outputs, t_sent)
        assert t_low is not None and t_stop is not None
        # 0.22 to 0.32 s in the scratch runs (B-F56, B-F70), from the FC's read of the channel.
        assert 0 < t_stop - t_low <= 1000, t_stop - t_low
        assert pilot.armed is True

        # (5) The FC disarms by itself after half of DISARM_DELAY; no output comes back.
        assert _wait_fc(pilot, watch, pump, lambda: pilot.armed is False, half_delay_s + 3.0)
        t_disarm = watch.armed_ms(False, t_low)
        assert t_disarm is not None
        after_s = (t_disarm - t_low) / 1000.0
        assert half_delay_s - 0.5 <= after_s <= half_delay_s + 1.5, after_s
        assert {v for t, v in watch.motors if t >= t_stop} == {disarmed_outputs}
        assert "Disarming motors" in pilot.statustext
    finally:
        link.close()
        radio.close()
        sitl.stop()


@pytest.mark.slow
@pytest.mark.sitl
def test_bd12_sitl_stage1_lands_from_guided_and_the_landing_continues_without_the_companion(
    sitl_paths: SitlPaths, wall_clock: Callable[[], int]
) -> None:
    """B-D12: with the baseline's lines as SITL defaults and the radio on SITL's own RC
    input port, (1) the LAND switch high in a GUIDED hover gives LAND; (2) when fc_link's
    HEARTBEAT then stops, the FC reports "GCS Failsafe - Continuing Landing" and does not
    go to RTL (B-F38, B-F67); (3) the vehicle goes on down, and (4) the FC disarms by
    itself on the ground. From the switch to the disarm the FC shows no mode but LAND.
    Times are FC time."""
    lines = _sitl_lines()
    timeout_s = lines["FS_GCS_TIMEOUT"]
    sitl = SitlInstance(sitl_paths, instance=free_instance(), extra_params=lines)
    pilot = sitl.start(timeout_s=60.0)
    radio = RcPort(sitl.instance)
    watch = FcWatch(pilot)
    link = FcLink(sitl.companion_endpoint, wall_clock, LinkConfig(real_fc=True))
    beat = {"on": True, "next_gcs_s": 0.0}

    def pump() -> None:
        link.poll()
        radio.pump()
        watch.pump()
        if beat["on"]:
            link.maybe_health()  # the companion HEARTBEAT, on the health beat ([F1] (c))
        now = time.monotonic()
        if now >= beat["next_gcs_s"]:
            pilot.heartbeat()  # a ground station that stays connected, system 255
            beat["next_gcs_s"] = now + 1.0

    def texts(needle: str) -> list[str]:
        return [s for s in pilot.statustext if needle in s]

    try:
        link.connect(timeout_s=5.0)
        _fly_guided(pilot, radio, watch, pump, 5.0)
        assert texts("Failsafe") == []

        # (1) Stage 1: the LAND switch. The mode changes; the vehicle stays armed.
        t_sent = watch.fc_ms
        radio.set(LAND_SWITCH_CHANNEL, SWITCH_HIGH_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: pilot.mode == "LAND", 3.0), pilot.mode
        t_high = watch.channel_read_ms(LAND_SWITCH_CHANNEL, lambda v: v > SWITCH_HIGH_ABOVE, t_sent)
        t_land = watch.mode_ms("LAND", t_sent)
        assert t_high is not None and t_land is not None
        # 0.18 to 0.28 s in the scratch runs (B-F68), from the FC's read of the channel.
        assert 0 < t_land - t_high <= 1000, t_land - t_high
        assert pilot.armed is True

        # (2) The companion stops in the landing: the FC keeps the landing.
        beat["on"] = False
        t_off = watch.fc_ms
        assert _wait_fc(pilot, watch, pump, lambda: bool(texts("GCS Failsafe")), timeout_s + 3.0), (
            pilot.statustext[-5:]
        )
        assert texts("GCS Failsafe") == ["GCS Failsafe - Continuing Landing"]
        t_failsafe = watch.fc_ms
        assert t_failsafe - t_off <= (timeout_s + 3.0) * 1000
        alt_at_failsafe = watch.alt_m
        assert alt_at_failsafe is not None and alt_at_failsafe > 1.5, alt_at_failsafe  # in the air

        # (3) It goes on down (0.5 m/s; a failsafe may pause a landing that is under 4 s old).
        lower = alt_at_failsafe - 1.0
        assert _wait_fc(pilot, watch, pump, lambda: (watch.alt_m or 99.0) <= lower, 7.0), (
            watch.alt_m
        )
        assert pilot.mode == "LAND" and pilot.armed is True

        # (4) On the ground the FC disarms by itself. No mode but LAND since the switch.
        assert _wait_fc(pilot, watch, pump, lambda: pilot.armed is False, 25.0), watch.alt_m
        assert (watch.alt_m or 0.0) < 0.5, watch.alt_m
        assert "Disarming motors" in pilot.statustext
        assert watch.modes_since(t_land) == ["LAND"], watch.modes
    finally:
        link.close()
        radio.close()
        sitl.stop()


def _fixture_series(name: str) -> list[list[Any]]:
    """The rows ``[t_ms, ch5, ch6, ch7]`` of one series of the fixture, by name. A row of
    nulls means that the transmitter sends nothing."""
    data = json.loads(FIXTURE.read_text())
    assert data["columns"] == ["t_ms", "ch5_us", "ch6_us", "ch7_us"], data["columns"]
    by_name = {seq["name"]: seq for seq in data["sequences"]}
    assert name in by_name, f"the fixture has no series {name!r}"
    return [list(row) for row in by_name[name]["series"]]


@pytest.mark.slow
@pytest.mark.sitl
@pytest.mark.parametrize(
    ("name", "needs_stop", "needs_gap"),
    [
        ("stage_1_then_stage_2", True, False),  # press 1, then press 2
        ("tx_off_and_on_stage_1", False, True),  # press 1, then the transmitter is off and on
        # B-D16: a restart in a flight with no stop comes back in stage 1. Its only channel 7
        # rise is the first frame after the gap, so the guard below fails if B-D16 is lost.
        ("tx_restart_idle", False, True),
    ],
)
def test_bd13_sitl_the_fc_follows_a_series_of_the_transmitter_fixture(
    name: str, needs_stop: bool, needs_gap: bool, sitl_paths: SitlPaths
) -> None:
    """B-D13 with B-D12: a channel series of the transmitter's reference model, read from
    the fixture by name and played on SITL's RC input port in FC time, with the baseline's
    lines. The test asserts what the FC does at each change that the series holds, not the
    times of the series: (1) channel 7 low to high gives LAND; (2) channel 5 high to low
    puts the motor outputs at their disarmed value, and they stay there while channel 5
    is low; (3) through a gap with no frames a landing continues (``FS_OPTIONS`` bit 3),
    and a first frame back with channel 5 high stops nothing; (4) while channel 7 stays
    high and the mode switch does not move, the FC shows no mode but LAND. In
    ``tx_restart_idle`` (B-D16) the rise of (1) is the first frame after a gap: the FC is
    in RTL from the radio failsafe then, and LAND must still come.

    A gap is played as a radio failsafe (throttle channel below ``FS_THR_VALUE``): this SITL
    setup has no "no frames" input. No companion runs, so the companion-loss failsafe is
    not active (B-F35)."""
    rows = _fixture_series(name)
    live = [row for row in rows if row[1] is not None]
    rises = sum(
        a[3] < SWITCH_LOW_BELOW and b[3] > SWITCH_HIGH_ABOVE
        for a, b in zip(live, live[1:], strict=False)
    )
    stops = sum(
        a[1] > SWITCH_HIGH_ABOVE and b[1] < SWITCH_LOW_BELOW
        for a, b in zip(live, live[1:], strict=False)
    )
    gaps = sum(row[1] is None for row in rows)
    # The series must still hold what this test is for (the press logic can change).
    assert rises >= 1, f"{name}: no channel 7 low to high"
    assert stops >= 1 or not needs_stop, f"{name}: no channel 5 high to low"
    assert gaps >= 1 or not needs_gap, f"{name}: no gap"
    lines = _sitl_lines()
    module = _check_params()
    first = rows[0]
    assert first[1] is not None and first[1] > SWITCH_HIGH_ABOVE and first[3] < SWITCH_LOW_BELOW
    assert lines[f"FLTMODE{module._flight_mode_slot(first[2])}"] == module.GUIDED  # a GUIDED flight

    sitl = SitlInstance(sitl_paths, instance=free_instance(), extra_params=lines)
    pilot = sitl.start(timeout_s=60.0)
    radio = RcPort(sitl.instance)
    watch = FcWatch(pilot)

    def pump() -> None:
        radio.pump()
        watch.pump()

    try:
        disarmed_outputs = _fly_guided(pilot, radio, watch, pump, 8.0)
        radio.set(THROTTLE_CHANNEL, THROTTLE_CENTRE_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: False, 1.0) is False
        assert min(watch.motors[-1][1]) > max(disarmed_outputs) and pilot.mode == "GUIDED"

        t0 = watch.fc_ms
        prev = first
        checked = {"land": 0, "stop": 0, "gap": 0}
        t_first_land: int | None = None
        in_gap = False
        for row in rows[1:]:
            _wait_fc(
                pilot, watch, pump, lambda t=row[0]: watch.fc_ms - t0 >= t, row[0] / 1000.0 + 5.0
            )
            t_sent = watch.fc_ms
            if row[1] is None:  # the transmitter sends nothing
                mode_before, armed_before = pilot.mode, pilot.armed
                radio.set(THROTTLE_CHANNEL, RADIO_FAILSAFE_PWM)
                assert _wait_fc(
                    pilot,
                    watch,
                    pump,
                    lambda: any("Radio Failsafe" in s for s in pilot.statustext),
                    3.0,
                ), pilot.statustext[-5:]
                if mode_before == "LAND" and armed_before:
                    # (3) the landing continues through the gap.
                    assert "Radio Failsafe - Continuing Landing" in pilot.statustext
                    assert pilot.mode == "LAND"
                in_gap = True
                continue
            ch5, ch6, ch7 = (int(v) for v in row[1:])
            ran_before = pilot.armed is True and min(watch.motors[-1][1]) > max(disarmed_outputs)
            radio.pwm[THROTTLE_CHANNEL - 1] = THROTTLE_CENTRE_PWM
            radio.pwm[ARM_SWITCH_CHANNEL - 1] = ch5
            radio.pwm[MODE_SWITCH_CHANNEL - 1] = ch6
            radio.set(LAND_SWITCH_CHANNEL, ch7)  # one frame with all of them
            if prev[3] < SWITCH_LOW_BELOW and ch7 > SWITCH_HIGH_ABOVE:
                # (1) channel 7 low to high: LAND, in FC time from the FC's read of it.
                assert _wait_fc(pilot, watch, pump, lambda: pilot.mode == "LAND", 3.0), pilot.mode
                t_high = watch.channel_read_ms(
                    LAND_SWITCH_CHANNEL, lambda v: v > SWITCH_HIGH_ABOVE, t_sent
                )
                t_land = watch.mode_ms("LAND", t_sent)
                assert t_high is not None and t_land is not None
                assert 0 < t_land - t_high <= 1000, t_land - t_high
                t_first_land = t_first_land or t_land
                checked["land"] += 1
            if prev[1] > SWITCH_HIGH_ABOVE and ch5 < SWITCH_LOW_BELOW:
                # (2) channel 5 high to low: the motor outputs at the disarmed value.
                assert _wait_fc(
                    pilot,
                    watch,
                    pump,
                    lambda t=t_sent: watch.motors_ms(disarmed_outputs, t) is not None,
                    3.0,
                ), watch.motors[-1]
                t_low = watch.channel_read_ms(
                    ARM_SWITCH_CHANNEL, lambda v: v < SWITCH_LOW_BELOW, t_sent
                )
                t_stop = watch.motors_ms(disarmed_outputs, t_sent)
                assert t_low is not None and t_stop is not None
                assert 0 < t_stop - t_low <= 1000, t_stop - t_low
                checked["stop"] += 1
            if in_gap:
                # (3) the first frames after the gap.
                assert _wait_fc(
                    pilot,
                    watch,
                    pump,
                    lambda: any("Failsafe Cleared" in s for s in pilot.statustext),
                    3.0,
                ), pilot.statustext[-5:]
                assert _wait_fc(pilot, watch, pump, lambda: False, 1.0) is False
                if ran_before and ch5 > SWITCH_HIGH_ABOVE:
                    # Channel 5 high in the first frame back stops nothing.
                    assert pilot.armed is True
                    assert min(watch.motors[-1][1]) > max(disarmed_outputs), watch.motors[-1]
                if ch7 > SWITCH_HIGH_ABOVE and prev[3] > SWITCH_HIGH_ABOVE and prev[2] == ch6:
                    assert pilot.mode == "LAND"  # the landing still runs
                checked["gap"] += 1
                in_gap = False
            prev = row
        assert _wait_fc(pilot, watch, pump, lambda: False, 1.0) is False  # 1 s past the last row

        assert checked["land"] == rises and checked["stop"] == stops, checked
        assert checked["gap"] >= 1 or not needs_gap, checked
        # (2) while channel 5 stays low after a stop, no output comes back.
        if stops and live[-1][1] < SWITCH_LOW_BELOW:
            t_last_low = max(
                t for t, v in watch.rc if v[ARM_SWITCH_CHANNEL - 1] > SWITCH_HIGH_ABOVE
            )
            t_stop = watch.motors_ms(disarmed_outputs, t_last_low)
            assert t_stop is not None
            assert {v for t, v in watch.motors if t >= t_stop} == {disarmed_outputs}
        # (4) channel 7 never went low again and the mode switch did not move: only LAND.
        falls = sum(
            a[3] > SWITCH_HIGH_ABOVE and b[3] < SWITCH_HIGH_ABOVE
            for a, b in zip(live, live[1:], strict=False)
        )
        mode_switch_moves = len({r[2] for r in live}) > 1
        if falls == 0 and not mode_switch_moves:
            assert t_first_land is not None
            assert watch.modes_since(t_first_land) == ["LAND"], watch.modes
    finally:
        radio.close()
        sitl.stop()


@pytest.mark.slow
@pytest.mark.sitl
def test_bd14_sitl_rc_overrides_from_the_cubie_and_a_ground_station_block_no_stage(
    sitl_paths: SitlPaths,
) -> None:
    """B-D14: with the baseline's lines as SITL defaults (``RC_OPTIONS`` 8738) and the radio
    on SITL's RC input port, (1) an ``RC_CHANNELS_OVERRIDE`` of channel 5 to high from
    system 1, on the ground in ALT_HOLD with the arm switch low, does not arm the vehicle,
    and the FC reads channel 5 low from the radio all the time; (2) in a GUIDED hover,
    overrides from system 1 (SERIAL1) and system 255 (SERIAL0) hold channel 7 low and
    channel 5 high at 5 Hz, and while they run the LAND switch gives LAND, the landing
    stays, and the arm switch low puts the motor outputs at their disarmed value. The FC
    disarms by itself after half of ``DISARM_DELAY``.

    Without bit 1 (8736) the FC takes the override from system 1 and both stages are blocked
    (B-F73). It never takes the one from system 255: ``MAV_GCS_SYSID`` is 1 (B-F36). The
    stand-in's heartbeat runs all the time. Times are FC time."""
    lines = _sitl_lines()
    assert lines["RC_OPTIONS"] == _check_params().RC_OPTIONS_BASELINE
    half_delay_s = lines["DISARM_DELAY"] / 2.0
    sitl = SitlInstance(sitl_paths, instance=free_instance(), extra_params=lines)
    pilot = sitl.start(timeout_s=60.0)
    radio = RcPort(sitl.instance)
    watch = FcWatch(pilot)
    cubie = CubieStandIn(sitl.companion_endpoint)
    gcs: dict[str, Any] = {"override": None, "sent": 0, "next_s": 0.0}

    def pump() -> None:
        radio.pump()
        cubie.pump()
        now = time.monotonic()
        if gcs["override"] is not None and now >= gcs["next_s"]:
            pilot.send(gcs["override"])  # the ground station, system 255
            gcs["sent"] += 1
            gcs["next_s"] = now + 1.0 / OVERRIDE_HZ
        watch.pump()

    try:
        ok = pilot.wait_for(
            lambda: any("is using GPS" in s for s in pilot.statustext), EKF_GPS_TIMEOUT_S, pump
        )
        assert ok, f"EKF never used GPS; statustext: {pilot.statustext[-10:]}"
        assert pilot.wait_for(lambda: pilot.mode == "ALT_HOLD", 10, pump), pilot.mode

        # (1) On the ground, arm switch low: the Cubie's override of channel 5 arms nothing.
        cubie.override = _override(SWITCH_HIGH_PWM, SWITCH_LOW_PWM)
        t_on = watch.fc_ms
        assert _wait_fc(pilot, watch, pump, lambda: pilot.armed is True, 2.0) is False
        cubie.override = None
        assert cubie.overrides_sent >= 5, cubie.overrides_sent
        ch5_on_ground = [v[ARM_SWITCH_CHANNEL - 1] for t, v in watch.rc if t >= t_on]
        assert ch5_on_ground and max(ch5_on_ground) < SWITCH_LOW_BELOW, max(ch5_on_ground)
        assert watch.armed_ms(True, 0) is None

        disarmed_outputs = _fly_guided(pilot, radio, watch, pump, 5.0)

        # (2) Overrides from both system IDs: channel 7 low and channel 5 high.
        cubie.override = _override(SWITCH_HIGH_PWM, SWITCH_LOW_PWM)
        gcs["override"] = _override(SWITCH_HIGH_PWM, SWITCH_LOW_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: pilot.mode != "GUIDED", 1.0) is False

        # Stage 1 while they run: LAND, in FC time from the FC's read of channel 7.
        t_sent = watch.fc_ms
        radio.set(LAND_SWITCH_CHANNEL, SWITCH_HIGH_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: pilot.mode == "LAND", 3.0), pilot.mode
        t_high = watch.channel_read_ms(LAND_SWITCH_CHANNEL, lambda v: v > SWITCH_HIGH_ABOVE, t_sent)
        t_land = watch.mode_ms("LAND", t_sent)
        assert t_high is not None and t_land is not None
        assert 0 < t_land - t_high <= 1000, t_land - t_high
        alt_at_land = watch.alt_m
        # The landing stays while the overrides run (B-F73: an override ended it).
        assert _wait_fc(pilot, watch, pump, lambda: pilot.mode != "LAND", 2.0) is False
        assert alt_at_land is not None and (watch.alt_m or 99.0) < alt_at_land, watch.alt_m

        # Stage 2 while they run: the motor outputs at the disarmed value.
        t_sent = watch.fc_ms
        radio.set(ARM_SWITCH_CHANNEL, SWITCH_LOW_PWM)
        assert _wait_fc(
            pilot, watch, pump, lambda: watch.motors_ms(disarmed_outputs, t_sent) is not None, 3.0
        ), watch.motors[-1]
        t_low = watch.channel_read_ms(ARM_SWITCH_CHANNEL, lambda v: v < SWITCH_LOW_BELOW, t_sent)
        t_stop = watch.motors_ms(disarmed_outputs, t_sent)
        assert t_low is not None and t_stop is not None
        assert 0 < t_stop - t_low <= 1000, t_stop - t_low
        assert _wait_fc(pilot, watch, pump, lambda: pilot.armed is False, half_delay_s + 3.0)
        assert {v for t, v in watch.motors if t >= t_stop} == {disarmed_outputs}
        assert watch.modes_since(t_land) == ["LAND"], watch.modes
        assert cubie.overrides_sent >= 25 and gcs["sent"] >= 20, (cubie.overrides_sent, gcs)
    finally:
        cubie.close()
        radio.close()
        sitl.stop()


@pytest.mark.slow
@pytest.mark.sitl
def test_bd15_sitl_mavlink_cannot_select_guided_and_the_mode_switch_can(
    sitl_paths: SitlPaths,
) -> None:
    """B-D15: with the baseline's lines as SITL defaults (``FLTMODE_GCSBLOCK`` 16) and the
    radio on SITL's RC input port, a GUIDED mode command over MAVLink is refused from
    system 1 (a stand-in for the Cubie on SERIAL1) and from system 255 (a ground station
    on SERIAL0, as a command and as a ``SET_MODE`` message): (1) on the ground in
    ALT_HOLD; (2) in RTL in flight. (3) The pilot's mode switch selects GUIDED on the
    ground and in flight. (4) In a stage 1 landing a GUIDED command from either ID does not
    end the landing. (5) RTL and LAND over MAVLink pass from both IDs (RTL still ends a
    landing: B-F69, row 27). Times are FC time."""
    lines = _sitl_lines()
    assert lines["FLTMODE_GCSBLOCK"] == _check_params().GCS_BLOCK_GUIDED
    sitl = SitlInstance(sitl_paths, instance=free_instance(), extra_params=lines)
    pilot = sitl.start(timeout_s=60.0)
    radio = RcPort(sitl.instance)
    watch = FcWatch(pilot)
    cubie = CubieStandIn(sitl.companion_endpoint)
    do_set_mode = mavlink2.MAV_CMD_DO_SET_MODE

    def pump() -> None:
        radio.pump()
        cubie.pump()
        watch.pump()

    def refusals() -> int:
        # 4.7.0 text: "Mode change to Guided failed: GCS entry disabled (FLTMODE_GCSBLOCK)"
        return sum("mode change to guided failed" in s.lower() for s in pilot.statustext)

    def guided_is_refused(mode: str) -> None:
        """GUIDED from system 1, then from system 255 by command and by message: each one
        is refused with the FC's reason, and the mode stays ``mode`` for 0.5 s each."""
        senders = (
            lambda: cubie.set_mode("GUIDED"),
            lambda: pilot.set_mode("GUIDED"),
            lambda: pilot.send(_set_mode_message("GUIDED")),
        )
        for send in senders:
            before, t = refusals(), watch.fc_ms
            send()
            assert _wait_fc(pilot, watch, pump, lambda b=before: refusals() > b, 3.0), (
                pilot.statustext[-4:]
            )
            assert _wait_fc(pilot, watch, pump, lambda: False, 0.5) is False
            assert pilot.mode == mode and set(watch.modes_since(t)) <= {mode}, watch.modes
        assert any("FLTMODE_GCSBLOCK" in s for s in pilot.statustext), pilot.statustext[-4:]
        assert (do_set_mode, mavlink2.MAV_RESULT_FAILED) in cubie.acks, cubie.acks

    def mavlink_selects(send: Callable[[], None], mode: str) -> None:
        t = watch.fc_ms
        send()
        assert _wait_fc(pilot, watch, pump, lambda: pilot.mode == mode, 3.0), pilot.mode
        assert watch.mode_ms(mode, t) is not None

    try:
        ok = pilot.wait_for(
            lambda: any("is using GPS" in s for s in pilot.statustext), EKF_GPS_TIMEOUT_S, pump
        )
        assert ok, f"EKF never used GPS; statustext: {pilot.statustext[-10:]}"
        assert pilot.wait_for(lambda: pilot.mode == "ALT_HOLD", 10, pump), pilot.mode

        # (1) On the ground, disarmed: GUIDED over MAVLink is refused.
        guided_is_refused("ALT_HOLD")

        # (3) The mode switch selects GUIDED on the ground; the flight goes on as before.
        _fly_guided(pilot, radio, watch, pump, 5.0)
        radio.set(THROTTLE_CHANNEL, THROTTLE_CENTRE_PWM)

        # (5) RTL over MAVLink from system 1 passes, then (2) GUIDED is refused in RTL.
        cubie.acks.clear()
        mavlink_selects(lambda: cubie.set_mode("RTL"), "RTL")
        assert (do_set_mode, mavlink2.MAV_RESULT_ACCEPTED) in cubie.acks, cubie.acks
        guided_is_refused("RTL")

        # (3) In flight the mode switch selects GUIDED: to its RTL slot and back.
        radio.set(MODE_SWITCH_CHANNEL, SWITCH_HIGH_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: False, 0.5) is False
        t = watch.fc_ms
        radio.set(MODE_SWITCH_CHANNEL, MODE_GUIDED_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: pilot.mode == "GUIDED", 3.0), pilot.mode
        assert watch.mode_ms("GUIDED", t) is not None and pilot.armed is True

        # (4) Stage 1, then GUIDED over MAVLink from both IDs: the landing stays.
        t_sent = watch.fc_ms
        radio.set(LAND_SWITCH_CHANNEL, SWITCH_HIGH_PWM)
        assert _wait_fc(pilot, watch, pump, lambda: pilot.mode == "LAND", 3.0), pilot.mode
        t_land = watch.mode_ms("LAND", t_sent)
        assert t_land is not None
        alt_at_land = watch.alt_m
        guided_is_refused("LAND")
        assert watch.modes_since(t_land) == ["LAND"], watch.modes
        assert alt_at_land is not None and (watch.alt_m or 99.0) < alt_at_land - 0.3

        # (5) RTL and LAND over MAVLink pass from both IDs.
        mavlink_selects(lambda: pilot.set_mode("RTL"), "RTL")
        mavlink_selects(lambda: pilot.set_mode("LAND"), "LAND")
        mavlink_selects(lambda: cubie.set_mode("RTL"), "RTL")
        mavlink_selects(lambda: cubie.set_mode("LAND"), "LAND")
        assert "GUIDED" not in watch.modes_since(t_land), watch.modes
    finally:
        cubie.close()
        radio.close()
        sitl.stop()
