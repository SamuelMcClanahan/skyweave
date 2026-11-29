"""F series: the pilot's emergency stop in two stages (decisions B-D10 and B-D12,
DRONE_CONTRACTS_D0.md §11.4; findings B-F46, B-F55 to B-F59 and B-F65 to B-F74).

The setting lives in the FC parameter baseline (``v2/deploy/fc/skyweave_cone_x.param``).
Stage 1 (B-D12): ``RC7_OPTION 18`` (LAND Mode), with ``FS_OPTIONS 24`` and
``PILOT_THR_BHV 0`` so that a failsafe or a stick does not end the landing. Stage 2
(B-D10): ``RC5_OPTION 165`` (Arm / Emergency Motor Stop) and ``DISARM_DELAY 10``.
Nothing in fc_link changes, and nothing here writes a parameter: the SITL tests give the
lines to SITL in its launch defaults file ([F1]).

Fast tier: lint rules R07, R08, R11, R21 and R22 of ``check_params.py`` discriminate.
Each fails on the values the baseline had before its decision and on near misses, and on
nothing else.

Slow tier (pinned ArduCopter 4.7.0 SITL). Stage 2: with the arm switch low the FC refuses
the arm that fc_link itself writes ([M12]); with the switch high it accepts it; switch low
in a hover stops the motors, and the FC then disarms by itself after half of
``DISARM_DELAY``. Stage 1: the LAND switch in a GUIDED hover gives LAND; the landing
continues when fc_link's heartbeat stops; the FC disarms by itself on the ground.
"""

from __future__ import annotations

import importlib.util
import socket
import struct
import sys
import time
from collections.abc import Callable
from pathlib import Path
from types import ModuleType

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.fc_link import FcLink
from skyweave2.drone.sitl import PILOT_SYSID, SitlInstance, SitlPaths, free_instance
from skyweave2.drone.types import FcRequest, FcRequestKind
from skyweave2.drone.vehicle_state import LinkConfig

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
"""The other lines the stage 1 SITL test loads: the companion-loss lines of B-D5 with the
``FS_OPTIONS`` value of B-D12, and the throttle-stick line."""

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
)
"""The other baseline radio lines the SITL test loads. SITL's ``copter.parm`` has the
mode switch on channel 5; the baseline has it on channel 6, and channel 5 is the arm
switch."""

ARM_SWITCH_CHANNEL = 5
MODE_SWITCH_CHANNEL = 6
LAND_SWITCH_CHANNEL = 7
SWITCH_LOW_PWM, SWITCH_HIGH_PWM = 1000, 2000
MODE_GUIDED_PWM = 1500  # the centre slot of the baseline's mode switch (lint rule R04)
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
        ({"RC9_OPTION": 31.0}, ["R07"]),  # option 31 on any channel shares the stop flag
        ({"DISARM_DELAY": 0.0}, ["R07"]),  # the FC never disarms by itself
        ({"DISARM_DELAY": 9.0}, ["R07"]),
        ({"DISARM_DELAY": 11.0}, ["R07"]),
        # R08: a second switch that arms, and transmitter arming in GUIDED.
        ({"RC9_OPTION": 165.0}, ["R08"]),
        ({"RC9_OPTION": 153.0}, ["R08"]),
        ({"RC9_OPTION": 154.0}, ["R08"]),
        ({"RC9_OPTION": 41.0}, ["R08"]),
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
        ({"RC9_OPTION": 18.0}, ["R21"]),  # a second LAND switch: one cancels the other (B-F66)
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


# ---------------------------------------------------------------------------
# Slow tier: the pinned SITL
# ---------------------------------------------------------------------------


@pytest.mark.slow
@pytest.mark.sitl
def test_bd10_sitl_arm_switch_gates_the_companion_arm_and_stops_the_motors_in_flight(
    sitl_paths: SitlPaths, wall_clock: Callable[[], int]
) -> None:
    """B-D10: with the baseline's switch lines as SITL defaults, (1) while the arm switch is
    low the FC refuses the arm-and-takeoff that fc_link writes ([M12]) and names the stop;
    (2) switch high in GUIDED does not arm by itself (E1-D4) and the same request then arms
    and takes off; (3) a hover longer than ``DISARM_DELAY`` stays armed; (4) switch low in
    the hover puts the motor outputs at their disarmed value while the FC is still armed;
    (5) the FC disarms by itself about half of ``DISARM_DELAY`` later and the motors stay
    stopped.

    The radio is ``RC_CHANNELS_OVERRIDE`` of channel 5 on SERIAL0 from system 255, which
    the FC accepts here because the companion-loss lines of B-D5 (``MAV_GCS_SYSID`` 1) are
    not loaded (B-F36, B-F59)."""
    params = _check_params().parse_param_file(BASELINE)
    lines = {name: params[name] for name in SWITCH_LINES + RADIO_LINES}
    half_delay_s = params["DISARM_DELAY"] / 2.0
    assert PILOT_SYSID == 255  # the FC's default MAV_GCS_SYSID: it accepts this override
    sitl = SitlInstance(sitl_paths, instance=free_instance(), extra_params=lines)
    pilot = sitl.start(timeout_s=60.0)
    link = FcLink(sitl.companion_endpoint, wall_clock, LinkConfig(setpoints_enabled=True))
    switch = {"pwm": SWITCH_LOW_PWM, "next_s": 0.0}
    motors: list[tuple[float, tuple[int, ...]]] = []  # (wall s, outputs 1 to 4), on change of stamp
    stamp = {"usec": -1, "next_request_s": 0.0}

    def pump() -> None:
        link.poll()
        now = time.monotonic()
        if now >= switch["next_s"]:  # an override lapses after RC_OVERRIDE_TIME (3 s)
            vals = [65535] * 8 + [0] * 10  # no other channel is overridden
            vals[ARM_SWITCH_CHANNEL - 1] = int(switch["pwm"])
            pilot.send(
                mavlink2.MAVLink_rc_channels_override_message(
                    pilot.fc_sysid, pilot.fc_compid, *vals
                )
            )
            switch["next_s"] = now + 0.2
        out = pilot.latest.get("SERVO_OUTPUT_RAW")
        if out is None:
            if now >= stamp["next_request_s"]:  # one request can be lost early in the boot
                pilot.request_interval(mavlink2.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 20.0)
                pilot.request_interval(mavlink2.MAVLINK_MSG_ID_HEARTBEAT, 10.0)
                stamp["next_request_s"] = now + 2.0
        elif out.time_usec != stamp["usec"]:
            stamp["usec"] = out.time_usec
            motors.append((now, (out.servo1_raw, out.servo2_raw, out.servo3_raw, out.servo4_raw)))

    def move_switch(pwm: int) -> float:
        switch["pwm"], switch["next_s"] = pwm, 0.0
        pump()
        return time.monotonic()

    def rel_alt() -> float:
        return link.state.snapshot(wall_clock()).rel_alt_m or 0.0

    def arm_and_takeoff() -> bool:
        assert link.request(FcRequest(kind=FcRequestKind.ARM_AND_TAKEOFF, value=5.0))
        return pilot.wait_for(lambda: pilot.armed is True, 3, pump)

    try:
        link.connect(timeout_s=5.0)
        assert pilot.wait_for(lambda: link.sitl_proven, PROOF_TIMEOUT_S, pump)
        ok = pilot.wait_for(
            lambda: any("is using GPS" in s for s in pilot.statustext), EKF_GPS_TIMEOUT_S, pump
        )
        assert ok, f"EKF never used GPS; statustext: {pilot.statustext[-10:]}"
        pilot.set_mode("GUIDED")
        assert pilot.wait_for(lambda: pilot.mode == "GUIDED", 10, pump)
        assert pilot.wait_for(lambda: False, 1.5, pump) is False  # GUIDED must hold (sitl.py)
        assert pilot.mode == "GUIDED" and motors
        disarmed_outputs = motors[-1][1]

        # (1) Switch low: every arm fc_link asks for is refused, and the FC says why.
        for _ in range(5):
            assert arm_and_takeoff() is False, "armed with the arm switch low"
            if "Arm: Motors Emergency Stopped" in pilot.statustext:
                break
        assert "Arm: Motors Emergency Stopped" in pilot.statustext, pilot.statustext[-10:]

        # (2) Switch high in GUIDED: no arm from the transmitter; then fc_link's arm passes.
        move_switch(SWITCH_HIGH_PWM)
        assert pilot.wait_for(lambda: pilot.armed is True, 2, pump) is False
        assert "Arm: Guided mode not armable" in pilot.statustext, pilot.statustext[-10:]
        armed = False
        for _ in range(10):  # a refused arm (EKF settling) is retried
            armed = arm_and_takeoff()
            if armed:
                break
        assert armed, f"never armed; statustext: {pilot.statustext[-10:]}"
        assert pilot.wait_for(lambda: rel_alt() >= 4.5, 45, pump), rel_alt()

        # (3) Longer than DISARM_DELAY in the hover: nothing disarms in flight.
        in_flight_s = params["DISARM_DELAY"] + 1.0
        assert pilot.wait_for(lambda: pilot.armed is not True, in_flight_s, pump) is False
        assert min(motors[-1][1]) > max(disarmed_outputs) and rel_alt() >= 4.5

        # (4) Switch low in the hover: the outputs go to the disarmed value, still armed.
        t_low = move_switch(SWITCH_LOW_PWM)
        assert pilot.wait_for(lambda: motors[-1][1] == disarmed_outputs, 2.0, pump), motors[-1]
        t_stop = motors[-1][0]
        # 0.22 to 0.26 s of FC time in the scratch runs (B-F56); wall time here.
        assert t_stop - t_low <= 1.0, t_stop - t_low
        assert pilot.armed is True

        # (5) The FC disarms by itself after half of DISARM_DELAY; no output comes back.
        assert pilot.wait_for(lambda: pilot.armed is False, half_delay_s + 3.0, pump)
        after_s = time.monotonic() - t_low
        assert half_delay_s - 0.5 <= after_s <= half_delay_s + 1.5, after_s
        assert {v for t, v in motors if t >= t_stop} == {disarmed_outputs}
        assert "Disarming motors" in pilot.statustext
    finally:
        link.close()
        sitl.stop()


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


@pytest.mark.slow
@pytest.mark.sitl
def test_bd12_sitl_stage1_lands_from_guided_and_the_landing_continues_without_the_companion(
    sitl_paths: SitlPaths, wall_clock: Callable[[], int]
) -> None:
    """B-D12: with the baseline's switch, radio and companion-loss lines as SITL defaults
    and the radio on SITL's own RC input port, (1) the LAND switch high in a GUIDED hover
    gives LAND; (2) when fc_link's HEARTBEAT then stops, the FC reports
    "GCS Failsafe - Continuing Landing" and does not go to RTL (B-F38, B-F67); (3) the
    vehicle goes on down, and (4) the FC disarms by itself on the ground. From the switch
    to the disarm the FC shows no mode but LAND."""
    params = _check_params().parse_param_file(BASELINE)
    lines = {name: params[name] for name in SWITCH_LINES + RADIO_LINES + STAGE1_LINES}
    timeout_s = params["FS_GCS_TIMEOUT"]
    sitl = SitlInstance(sitl_paths, instance=free_instance(), extra_params=lines)
    pilot = sitl.start(timeout_s=60.0)
    radio = RcPort(sitl.instance)
    link = FcLink(sitl.companion_endpoint, wall_clock, LinkConfig(real_fc=True))
    beat = {"on": True, "next_gcs_s": 0.0}
    modes: list[str | None] = []  # every mode the FC shows, on change

    def pump() -> None:
        link.poll()
        radio.pump()
        if beat["on"]:
            link.maybe_health()  # the companion HEARTBEAT, on the health beat ([F1] (c))
        now = time.monotonic()
        if now >= beat["next_gcs_s"]:
            pilot.heartbeat()  # a ground station that stays connected, system 255
            if pilot.armed is not True:  # one request can be lost early in the boot
                pilot.request_interval(mavlink2.MAVLINK_MSG_ID_HEARTBEAT, 10.0)
            beat["next_gcs_s"] = now + 1.0
        if not modes or pilot.mode != modes[-1]:
            modes.append(pilot.mode)

    def rel_alt() -> float:
        return link.state.snapshot(wall_clock()).rel_alt_m or 0.0

    def texts(needle: str) -> list[str]:
        return [s for s in pilot.statustext if needle in s]

    try:
        link.connect(timeout_s=5.0)
        ok = pilot.wait_for(
            lambda: any("is using GPS" in s for s in pilot.statustext), EKF_GPS_TIMEOUT_S, pump
        )
        assert ok, f"EKF never used GPS; statustext: {pilot.statustext[-10:]}"
        radio.set(MODE_SWITCH_CHANNEL, MODE_GUIDED_PWM)  # the pilot's mode switch
        assert pilot.wait_for(lambda: pilot.mode == "GUIDED", 10, pump), pilot.mode
        radio.set(ARM_SWITCH_CHANNEL, SWITCH_HIGH_PWM)  # the stop is released; no arm in GUIDED
        assert pilot.wait_for(lambda: pilot.armed is True, 1.5, pump) is False
        armed = False
        for _ in range(10):  # a refused arm (EKF settling) is retried
            pilot.command(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
            pilot.command(mavlink2.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 5.0)
            armed = pilot.wait_for(lambda: pilot.armed is True, 3, pump)
            if armed:
                break
        assert armed, f"never armed; statustext: {pilot.statustext[-10:]}"
        assert pilot.wait_for(lambda: rel_alt() >= 4.5, 45, pump), rel_alt()
        assert pilot.mode == "GUIDED" and texts("Failsafe") == []

        # (1) Stage 1: the LAND switch. The mode changes; the vehicle stays armed.
        radio.set(LAND_SWITCH_CHANNEL, SWITCH_HIGH_PWM)
        radio.pump()
        t_switch = time.monotonic()
        assert pilot.wait_for(lambda: pilot.mode == "LAND", 2.0, pump), pilot.mode
        # 0.28 s of FC time in the scratch runs (B-F68); wall time here.
        assert time.monotonic() - t_switch <= 1.5
        n_modes = len(modes)
        assert pilot.armed is True

        # (2) The companion stops in the landing: the FC keeps the landing.
        beat["on"] = False
        assert pilot.wait_for(lambda: bool(texts("GCS Failsafe")), timeout_s + 3.0, pump), (
            pilot.statustext[-5:]
        )
        assert texts("GCS Failsafe") == ["GCS Failsafe - Continuing Landing"]
        alt_at_failsafe = rel_alt()
        assert alt_at_failsafe > 1.5, alt_at_failsafe  # still in the air

        # (3) It goes on down (0.5 m/s; a failsafe may pause a landing that is under 4 s old).
        assert pilot.wait_for(lambda: rel_alt() <= alt_at_failsafe - 1.0, 7.0, pump), rel_alt()
        assert pilot.mode == "LAND" and pilot.armed is True

        # (4) On the ground the FC disarms by itself. No mode but LAND since the switch.
        assert pilot.wait_for(lambda: pilot.armed is False, 25.0, pump), rel_alt()
        assert rel_alt() < 0.5, rel_alt()
        assert "Disarming motors" in pilot.statustext
        assert modes[n_modes - 1 :] == ["LAND"], modes
    finally:
        link.close()
        radio.close()
        sitl.stop()
