"""F series: the emergency stop on the radio arm switch (decision B-D10,
DRONE_CONTRACTS_D0.md §11.4; findings B-F46 and B-F55 to B-F59).

The setting lives in the FC parameter baseline (``v2/deploy/fc/skyweave_cone_x.param``):
``RC5_OPTION 165`` (Arm / Emergency Motor Stop), ``RC7_OPTION 0`` and ``DISARM_DELAY 10``.
Nothing in fc_link changes, and nothing here writes a parameter: the SITL test gives the
lines to SITL in its launch defaults file ([F1]).

Fast tier: lint rules R07 and R08 of ``check_params.py`` discriminate. Each fails on the
values the baseline had before B-D10 and on near misses, and on nothing else.

Slow tier (pinned ArduCopter 4.7.0 SITL): with the switch low the FC refuses the arm that
fc_link itself writes ([M12]); with the switch high it accepts it; switch low in a hover
stops the motors, and the FC then disarms by itself after half of ``DISARM_DELAY``.
"""

from __future__ import annotations

import importlib.util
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
"""The baseline lines B-D10 set."""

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
SWITCH_LOW_PWM, SWITCH_HIGH_PWM = 1000, 2000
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


@pytest.mark.parametrize(
    ("change", "rule"),
    [
        # R07: the values before B-D10, one at a time and together.
        ({"RC5_OPTION": 0.0}, "R07"),  # no arm switch, so no stop
        ({"RC7_OPTION": 31.0}, "R07"),  # the old stop: it clears a stop that 165 set (B-F46)
        ({"DISARM_DELAY": None}, "R07"),  # not in the file: an old value on the FC stays
        ({"RC5_OPTION": 0.0, "RC7_OPTION": 31.0, "DISARM_DELAY": None}, "R07"),
        # R07: near misses.
        ({"RC5_OPTION": 153.0}, "R07"),  # ArmDisarm: a MAVLink arm passes with the switch low
        ({"RC5_OPTION": 31.0}, "R07"),  # a stop that arms nothing and does not disarm
        ({"RC7_OPTION": None}, "R07"),  # not in the file: an old 31 on the FC stays
        ({"RC9_OPTION": 31.0}, "R07"),  # option 31 on any channel shares the stop flag
        ({"DISARM_DELAY": 0.0}, "R07"),  # the FC never disarms by itself
        ({"DISARM_DELAY": 9.0}, "R07"),
        ({"DISARM_DELAY": 11.0}, "R07"),
        # R08: a second switch that arms, and transmitter arming in GUIDED.
        ({"RC9_OPTION": 165.0}, "R08"),
        ({"RC9_OPTION": 153.0}, "R08"),
        ({"RC9_OPTION": 154.0}, "R08"),
        ({"RC9_OPTION": 41.0}, "R08"),
        ({"GUID_OPTIONS": 1.0}, "R08"),
    ],
)
def test_bd10_lint_rules_discriminate(change: dict[str, float | None], rule: str) -> None:
    """B-D10 (R07, R08): the baseline holds every lint rule, and each wrong switch value
    fails exactly its own rule. ``None`` takes the line out of the file."""
    module = _check_params()
    good = module.parse_param_file(BASELINE)
    assert [rid for rid, _, fn in module.RULES if fn(good) is not None] == []
    bad = {**good, **{k: v for k, v in change.items() if v is not None}}
    for name in (k for k, v in change.items() if v is None):
        del bad[name]
    assert [rid for rid, _, fn in module.RULES if fn(bad) is not None] == [rule]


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
