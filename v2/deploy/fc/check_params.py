#!/usr/bin/env python3
"""Check the SkyWeave FC parameter baseline (contract B-D4).

Four checks, each a subcommand. None of them writes a parameter to a
flight controller. Only ``fc`` talks to hardware, and it only reads.

``lint`` (no network, no SITL; standard library only)
    The file parses as ``NAME,VALUE`` lines, has no duplicate, and holds the
    project rules listed in :data:`RULES` (each rule names its contract
    clause). It also refuses names that are calibration or tuning results.

``meta`` (needs the ArduPilot metadata file; ``--download`` needs the network)
    Every name exists in ArduPilot's published parameter metadata for the
    Copter stable release (``apm.pdef.xml``), and every value is inside the
    documented range, is a documented enumeration value, or sets only
    documented bitmask bits. The metadata file lives in ``<repo>/_local/``
    (git-excluded) and is never committed.

``sitl`` (needs Linux x86-64: run it through ``v2/docker/sitl/run.sh``)
    Boots the pinned ArduCopter SITL with the baseline as one more defaults
    file and reads every parameter back over MAVLink. It reports the names
    SITL does not have (hardware-only parameters).

``fc`` (needs pymavlink; a serial device also needs pyserial)
    Connects to a running FC with a pymavlink connection string
    (``--connect``), reads every parameter, compares it with the file in the
    same way as ``sitl``, prints the firmware banner, and writes the whole
    table to ``--dump``. It is read only: :class:`ParamReader` sends a GCS
    ``HEARTBEAT`` (system 255), ``PARAM_REQUEST_LIST`` and
    ``PARAM_REQUEST_READ``, and refuses every other message, so it has no
    ``PARAM_SET`` and no command. This tool is not fc_link. [F1] says that
    fc_link has no parameter-write path; this tool has none either. Loading
    the file stays the operator's step with a ground station (fc README
    section 6). Contract finding B-F96.

Usage, from the repo root::

    python3 v2/deploy/fc/check_params.py lint
    python3 v2/deploy/fc/check_params.py meta --download
    v2/docker/sitl/run.sh shell -c "python deploy/fc/check_params.py sitl"

and from ``v2/`` for a real FC (the device path is an example; ``--no-project``
needs no ``uv sync``, and ``fc`` imports nothing from the package)::

    uv run --no-project --with pymavlink==2.4.50 --with pyserial \\
        python deploy/fc/check_params.py fc \\
        --connect /dev/ttyACM0 --dump ../_local/bench/<date>/fc-params.param

``lint`` and ``meta`` exit 0 only when nothing fails. ``sitl`` exits 0 only
when every parameter SITL has reads back with the file's value. ``fc`` exits
0 only when every line of the file is on the FC with the file's value; 1
when a line differs; 3 when none differs but a line is not on the FC; 2 when
it cannot connect or hears no autopilot. The script is not part of the
pytest tiers: ``meta --download`` needs the network, ``sitl`` needs the SITL
platform and ``fc`` needs an FC.
"""

from __future__ import annotations

import argparse
import hashlib
import re
import struct
import sys
import time
import urllib.request
import xml.etree.ElementTree as ET
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
DEFAULT_PARAM_FILE = HERE / "skyweave_cone_x.param"

DEFAULT_RELEASE = "stable-4.7.0"
PDEF_URL = "https://autotest.ardupilot.org/Parameters/versioned/Copter/{release}/apm.pdef.xml"
PDEF_SHA256 = {
    # Recorded on 2026-11-27. A different hash is reported, not refused: the
    # file is data for a comparison, never executed.
    "stable-4.7.0": "d0b75b4e081cfb13f1f109222834347104073c11a8c0cc372a5b4e981d1d4107",
}

NAME_RE = re.compile(r"^[A-Z][A-Z0-9_]{0,15}$")  # ArduPilot names: at most 16 characters


class ParamFileError(ValueError):
    """The parameter file does not parse."""


# --------------------------------------------------------------------------
# The parameter file
# --------------------------------------------------------------------------


def parse_param_file(path: Path) -> dict[str, float]:
    """``NAME,VALUE`` lines; ``#`` starts a comment line; blank lines allowed.

    This is the format Mission Planner and MAVProxy load and the format an
    ArduPilot defaults file accepts. A duplicate name, a bad name or a value
    that is not a finite number is an error.
    """
    out: dict[str, float] = {}
    for n, raw in enumerate(path.read_text(encoding="ascii").splitlines(), start=1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(",")
        if len(parts) != 2:
            raise ParamFileError(f"{path.name}:{n}: expected NAME,VALUE, got {raw!r}")
        name, text = parts[0].strip(), parts[1].strip()
        if not NAME_RE.match(name):
            raise ParamFileError(f"{path.name}:{n}: bad parameter name {name!r}")
        if name in out:
            raise ParamFileError(f"{path.name}:{n}: duplicate parameter {name}")
        try:
            value = float(text)
        except ValueError:
            raise ParamFileError(
                f"{path.name}:{n}: {name} value {text!r} is not a number"
            ) from None
        if value != value or value in (float("inf"), float("-inf")):
            raise ParamFileError(f"{path.name}:{n}: {name} value {text!r} is not finite")
        out[name] = value
    if not out:
        raise ParamFileError(f"{path.name}: no parameters")
    return out


# --------------------------------------------------------------------------
# lint: project rules
# --------------------------------------------------------------------------

FORBIDDEN_PATTERNS: tuple[tuple[str, str], ...] = (
    (r"^SIM_", "a simulator parameter"),
    (r"^COMPASS_(OFS|DIA|ODI|MOT|SCALE|DEV_ID|PRIO)", "a compass calibration result"),
    (r"^COMPASS_DEC$", "a site value (declination)"),
    (r"^INS_(ACC|GYR)\d?(OFFS|SCAL)", "an IMU calibration result"),
    (r"^INS_(ACC|GYR)\d?_ID$", "an IMU identity"),
    (r"^INS_(ACC|GYR)\d?_CALTEMP$", "an IMU calibration result"),
    (r"^INS_TCAL", "an IMU temperature calibration result"),
    (r"^AHRS_TRIM", "a level calibration result"),
    (r"^RC\d+_(MIN|MAX|TRIM|REVERSED)$", "a radio calibration result"),
    (r"^ATC_RAT_(RLL|PIT|YAW)_(P|I|D|FF|D_FF|IMAX)$", "a PID tuning result"),
    (r"^ATC_ANG_(RLL|PIT|YAW)_P$", "a PID tuning result"),
    (r"^INS_HNTCH_(FREQ|BW|REF|MODE|HMNCS|OPTS|ATT|FM_RAT)$", "a notch filter setting"),
    (r"^INS_HNTC2_", "a notch filter setting"),
    (r"^BARO\d?_GND_", "a barometer ground value"),
    (r"^STAT_", "a statistic"),
    (r"^SERVO_BLH_TEST$", "a motor test switch"),
    (r"^SYSID_ENFORCE$|^MAV_OPTIONS$", "a MAVLink source filter"),
)
"""Names the baseline must not carry (README, "Not set here on purpose")."""

ALT_HOLD, GUIDED, RTL = 2.0, 4.0, 6.0

COMPANION_SYSID = 1.0
"""The MAVLink system ID of the companion's ``HEARTBEAT`` (B-D5). It is
``skyweave2.drone.vehicle_state.LinkConfig.companion_sysid``; the drone fast
test ``test_f_companion_loss.py`` compares the two, because ``lint`` imports
nothing from the package."""

FS_OPTIONS_PILOT_MODES = 16
"""``FS_OPTIONS`` bit 4: the ground-station failsafe changes nothing in a
pilot mode. Bits 0 to 2 let a failsafe continue in AUTO or GUIDED."""

FS_OPTIONS_LANDING = 8
"""``FS_OPTIONS`` bit 3: a vehicle that is landing continues to land when a
radio, companion-loss or battery failsafe starts (B-D12). Without it the FC
changes a landing into RTL (B-F38, B-F67)."""


def _flight_mode_slot(pwm: int) -> int:
    """ArduCopter's six flight-mode slots by PWM (the mode-switch thresholds)."""
    for slot, top in enumerate((1230, 1360, 1490, 1620, 1749), start=1):
        if pwm <= top:
            return slot
    return 6


def _eq(name: str, want: float) -> Callable[[dict[str, float]], str | None]:
    def rule(p: dict[str, float]) -> str | None:
        if name not in p:
            return f"{name} is not in the file"
        return None if p[name] == want else f"{name} is {p[name]:g}, expected {want:g}"

    return rule


def _switch_modes(p: dict[str, float]) -> str | None:
    got = [p.get(f"FLTMODE{_flight_mode_slot(pwm)}") for pwm in (1000, 1500, 2000)]
    if got != [ALT_HOLD, GUIDED, RTL]:
        return f"1000/1500/2000 us give modes {got}, expected ALT_HOLD(2)/GUIDED(4)/RTL(6)"
    guided = [s for s in range(1, 7) if p.get(f"FLTMODE{s}") == GUIDED]
    if guided != [4]:
        return f"GUIDED is on slots {guided}; only the centre slot 4 may be GUIDED"
    return None


def _mode_channel(p: dict[str, float]) -> str | None:
    ch = p.get("FLTMODE_CH")
    if ch is None or not 5 <= ch <= 15:
        return f"FLTMODE_CH is {ch}; a mode channel is needed"
    if p.get(f"RC{int(ch)}_OPTION") != 0:
        return f"RC{int(ch)}_OPTION must be 0: the mode channel carries no other function"
    return None


ARM_STOP_CHANNEL = "RC5_OPTION"
"""The pilot's arm switch (B-D10). It is stage 2 of the emergency stop (B-D12).
ExpressLRS sends channel 5 as its 2-position arm channel (B-F22)."""

LAND_CHANNEL = "RC7_OPTION"
"""Stage 1 of the emergency stop (B-D12): the pilot's LAND switch."""

LAND_MODE = 18
"""RC option "LAND Mode". High selects LAND. Each move away from high puts the
FC back in the mode of the mode switch, so two channels with this option would
cancel one another (B-F66)."""

THR_BHV_CANCELS_LANDING = 2
"""``PILOT_THR_BHV`` bit 1: a high throttle stick cancels a landing (B-F72)."""

RC_OPTIONS_BASELINE = 8738
"""``RC_OPTIONS`` bits 1, 5, 9 and 13, and no other bit (B-F86, B-D14). Bit 0 makes
the FC ignore the receiver: both stages of the stop are then dead. Bit 7 lets a
channel be reversed. Bit 1 ("Ignore MAVLink Overrides", B-D14) makes the FC use no
value of an ``RC_CHANNELS_OVERRIDE`` or ``MANUAL_CONTROL``: without it the Cubie's
system ID can hold channel 7 low and channel 5 high against the radio (B-F73).

No rule holds ``RC_OVERRIDE_TIME`` (B-F86, B-F90). With bit 1 the FC reads the
receiver whatever the timeout is (4.7.0 source, ``RC_Channel::update``), so the
value changes nothing that the FC flies. A file without bit 1 (a controller
through a ground station) fails this rule, and must bring its own rule for the
timeout."""

GCS_BLOCK_GUIDED = 1 << 4
"""``FLTMODE_GCSBLOCK`` bit 4: a MAVLink mode command cannot select GUIDED (B-D15). The
bit number is the place of the mode in the list of ``Copter::gcs_mode_enabled`` (4.7.0
source), not the mode number. The rule wants this bit and no other: the owner decided
GUIDED only, and each other bit takes a mode away from a ground station (B-F91). RTL and
LAND are not in the list, so no value can block them ([M10] needs both)."""

FENCE_LOCKS_MODE = 1
"""``FENCE_OPTIONS`` bit 0: after a fence action the FC refuses each mode change
until the breach is cleared. Stage 1 is such a mode change (B-F86)."""

PLAN_OPTION_CHANNELS = frozenset({5, 6, 7, 8})
"""The channels whose ``RCn_OPTION`` line has its own rule: 5 (R07), 6 (R05),
7 (R21) and 8 (R06). The channel plan gives no other channel an FC function."""

ARM_ESTOP, MOTOR_ESTOP = 165, 31
"""RC options "Arm / Emergency Motor Stop" and "Motor Emergency Stop". The two
share one stop flag in the FC: a press on a channel with 31 clears a stop that
165 set (B-F46)."""

ARM_OPTIONS = frozenset({41, 153, 154, ARM_ESTOP})
"""Every RC option that arms from a switch: ArmDisarm (41 up to 4.1, 153 from
4.2), ArmDisarm with AirMode (154) and Arm / Emergency Motor Stop."""

DISARM_DELAY_S = 10.0
"""The tested value (B-F46). The FC disarms after half of it once the stop is
active. With 0 the FC never disarms by itself, and the motors start again
whenever the switch goes high."""


def _rc_options(p: dict[str, float], wanted: frozenset[int]) -> list[str]:
    return sorted(k for k, v in p.items() if re.match(r"^RC\d+_OPTION$", k) and int(v) in wanted)


def _estop(p: dict[str, float]) -> str | None:
    got = p.get(ARM_STOP_CHANNEL)
    if got != ARM_ESTOP:
        return f"{ARM_STOP_CHANNEL} is {got}, expected {ARM_ESTOP} (Arm / Emergency Motor Stop)"
    shared = _rc_options(p, frozenset({MOTOR_ESTOP}))
    if shared:
        return (
            f"{shared} is Motor Emergency Stop ({MOTOR_ESTOP}); it shares the stop flag "
            f"with {ARM_ESTOP} and can clear a stop (B-F46)"
        )
    delay = p.get("DISARM_DELAY")
    if delay != DISARM_DELAY_S:
        return (
            f"DISARM_DELAY is {delay}, expected {DISARM_DELAY_S:g}: the FC disarms after "
            "half of it once the stop is active"
        )
    return None


def _land_switch(p: dict[str, float]) -> str | None:
    got = p.get(LAND_CHANNEL)
    if got != LAND_MODE:
        return f"{LAND_CHANNEL} is {got}, expected {LAND_MODE} (LAND Mode)"
    extra = [k for k in _rc_options(p, frozenset({LAND_MODE})) if k != LAND_CHANNEL]
    if extra:
        return f"{extra} is a second LAND switch; a move of one switch cancels the other"
    return None


def _landing_not_cancelled(p: dict[str, float]) -> str | None:
    v = p.get("PILOT_THR_BHV")
    if v is None or v != int(v) or v < 0:
        return f"PILOT_THR_BHV is {v}; the file must hold it, so that an old value cannot stay"
    if int(v) & THR_BHV_CANCELS_LANDING:
        return f"PILOT_THR_BHV {v:g} sets bit 1: a high throttle stick would cancel a landing"
    return None


def _rc_options_value(p: dict[str, float]) -> str | None:
    v = p.get("RC_OPTIONS")
    if v != RC_OPTIONS_BASELINE:
        return (
            f"RC_OPTIONS is {v}, expected {RC_OPTIONS_BASELINE} (bits 1, 5, 9 and 13 only): a "
            "different value can make the FC ignore the receiver, take RC overrides from "
            "MAVLink, or read a switch the other way"
        )
    return None


def _fence_keeps_modes_free(p: dict[str, float]) -> str | None:
    v = p.get("FENCE_OPTIONS")
    if v is None or v != int(v) or v < 0:
        return f"FENCE_OPTIONS is {v}; the file must hold it, so that an old value cannot stay"
    if int(v) & FENCE_LOCKS_MODE:
        return (
            f"FENCE_OPTIONS {v:g} sets bit 0: after a fence action the FC would refuse LAND "
            "from the stage 1 switch"
        )
    return None


def _gcs_cannot_select_guided(p: dict[str, float]) -> str | None:
    v = p.get("FLTMODE_GCSBLOCK")
    if v is None or v != int(v) or v < 0:
        return f"FLTMODE_GCSBLOCK is {v}; the file must hold it, so that an old value cannot stay"
    if not int(v) & GCS_BLOCK_GUIDED:
        return (
            f"FLTMODE_GCSBLOCK {v:g} has bit 4 clear: a MAVLink mode command could select "
            "GUIDED and end a stage 1 landing"
        )
    if int(v) != GCS_BLOCK_GUIDED:
        return (
            f"FLTMODE_GCSBLOCK is {v:g}, expected {GCS_BLOCK_GUIDED} (bit 4, GUIDED, only): "
            "only the GUIDED bit is decided (B-D15)"
        )
    return None


def _no_stray_rc_option(p: dict[str, float]) -> str | None:
    stray = sorted(
        k
        for k, v in p.items()
        if (m := re.match(r"^RC(\d+)_OPTION$", k))
        and int(m.group(1)) not in PLAN_OPTION_CHANNELS
        and v != 0
    )
    if stray:
        return f"{stray} gives an FC function to a channel that the channel plan does not use"
    return None


def _one_arm_switch(p: dict[str, float]) -> str | None:
    extra = [k for k in _rc_options(p, ARM_OPTIONS) if k != ARM_STOP_CHANNEL]
    if extra:
        return f"{extra} would arm from a second switch; only {ARM_STOP_CHANNEL} may arm"
    if int(p.get("GUID_OPTIONS", 0)) & 1:
        return "GUID_OPTIONS bit 0 lets the transmitter arm in GUIDED"
    return None


def _spin_order(p: dict[str, float]) -> str | None:
    arm, mn = p.get("MOT_SPIN_ARM"), p.get("MOT_SPIN_MIN")
    if arm is None or mn is None:
        return "MOT_SPIN_ARM and MOT_SPIN_MIN must both be in the file"
    return None if arm <= mn else f"MOT_SPIN_ARM {arm:g} is above MOT_SPIN_MIN {mn:g}"


def _batt_order(p: dict[str, float]) -> str | None:
    keys = (
        "MOT_BAT_VOLT_MIN",
        "BATT_CRT_VOLT",
        "BATT_LOW_VOLT",
        "BATT_ARM_VOLT",
        "MOT_BAT_VOLT_MAX",
    )
    vals = [p.get(k) for k in keys]
    if any(v is None for v in vals):
        return f"need all of {keys}"
    if not all(a < b for a, b in zip(vals, vals[1:], strict=False)):
        return f"expected {' < '.join(keys)}, got {vals}"
    crt, low, cap = p.get("BATT_CRT_MAH"), p.get("BATT_LOW_MAH"), p.get("BATT_CAPACITY")
    if None in (crt, low, cap) or not 0 < crt < low < cap:  # type: ignore[operator]
        return f"expected 0 < BATT_CRT_MAH < BATT_LOW_MAH < BATT_CAPACITY, got {crt}, {low}, {cap}"
    return None


def _fence(p: dict[str, float]) -> str | None:
    if p.get("FENCE_ENABLE") != 1 or int(p.get("FENCE_TYPE", 0)) & 3 != 3:
        return "the fence must be on with the altitude and circle types"
    if not p.get("FENCE_RADIUS", 0) > 60:
        return "FENCE_RADIUS must be above the mission's 60 m geofence (contract §9)"
    if not p.get("RTL_ALT_M", 1e9) < p.get("FENCE_ALT_MAX", 0):
        return "RTL_ALT_M must be below FENCE_ALT_MAX"
    return None


def _guided_timeout(p: dict[str, float]) -> str | None:
    if not 0.1 <= p.get("GUID_TIMEOUT", 0) <= 3.0:
        return "GUID_TIMEOUT must be in [0.1, 3] s (E1-F21: 3 s is the tested value)"
    return None


def _failsafe_options(p: dict[str, float]) -> str | None:
    v = p.get("FS_OPTIONS")
    if v is None or v != int(v) or v < 0:
        return f"FS_OPTIONS is {v}; a bitmask is needed"
    if int(v) & 0b111:
        return f"FS_OPTIONS {v:g} sets a bit of 0 to 2: a failsafe would continue in AUTO or GUIDED"
    if not int(v) & FS_OPTIONS_PILOT_MODES:
        return f"FS_OPTIONS {v:g} has bit 4 clear: companion loss would force RTL in a pilot mode"
    if not int(v) & FS_OPTIONS_LANDING:
        return f"FS_OPTIONS {v:g} has bit 3 clear: a failsafe would change a landing into RTL"
    want = FS_OPTIONS_PILOT_MODES | FS_OPTIONS_LANDING
    if int(v) != want:
        return f"FS_OPTIONS is {v:g}, expected {want} (bits 3 and 4 only)"
    return None


def _companion_loss(p: dict[str, float]) -> str | None:
    if p.get("FS_GCS_ENABLE") != 1:
        return f"FS_GCS_ENABLE is {p.get('FS_GCS_ENABLE')}, expected 1 (RTL, V-D13)"
    sysid, hi = p.get("MAV_GCS_SYSID"), p.get("MAV_GCS_SYSID_HI")
    if sysid != COMPANION_SYSID:
        return f"MAV_GCS_SYSID is {sysid}, expected {COMPANION_SYSID:g} (the companion's system ID)"
    if hi is None or hi >= sysid:
        return (
            f"MAV_GCS_SYSID_HI is {hi}; it must be below MAV_GCS_SYSID, or a second "
            "MAVLink system (a ground station) can hide a companion loss"
        )
    return None


def _companion_timeout(p: dict[str, float]) -> str | None:
    t = p.get("FS_GCS_TIMEOUT")
    if t is None or not 3.0 <= t <= 5.0:
        return f"FS_GCS_TIMEOUT is {t}; it must be in [3, 5] s"
    return None


def _log_bits(p: dict[str, float]) -> str | None:
    v = int(p.get("LOG_BITMASK", 0))
    return None if v & 1 and v & (1 << 12) else "LOG_BITMASK needs Fast Attitude (0) and PID (12)"


def _forbidden(p: dict[str, float]) -> str | None:
    bad = [
        f"{name} ({why})"
        for name in sorted(p)
        for pattern, why in FORBIDDEN_PATTERNS
        if re.search(pattern, name)
    ]
    return None if not bad else "must not be in the baseline: " + ", ".join(bad)


RULES: tuple[tuple[str, str, Callable[[dict[str, float]], str | None]], ...] = (
    ("R01", "X quad: FRAME_CLASS 1 (V-F1)", _eq("FRAME_CLASS", 1)),
    ("R02", "Companion on SERIAL1 is MAVLink2 ([F1], brief §2)", _eq("SERIAL1_PROTOCOL", 2)),
    ("R03", "Companion baud 921600 (brief §2)", _eq("SERIAL1_BAUD", 921)),
    ("R04", "Switch gives ALT_HOLD / GUIDED / RTL; GUIDED only at centre (E1-D16)", _switch_modes),
    ("R05", "The mode channel has no RC option", _mode_channel),
    ("R06", "Approve channel RC 8 is a plain channel ([F7], §9)", _eq("RC8_OPTION", 0)),
    (
        "R07",
        "The arm switch on RC 5 is the motor stop, stage 2; nothing shares its stop flag (B-D10)",
        _estop,
    ),
    (
        "R08",
        "No second arm switch (B-D10); no transmitter arming in GUIDED (E1-D4)",
        _one_arm_switch,
    ),
    ("R09", "Arming checks all on", _eq("ARMING_SKIPCHK", 0)),
    ("R10", "Radio failsafe is RTL (V-D13)", _eq("FS_THR_ENABLE", 1)),
    (
        "R11",
        "A failsafe is never ignored in GUIDED or AUTO; only companion loss in a pilot mode "
        "(B-D5); a landing continues (B-D12)",
        _failsafe_options,
    ),
    ("R12", "Fence on, outside the mission geofence; RTL below the ceiling", _fence),
    ("R13", "GUID_TIMEOUT is not above the tested 3 s (E1-F21)", _guided_timeout),
    ("R14", "Battery thresholds are ordered", _batt_order),
    ("R15", "MOT_SPIN_ARM <= MOT_SPIN_MIN", _spin_order),
    ("R16", "Harmonic notch stays off until it is set up from a log", _eq("INS_HNTCH_ENABLE", 0)),
    ("R17", "Logging has fast attitude and PID", _log_bits),
    ("R18", "No calibration, tuning, site or simulator value", _forbidden),
    ("R19", "Companion loss gives RTL; the FC watches the companion only (B-D5)", _companion_loss),
    (
        "R20",
        "Companion-loss timeout: one lost 1 Hz heartbeat does not trigger; at most 5 s (B-D5)",
        _companion_timeout,
    ),
    (
        "R21",
        "Stage 1 of the emergency stop: RC 7 selects LAND; no second LAND switch (B-D12)",
        _land_switch,
    ),
    ("R22", "A high throttle stick does not cancel a landing (B-D12)", _landing_not_cancelled),
    (
        "R23",
        "RC_OPTIONS is 8738: the FC reads the receiver, ignores RC overrides (B-D14), "
        "no switch is reversed (B-F86)",
        _rc_options_value,
    ),
    (
        "R24",
        "A fence action does not lock the mode: FENCE_OPTIONS is in the file, bit 0 clear (B-F86)",
        _fence_keeps_modes_free,
    ),
    (
        "R25",
        "No RC option on a channel outside the channel plan (1 to 4, 9 to 16) (B-F86)",
        _no_stray_rc_option,
    ),
    (
        "R26",
        "MAVLink cannot select GUIDED: FLTMODE_GCSBLOCK is 16, the GUIDED bit only (B-D15)",
        _gcs_cannot_select_guided,
    ),
)
"""Project rules. A rule returns None (holds) or the reason it fails."""


def run_lint(params: dict[str, float]) -> int:
    failures = 0
    for rule_id, text, fn in RULES:
        problem = fn(params)
        print(f"  {'ok  ' if problem is None else 'FAIL'} {rule_id} {text}")
        if problem is not None:
            failures += 1
            print(f"       {problem}")
    print(f"lint: {len(params)} parameters, {len(RULES)} rules, {failures} failed")
    return 1 if failures else 0


# --------------------------------------------------------------------------
# meta: ArduPilot's published parameter metadata
# --------------------------------------------------------------------------


@dataclass(frozen=True)
class ParamMeta:
    name: str
    human: str
    rng: tuple[float, float] | None
    values: tuple[float, ...]
    bits: tuple[int, ...]
    read_only: bool


def default_pdef_path(release: str) -> Path:
    return REPO / "_local" / "ardupilot-pdef" / f"Copter-{release}" / "apm.pdef.xml"


def sha256_of(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def download_pdef(release: str, dest: Path) -> None:
    url = PDEF_URL.format(release=release)
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(".download")
    req = urllib.request.Request(url, headers={"User-Agent": "param-check"})
    with urllib.request.urlopen(req, timeout=120) as resp:
        tmp.write_bytes(resp.read())
    tmp.replace(dest)
    print(f"meta: downloaded {url}")


def load_pdef(path: Path) -> dict[str, ParamMeta]:
    """Parse ``apm.pdef.xml``. Vehicle parameters are named ``ArduCopter:NAME``;
    library parameters carry the bare name."""
    out: dict[str, ParamMeta] = {}
    for el in ET.parse(path).getroot().iter("param"):
        name = (el.get("name") or "").split(":", 1)[-1]
        fields = {f.get("name"): (f.text or "") for f in el.findall("field")}
        rng = None
        if "Range" in fields:
            lo, hi = fields["Range"].split()
            rng = (float(lo), float(hi))
        values = []
        for v in el.iter("value"):
            try:
                values.append(float(v.get("code") or ""))
            except ValueError:
                continue
        bits = tuple(int(b.get("code") or "-1") for b in el.iter("bit"))
        out[name] = ParamMeta(
            name=name,
            human=el.get("humanName") or "",
            rng=rng,
            values=tuple(values),
            bits=bits,
            read_only=fields.get("ReadOnly", "").lower() == "true",
        )
    return out


def check_value(meta: ParamMeta, value: float) -> tuple[str, str | None]:
    """``(kind, problem)``: which documented constraint applied, and why it
    fails (None when it holds). A range wins over an enumeration: ArduPilot
    lists example values beside a range for several parameters."""
    if meta.read_only:
        return "read-only", "the parameter is read-only"
    if meta.rng is not None:
        lo, hi = meta.rng
        ok = lo <= value <= hi
        return (
            "range",
            None if ok else f"{value:g} is outside the documented range [{lo:g}, {hi:g}]",
        )
    if meta.bits:
        if value != int(value) or value < 0:
            return "bitmask", f"{value:g} is not a bitmask"
        unknown = [b for b in range(32) if int(value) >> b & 1 and b not in meta.bits]
        return "bitmask", None if not unknown else f"{int(value)} sets undocumented bits {unknown}"
    if meta.values:
        ok = value in meta.values
        return "enum", None if ok else f"{value:g} is not a documented value"
    return "unbounded", None


def run_meta(params: dict[str, float], pdef: Path, release: str) -> int:
    got = sha256_of(pdef)
    want = PDEF_SHA256.get(release)
    note = "" if want is None else (" (matches the recorded hash)" if got == want else "")
    print(f"meta: {pdef}\nmeta: sha256 {got}{note}")
    if want is not None and got != want:
        print(f"meta: WARNING: recorded hash for {release} is {want}; the published file changed")
    meta = load_pdef(pdef)
    print(f"meta: {len(meta)} parameters documented for Copter {release}")
    failures = 0
    kinds: dict[str, list[str]] = {}
    for name, value in params.items():
        if name not in meta:
            failures += 1
            print(f"  FAIL {name}: not a Copter {release} parameter")
            continue
        kind, problem = check_value(meta[name], value)
        kinds.setdefault(kind, []).append(name)
        if problem is not None:
            failures += 1
            print(f"  FAIL {name}: {problem}")
    for kind in ("range", "enum", "bitmask", "unbounded"):
        names = kinds.get(kind, [])
        print(f"meta: {len(names):3d} checked as {kind}")
    if kinds.get("unbounded"):
        print("meta: no documented range, values or bits (name checked only):")
        print("      " + ", ".join(sorted(kinds["unbounded"])))
    print(f"meta: {len(params)} parameters, {failures} failed")
    return 1 if failures else 0


# --------------------------------------------------------------------------
# sitl: read the values back from the pinned SITL
# --------------------------------------------------------------------------


def _f32(value: float) -> float:
    return struct.unpack("<f", struct.pack("<f", value))[0]


READ_ONLY_SENDS = frozenset({"HEARTBEAT", "PARAM_REQUEST_LIST", "PARAM_REQUEST_READ"})
"""The only MAVLink messages the read-back may send ([F1]; finding B-F96). A GCS
heartbeat and the two parameter requests change nothing on the vehicle."""

GCS_SYSID, GCS_COMPID = 255, 190
"""The read-back's own MAVLink ID: a ground station's (Mission Planner's). Never
system 1: the baseline's companion-loss failsafe watches system 1 (B-D5), and a
heartbeat from system 1 would hide a companion loss (fc README section 11.5)."""


class ReadOnlyError(RuntimeError):
    """The read-back was asked to send a message that is not a read."""


class ParamReader:
    """Reads an autopilot's parameters over one MAVLink byte stream.

    ``write`` takes the bytes of one frame; ``read`` returns the bytes that came
    in (``b""`` when none). :meth:`send` refuses every message type outside
    :data:`READ_ONLY_SENDS`, so this class has no parameter-write path and no
    command path. ``target`` is the autopilot's (system, component); with None it
    is taken from the first autopilot ``HEARTBEAT`` heard.
    """

    def __init__(
        self,
        write: Callable[[bytes], object],
        read: Callable[[], bytes],
        target: tuple[int, int] | None = None,
    ) -> None:
        # Imported here: lint and meta need only the standard library. The
        # encoder is the pilot link's own (pymavlink, ardupilotmega v2).
        from pymavlink.dialects.v20 import ardupilotmega as mavlink2

        self._mavlink2 = mavlink2
        self._write, self._read = write, read
        self._enc = mavlink2.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=GCS_COMPID)
        self._parser = mavlink2.MAVLink(None)
        self._parser.robust_parsing = True
        self.target = target
        self.heartbeat_msg: object | None = None  # the newest HEARTBEAT of the target
        self.heard: dict[tuple[int, int], str] = {}  # every HEARTBEAT source and its type
        self.statustext: list[str] = []  # STATUSTEXT of the target, in order
        self.sent: dict[str, int] = {}  # message type -> count, for the report

    def send(self, msg: object) -> None:
        kind = msg.get_type()  # type: ignore[attr-defined]
        if kind not in READ_ONLY_SENDS:
            raise ReadOnlyError(
                f"{kind} is not a read; the read-back sends only {sorted(READ_ONLY_SENDS)}"
            )
        self._write(bytes(msg.pack(self._enc)))  # type: ignore[attr-defined]
        self.sent[kind] = self.sent.get(kind, 0) + 1

    def heartbeat(self) -> None:
        m = self._mavlink2
        self.send(
            self._enc.heartbeat_encode(
                m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE
            )
        )

    def request_list(self) -> None:
        assert self.target is not None
        self.send(self._enc.param_request_list_encode(*self.target))

    def request_read(self, name: str) -> None:
        assert self.target is not None
        self.send(self._enc.param_request_read_encode(*self.target, name.encode("ascii"), -1))

    def poll(self) -> list[object]:
        """The messages of the target that came in since the last poll."""
        out = []
        for msg in self._parser.parse_buffer(self._read()) or []:
            kind = msg.get_type()
            if kind == "BAD_DATA":
                continue
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            if kind == "HEARTBEAT":
                entry = self._mavlink2.enums["MAV_TYPE"].get(msg.type)
                self.heard[src] = entry.name if entry is not None else str(msg.type)
                if self.target is None and msg.autopilot != self._mavlink2.MAV_AUTOPILOT_INVALID:
                    self.target = src
            if src != self.target:
                continue
            if kind == "HEARTBEAT":
                self.heartbeat_msg = msg
            elif kind == "STATUSTEXT":
                self.statustext.append(msg.text)
            out.append(msg)
        return out


def read_param_table(reader: ParamReader, names: list[str]) -> tuple[dict[str, float], int, bool]:
    """Every parameter of the target: ``(values, count the FC gave, table complete)``.

    The whole table first, then by name whatever the stream dropped. With one
    request and no heartbeat the SITL stream stopped at 32 of 1369 (2026-11-27).
    With a 1 Hz GCS heartbeat and a repeated request (at most 4) it completes.
    Which of the two fixed it was not isolated.
    """
    values: dict[str, float] = {}
    count = 0

    def take() -> None:
        nonlocal count
        for msg in reader.poll():
            if msg.get_type() == "PARAM_VALUE":  # type: ignore[attr-defined]
                values[msg.param_id] = float(msg.param_value)  # type: ignore[attr-defined]
                count = max(count, int(msg.param_count))  # type: ignore[attr-defined]

    reader.request_list()
    deadline = time.monotonic() + 180.0
    last_n, last_t, last_hb, requests = -1, time.monotonic(), time.monotonic(), 1
    while time.monotonic() < deadline:
        take()
        now = time.monotonic()
        if count and len(values) >= count:
            break
        if now - last_hb >= 1.0:
            reader.heartbeat()
            last_hb = now
        if len(values) != last_n:
            last_n, last_t = len(values), now
        elif now - last_t > 5.0:
            if requests >= 4:
                break
            reader.request_list()
            requests += 1
            last_t = now
        time.sleep(0.01)
    table_complete = bool(count) and len(values) >= count
    for name in names:
        for _ in range(3):
            if name in values:
                break
            reader.request_read(name)
            t_end = time.monotonic() + 1.5
            while name not in values and time.monotonic() < t_end:
                take()
                time.sleep(0.01)
    return values, count, table_complete


def compare_params(
    params: dict[str, float], values: dict[str, float]
) -> tuple[list[str], list[tuple[str, float, float]], list[str]]:
    """``(equal, different, missing)``. ArduPilot holds a parameter as float32, so
    the file's value is rounded to float32 first; then a relative 1e-6 decides."""
    missing = sorted(n for n in params if n not in values)
    equal, wrong = [], []
    for name, want in params.items():
        if name not in values:
            continue
        if abs(values[name] - _f32(want)) > 1e-6 * max(1.0, abs(want)):
            wrong.append((name, want, values[name]))
        else:
            equal.append(name)
    return equal, wrong, missing


def make_baseline_sitl(param_file: Path, paths: object, instance: int) -> object:
    """A pinned SITL with ``param_file`` as a third defaults file, after copter.parm
    and the companion stream file. A defaults file is not a parameter write ([F1])."""
    from skyweave2.drone.sitl import SitlInstance

    class BaselineSitl(SitlInstance):
        def prepare(self) -> list[str]:
            argv = super().prepare()
            assert self.workdir is not None
            copy = self.workdir / param_file.name
            copy.write_bytes(param_file.read_bytes())
            i = argv.index("--defaults") + 1
            argv[i] = f"{argv[i]},{copy}"
            return argv

    return BaselineSitl(paths, instance=instance)  # type: ignore[arg-type]


def run_sitl(params: dict[str, float], param_file: Path, dump: Path | None) -> int:
    from skyweave2.drone.sitl import ensure_sitl, free_instance

    sitl = make_baseline_sitl(param_file, ensure_sitl(), free_instance())
    try:
        pilot = sitl.start(timeout_s=60.0)  # type: ignore[attr-defined]
        reader = ParamReader(
            pilot._transport.send, pilot._transport.recv, (pilot.fc_sysid, pilot.fc_compid)
        )
        values, count, table_complete = read_param_table(reader, list(params))
        log = sitl.log_text()  # type: ignore[attr-defined]
    finally:
        sitl.stop()  # type: ignore[attr-defined]

    print(f"sitl: read {len(values)} of {count} SITL parameters (table complete: {table_complete})")
    if dump is not None:
        dump.parent.mkdir(parents=True, exist_ok=True)
        dump.write_text("".join(f"{k},{values[k]:.9g}\n" for k in sorted(values)))
        print(f"sitl: wrote {dump}")
    _, wrong, missing = compare_params(params, values)
    for name, want, got in wrong:
        print(f"  FAIL {name}: file {want:g}, SITL reads {got:g}")
    ignored = sorted(set(re.findall(r"Ignored unknown param (\S+)", log)))
    if ignored:
        print("sitl: SITL's own report of names it does not know: " + ", ".join(ignored))
    print(f"sitl: {len(params) - len(missing) - len(wrong)} read back equal, {len(wrong)} differ")
    print(f"sitl: {len(missing)} not in SITL (hardware-only, cannot be checked here):")
    if missing:
        print("      " + ", ".join(missing))
    if not table_complete and missing:
        print("sitl: WARNING: the table was incomplete; a missing name was asked for 3 times")
    return 1 if wrong else 0


# --------------------------------------------------------------------------
# fc: read the values back from a real FC (read only)
# --------------------------------------------------------------------------

FIRMWARE_RE = re.compile(r"^Ardu\w+ V\d")
"""The first banner line of ArduPilot, for example ``ArduCopter V4.7.0 (<git hash>)``.
ArduPilot sends its banner as STATUSTEXT when it gets ``PARAM_REQUEST_LIST``."""


def run_fc(params: dict[str, float], connect: str, baud: int, dump: Path, timeout_s: float) -> int:
    """Exit 0: every line reads back equal. 1: a line differs. 3: no line differs,
    but a line is not on the FC. 2: no connection or no autopilot heartbeat."""
    if Path(connect).is_file():
        print(f"error: {connect} is a file, not a link to an FC", file=sys.stderr)
        return 2
    from pymavlink import mavutil

    try:
        conn = mavutil.mavlink_connection(
            connect, baud=baud, source_system=GCS_SYSID, source_component=GCS_COMPID
        )
    except ModuleNotFoundError as exc:
        print(
            f"error: {exc}. A serial device needs pyserial, which the lock file does not "
            "hold: run with `uv run --no-project --with pymavlink==2.4.50 --with pyserial "
            "python deploy/fc/check_params.py fc ...`",
            file=sys.stderr,
        )
        return 2
    except Exception as exc:  # noqa: BLE001 - any failure to open is a usage error here
        print(f"error: cannot open {connect}: {exc}", file=sys.stderr)
        return 2

    def read() -> bytes:
        data = conn.recv(4096)
        return data.encode("latin-1") if isinstance(data, str) else bytes(data or b"")

    reader = ParamReader(conn.write, read)
    try:
        print(f"fc: connected to {connect}; it sends only {', '.join(sorted(READ_ONLY_SENDS))}")
        deadline = time.monotonic() + timeout_s
        last_hb = 0.0
        while reader.heartbeat_msg is None and time.monotonic() < deadline:
            if time.monotonic() - last_hb >= 1.0:
                reader.heartbeat()
                last_hb = time.monotonic()
            reader.poll()
            time.sleep(0.01)
        if reader.heartbeat_msg is None:
            print(f"error: no autopilot HEARTBEAT in {timeout_s:g} s on {connect}", file=sys.stderr)
            return 2
        hb = reader.heartbeat_msg
        armed = bool(hb.base_mode & reader._mavlink2.MAV_MODE_FLAG_SAFETY_ARMED)  # type: ignore[attr-defined]
        sysid, compid = reader.target  # type: ignore[misc]
        state = "ARMED" if armed else "disarmed"
        print(f"fc: autopilot is system {sysid}, component {compid}; {state}")
        values, count, table_complete = read_param_table(reader, list(params))
        t_end = time.monotonic() + 1.0  # the banner can come after the last value
        while not any(FIRMWARE_RE.match(t) for t in reader.statustext) and time.monotonic() < t_end:
            reader.poll()
            time.sleep(0.01)
    finally:
        conn.close()

    firmware = next((t for t in reader.statustext if FIRMWARE_RE.match(t)), None)
    print(f"fc: firmware: {firmware or 'not reported (no banner STATUSTEXT seen)'}")
    for text in dict.fromkeys(reader.statustext):
        print(f"fc: statustext: {text}")
    heard = ", ".join(f"{s}/{c} {t}" for (s, c), t in sorted(reader.heard.items()))
    print(f"fc: heartbeats heard from (system/component type): {heard}")
    print(f"fc: read {len(values)} of {count} FC parameters (table complete: {table_complete})")
    dump.parent.mkdir(parents=True, exist_ok=True)
    header = [f"# check_params.py fc: system {sysid}, component {compid}"]
    header += [f"# statustext: {t}" for t in dict.fromkeys(reader.statustext)]
    dump.write_text(
        "\n".join(header) + "\n" + "".join(f"{k},{values[k]:.9g}\n" for k in sorted(values))
    )
    print(f"fc: wrote {dump}")

    equal, wrong, missing = compare_params(params, values)
    for name, want, got in wrong:
        print(f"  DIFF {name}: file {want:g}, FC reads {got:g}")
    n_eq, n_diff, n_miss = len(equal), len(wrong), len(missing)
    print(f"fc: {n_eq} equal, {n_diff} different, {n_miss} in the file and not on the FC")
    if missing:
        print("      " + ", ".join(missing))
    if not table_complete and missing:
        print("fc: WARNING: the table was incomplete; a missing name was asked for 3 times")
    print("fc: sent " + ", ".join(f"{k} x{n}" for k, n in sorted(reader.sent.items())))
    return 1 if wrong else 3 if missing else 0


# --------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("check", choices=("lint", "meta", "sitl", "fc"))
    ap.add_argument("--file", type=Path, default=DEFAULT_PARAM_FILE, help="the parameter file")
    ap.add_argument("--release", default=DEFAULT_RELEASE, help="Copter release (meta)")
    ap.add_argument("--pdef", type=Path, default=None, help="apm.pdef.xml (meta)")
    ap.add_argument("--download", action="store_true", help="fetch apm.pdef.xml if missing (meta)")
    ap.add_argument(
        "--dump", type=Path, default=None, help="write every parameter (sitl; fc: needed)"
    )
    ap.add_argument("--connect", default=None, help="pymavlink connection string of the FC (fc)")
    ap.add_argument("--baud", type=int, default=115200, help="serial baud rate (fc)")
    ap.add_argument("--timeout", type=float, default=10.0, help="seconds to wait for the FC (fc)")
    args = ap.parse_args(argv)
    if args.check == "fc" and (args.connect is None or args.dump is None):
        ap.error("fc needs --connect and --dump")

    try:
        params = parse_param_file(args.file)
    except (OSError, ParamFileError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print(f"{args.file.name}: {len(params)} parameters")

    if args.check == "lint":
        return run_lint(params)
    if args.check == "meta":
        pdef = args.pdef or default_pdef_path(args.release)
        if not pdef.is_file():
            if not args.download:
                print(f"error: {pdef} is missing; run with --download (network)", file=sys.stderr)
                return 2
            download_pdef(args.release, pdef)
        return run_meta(params, pdef, args.release)
    if args.check == "fc":
        return run_fc(params, args.connect, args.baud, args.dump, args.timeout)
    return run_sitl(params, args.file, args.dump)


if __name__ == "__main__":
    raise SystemExit(main())
