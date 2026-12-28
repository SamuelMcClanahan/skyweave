"""The flight check: ArduCopter 4.7.0 flies the full simulator ([X6]).

One scripted flight proves the chain end to end: SITL on the JSON backend,
the bridge, the force model and a plant. The pilot arms in GUIDED, takes
off, hovers, flies north at a set speed, and lands. The same check runs on
the reference plant (any machine) and on the Isaac Sim plant (GPU day), so
the two can be compared number for number.

Every number in the report comes from MAVLink: ``SIM_STATE`` is the truth
ArduPilot received from the physics, ``LOCAL_POSITION_NED`` is the EKF's
estimate, ``SERVO_OUTPUT_RAW`` is the motor command. So the check works the
same when the bridge runs in another process (Isaac Sim's interpreter).
Times are SITL boot time. Wall-clock reads are process-control timeouts only.

Parameters reach SITL through the launch defaults file only ([F1]): the
operator's airframe entries (``environment.CONE_X``) with the model's
``fc_params`` laid over them, the model's ``SIM_*`` sensor entries, and
``SIM_RATE_HZ``. The report's ``fc_params`` holds the FC entries of that file.
"""

from __future__ import annotations

import math
import statistics
import threading
import time
from collections.abc import Callable, Mapping
from typing import Any

from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.fullsim.bridge import DEFAULT_PHYSICS_HZ, SimBridge, Simulator
from skyweave2.drone.fullsim.forces import Wind
from skyweave2.drone.fullsim.model import VehicleModel
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.harness.environment import CONE_X
from skyweave2.drone.harness.sitl_loop import Home, truth_from_sim_state
from skyweave2.drone.sitl import DEFAULT_HOME, PilotLink, SitlInstance, SitlPaths

TAKEOFF_ALT_M = 10.0
HOVER_S = 10.0
CRUISE_MPS = 5.0
CRUISE_S = 8.0
VELOCITY_TYPE_MASK = 1479  # velocity and yaw rate used ([F6])
HOVER_RATE_P2P_MAX_DPS = 30.0  # Provisional (SIM-F45): 0.7 calm, 9 in wind; 54 oscillates
HOVER_PWM_P2P_MAX_US = 100.0  # Provisional (SIM-F46): up to 30 in wind; 173 and more oscillates


class CheckError(RuntimeError):
    """The scripted flight could not go on (the report says where)."""


def sitl_for(
    paths: SitlPaths,
    model: VehicleModel,
    *,
    instance: int,
    speedup: float,
    physics_hz: int = DEFAULT_PHYSICS_HZ,
    fc_params: Mapping[str, float] | None = None,
) -> SitlInstance:
    """SITL on the JSON backend for ``model`` (defaults file only).

    The FC flies ``CONE_X.params`` with the model's ``fc_params`` over them, or exactly
    ``fc_params`` when the caller gives it."""
    extra = dict({**CONE_X.params, **model.fc_params} if fc_params is None else fc_params)
    extra.update(model.sitl_params)
    extra["SIM_RATE_HZ"] = float(physics_hz)
    return SitlInstance(paths, instance=instance, speedup=speedup, model="JSON", extra_params=extra)


def _fc_settings(sitl: SitlInstance) -> dict[str, float]:
    """The flight-controller entries of a SITL's defaults file, for the report."""
    return {k: float(v) for k, v in sitl.extra_params.items() if not k.startswith("SIM_")}


class _Flight:
    """The pilot on SERIAL0, and the truth log it keeps."""

    def __init__(self, pilot: PilotLink, home: Home) -> None:
        self.pilot = pilot
        self.home = home
        self._mav = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
        self.boot_ms: int | None = None
        self.rows: list[dict[str, float]] = []  # one per SIM_STATE
        self._servo: tuple[float, ...] = ()
        self._ekf: tuple[float, float, float] | None = None

    def pump(self) -> None:
        for msg in self.pilot.poll():
            kind = msg.get_type()
            if kind == "ATTITUDE":
                self.boot_ms = int(msg.time_boot_ms)
            elif kind == "SERVO_OUTPUT_RAW":
                self._servo = tuple(float(getattr(msg, f"servo{i}_raw")) for i in range(1, 5))
            elif kind == "LOCAL_POSITION_NED":
                self._ekf = (float(msg.x), float(msg.y), float(msg.z))
            elif kind == "SIM_STATE" and self.boot_ms is not None:
                pose, vel = truth_from_sim_state(msg, self.home)
                row = {
                    "t": self.boot_ms / 1000.0,
                    "n": pose.pos_ned[0], "e": pose.pos_ned[1], "d": pose.pos_ned[2],
                    "vn": vel[0], "ve": vel[1], "vd": vel[2],
                    "roll": pose.roll, "pitch": pose.pitch, "yaw": pose.yaw,
                    "pwm": statistics.fmean(self._servo) if self._servo else math.nan,
                    # true body rates, rad/s (SITL.cpp sim_state_send at Copter-4.7.0)
                    "p": float(msg.xgyro), "q": float(msg.ygyro), "r": float(msg.zgyro),
                }  # fmt: skip
                row.update({f"pwm{i}": v for i, v in enumerate(self._servo, start=1)})
                if self._ekf is not None:
                    row["ekf_err"] = math.dist(self._ekf, pose.pos_ned)
                self.rows.append(row)

    def streams(self) -> None:
        for msg_id, hz in (
            (mavlink2.MAVLINK_MSG_ID_ATTITUDE, 20.0),
            (mavlink2.MAVLINK_MSG_ID_SIM_STATE, 20.0),
            (mavlink2.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 10.0),
            (mavlink2.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 10.0),
        ):
            self.pilot.request_interval(msg_id, hz)

    def wait(self, what: str, done: Callable[[], bool], timeout_s: float) -> None:
        """Pump MAVLink until ``done()`` or ``timeout_s`` of wall time (process control)."""
        if not self.poll_until(done, timeout_s):
            raise CheckError(f"timeout: {what}; statustext: {self.pilot.statustext[-6:]}")

    def poll_until(self, done: Callable[[], bool], timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while True:
            self.pump()
            if done():
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.002)

    def now(self) -> float:
        return -1.0 if self.boot_ms is None else self.boot_ms / 1000.0

    def wait_sim(self, seconds: float, every: Callable[[], None] | None = None) -> tuple[int, int]:
        """Wait ``seconds`` of SITL time; returns the row range it covered."""
        start, first = self.now(), len(self.rows)
        last_call = [start]

        def tick() -> bool:
            if every is not None and self.now() - last_call[0] >= 0.2:
                last_call[0] = self.now()
                every()
            return self.now() - start >= seconds

        self.wait(f"{seconds} s of sim time", tick, seconds * 20 + 30)
        return first, len(self.rows)

    def velocity(self, vn: float, ve: float, vd: float) -> None:
        self.pilot.send(
            self._mav.set_position_target_local_ned_encode(
                0, self.pilot.fc_sysid, self.pilot.fc_compid, mavlink2.MAV_FRAME_LOCAL_NED,
                VELOCITY_TYPE_MASK, 0, 0, 0, vn, ve, vd, 0, 0, 0, 0, 0,
            )
        )  # fmt: skip


def _span(rows: list[dict[str, float]], key: str) -> tuple[float, float, float]:
    """Mean, minimum and maximum of one column."""
    values = [r[key] for r in rows if key in r and not math.isnan(r[key])]
    if not values:
        return (math.nan, math.nan, math.nan)
    return (statistics.fmean(values), min(values), max(values))


def _p2p(rows: list[dict[str, float]], keys: tuple[str, ...]) -> float:
    """The largest peak-to-peak value among some columns."""
    spans = [_span(rows, k) for k in keys]
    return max(high - low for _, low, high in spans)


def json_fields(sitl_log: str) -> list[str]:
    """The reply fields SITL says it parsed (its "JSON received:" list, last one)."""
    _, found, tail = sitl_log.rpartition("JSON received:")
    if not found:
        return []
    fields = []
    for line in tail.splitlines()[1:]:
        if not line.startswith("\t"):
            break
        fields.append(line.strip())
    return fields


def fly(pilot: PilotLink, *, home: str = DEFAULT_HOME, land: bool = True) -> dict[str, Any]:
    """Fly the scripted check on a started SITL and return the report.

    With ``land=False`` the flight ends in the air after the cruise (README
    finding XF-8: a landing in wind on the reference ground does not disarm).
    """
    f = _Flight(pilot, Home.parse(home))
    report: dict[str, Any] = {"completed": False, "stage": "boot"}
    try:
        for _ in range(60):  # SITL can drop a request that arrives while it boots
            f.streams()
            if f.poll_until(lambda: bool(f.rows), 1.0):
                break
        else:
            raise CheckError("timeout: first truth")
        f.wait("EKF uses GPS", lambda: any("is using GPS" in s for s in pilot.statustext), 240)
        f.wait_sim(1.0)
        report["stage"] = "arm"
        pilot.set_mode("GUIDED")
        f.wait("GUIDED", lambda: pilot.mode == "GUIDED", 20)
        for _ in range(15):  # a refused arm (EKF settling) is retried
            pilot.command(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
            if f.poll_until(lambda: pilot.armed is True, 3.0):
                break
        else:
            raise CheckError(f"never armed; statustext: {pilot.statustext[-6:]}")
        report["stage"] = "takeoff"
        t_takeoff = f.now()
        pilot.command(mavlink2.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, TAKEOFF_ALT_M)
        f.wait("climb", lambda: -f.rows[-1]["d"] > TAKEOFF_ALT_M - 0.5, 120)
        report["climb_s"] = f.now() - t_takeoff
        f.wait_sim(4.0)  # settle

        report["stage"] = "hover"
        a, b = f.wait_sim(HOVER_S)
        hover = f.rows[a:b]
        alt = _span([{"alt": -r["d"]} for r in hover], "alt")
        report["hover"] = {
            "alt_mean_m": alt[0], "alt_min_m": alt[1], "alt_max_m": alt[2],
            "drift_m": max(math.hypot(r["n"] - hover[0]["n"], r["e"] - hover[0]["e"])
                           for r in hover),
            "tilt_max_deg": math.degrees(max(math.hypot(r["roll"], r["pitch"]) for r in hover)),
            "roll_mean_deg": math.degrees(_span(hover, "roll")[0]),
            "pitch_mean_deg": math.degrees(_span(hover, "pitch")[0]),
            "pwm_mean_us": _span(hover, "pwm")[0],
            "ekf_err_max_m": _span(hover, "ekf_err")[2],
            # 20 Hz samples alias an 11 Hz swing, but their spread still shows its size
            "rate_p2p_max_dps": math.degrees(_p2p(hover, ("p", "q", "r"))),
            "pwm_p2p_max_us": _p2p(hover, ("pwm1", "pwm2", "pwm3", "pwm4")),
        }  # fmt: skip

        report["stage"] = "cruise"
        a, b = f.wait_sim(CRUISE_S, every=lambda: f.velocity(CRUISE_MPS, 0.0, 0.0))
        tail = f.rows[a + (b - a) // 2 : b]  # the second half: speed has settled
        report["cruise"] = {
            "vn_mean_mps": _span(tail, "vn")[0],
            "ve_abs_max_mps": max(abs(r["ve"]) for r in tail),
            "pitch_mean_deg": math.degrees(_span(tail, "pitch")[0]),
            "alt_min_m": -_span(tail, "d")[2],
            "alt_max_m": -_span(tail, "d")[1],
            "pwm_mean_us": _span(tail, "pwm")[0],
        }
        f.wait_sim(3.0, every=lambda: f.velocity(0.0, 0.0, 0.0))

        if land:
            report["stage"] = "land"
            t_land = f.now()
            pilot.set_mode("LAND")
            f.wait("disarm after landing", lambda: pilot.armed is False, 240)
            report["land"] = {"descent_s": f.now() - t_land, "final_alt_m": -f.rows[-1]["d"]}
        report["completed"] = True
        report["stage"] = "done"
    except CheckError as exc:
        report["error"] = str(exc)
    report["sim_time_s"] = f.now()
    report["truth_rows"] = len(f.rows)
    report["final_truth"] = dict(f.rows[-1]) if f.rows else {}
    return report


def problems(report: Mapping[str, Any]) -> list[str]:
    """Why a report is not a good flight; empty when it is ([X6]).

    ``completed`` only says that the script reached its end. The limits are those of
    ``tests/drone/test_x_fullsim_sitl.py`` that hold in calm air and in its wind,
    and ``HOVER_RATE_P2P_MAX_DPS`` and ``HOVER_PWM_P2P_MAX_US`` for an oscillation: a slow one
    shows in the body rate, a fast one in the motors (SIM-F46). A report from before these
    numbers existed can be read, but it is not a pass: they come out as ``nan``.
    """
    if not report["completed"]:
        return [f"not completed: {report.get('error', report['stage'])}"]
    hover, cruise = report["hover"], report["cruise"]
    rows = (
        ("hover alt_min_m", hover["alt_min_m"], 9.7, 10.3),
        ("hover alt_max_m", hover["alt_max_m"], 9.7, 10.3),
        ("hover drift_m", hover["drift_m"], 0.0, 1.5),
        ("hover ekf_err_max_m", hover["ekf_err_max_m"], 0.0, 0.5),
        ("hover rate_p2p_max_dps", hover.get("rate_p2p_max_dps", math.nan),
         0.0, HOVER_RATE_P2P_MAX_DPS),
        ("hover pwm_p2p_max_us", hover.get("pwm_p2p_max_us", math.nan), 0.0, HOVER_PWM_P2P_MAX_US),
        ("cruise vn_mean_mps", cruise["vn_mean_mps"], CRUISE_MPS - 0.5, CRUISE_MPS + 0.5),
        ("cruise alt_min_m", cruise["alt_min_m"], 9.5, 10.5),
        ("cruise alt_max_m", cruise["alt_max_m"], 9.5, 10.5),
    )  # fmt: skip
    return [f"{k} {v:.2f} not in [{lo}, {hi}]" for k, v, lo, hi in rows if not lo <= v <= hi]


def run_reference(
    paths: SitlPaths,
    model: VehicleModel,
    *,
    instance: int = 0,
    speedup: float = 5.0,
    wind: Wind | None = None,
    physics_hz: int = DEFAULT_PHYSICS_HZ,
    land: bool = True,
) -> dict[str, Any]:
    """The whole check on the reference plant: bridge thread, SITL, flight."""
    sim = Simulator(model, ReferencePlant(model), wind=wind, physics_hz=physics_hz)
    bridge = SimBridge(sim, instance=instance)
    stop = threading.Event()
    thread = threading.Thread(target=bridge.serve, args=(stop,), daemon=True)
    thread.start()
    sitl = sitl_for(paths, model, instance=instance, speedup=speedup, physics_hz=physics_hz)
    try:
        report = fly(sitl.start(timeout_s=60.0), land=land)
        report["sitl_log_tail"] = sitl.log_text()[-600:] if not report["completed"] else ""
        report["json_fields"] = json_fields(sitl.log_text())
    finally:
        sitl.stop()
        stop.set()
        thread.join(timeout=5)
        bridge.close()
    c = bridge.counters
    report.update(
        plant="reference",
        model=model.name,
        model_id=model.model_id(),
        fc_params=_fc_settings(sitl),
        physics_hz=physics_hz,
        bridge={
            "frames": c.frames, "duplicates": c.duplicates, "skipped": c.skipped,
            "restarts": c.restarts, "rate_mismatch": c.rate_mismatch,
        },
        battery={"voltage": sim.forces.voltage, "used_ah": sim.forces.used_ah},
        plant_final_pos_ned=[float(x) for x in sim.state.pos_ned],
    )  # fmt: skip
    return report


def run_external(
    paths: SitlPaths, model: VehicleModel, *, instance: int = 0, speedup: float = 1.0,
    physics_hz: int = DEFAULT_PHYSICS_HZ, land: bool = True,
) -> dict[str, Any]:  # fmt: skip
    """The same flight against a bridge that already runs in another process
    (the Isaac Sim plant). Start that bridge first, on the same instance."""
    sitl = sitl_for(paths, model, instance=instance, speedup=speedup, physics_hz=physics_hz)
    try:
        report = fly(sitl.start(timeout_s=120.0), land=land)
        report["sitl_log_tail"] = sitl.log_text()[-600:] if not report["completed"] else ""
        report["json_fields"] = json_fields(sitl.log_text())
    finally:
        sitl.stop()
    report.update(plant="external", model=model.name, model_id=model.model_id(),
                  fc_params=_fc_settings(sitl), physics_hz=physics_hz)  # fmt: skip
    return report
