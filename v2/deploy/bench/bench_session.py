"""Session steps for the motor bench dashboard: logging setup, check, restart of the FC,
static capture, notes.

Decision SIM-D7 and finding SIM-F18 (DRONE_CONTRACTS_D0.md section 11.7).

This is the one place in the repository that sends a parameter value to a real FC. The
list is closed: the six session parameters of :data:`SESSION_WRITE`, each to its session
value or back to the value it had before. Before the first one is set, every parameter
of the FC goes to a file and the six old values go to ``session-params.json``; "Set
back" writes those. Nothing here is sent without a click on the dashboard.

Its two sends are :func:`write_param` (``PARAM_SET``) and :func:`restart_fc`
(``MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN``, param1 = 1: restart the autopilot). The rest
reads: the check is the ``check`` command's (parameters, ESC telemetry, a log that
grows on the SD card), the static capture waits and writes down what the sensors said
at its start and end (the samples themselves are in the session's ``.tlog`` and in the
FC's own log).

Every step is a row in ``session-log.csv``.
"""

from __future__ import annotations

import json
import re
import threading
import time
from collections.abc import Callable
from pathlib import Path

import motor_bench as mb

MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246
MAV_PARAM_TYPE_REAL32 = 9
# The session values of the runbook's section 4. SERVO_BLH_TRATE 10 is the FC's default.
SESSION_WRITE: dict[str, int] = {**mb.SESSION_PARAMS, "SERVO_BLH_TRATE": 10}
LOGGING_ONLY = ("LOG_DISARMED", "LOG_BITMASK")
NEEDS_RESTART = ("SERIAL5_PROTOCOL", "SERVO_BLH_AUTO", "SERVO_BLH_POLES", "SERVO_BLH_TRATE")
PLACES = ("front right", "rear right", "rear left", "front left")
TURNS = ("clockwise", "counter-clockwise")  # seen from above
STATIC_RANGE_MIN = (1.0, 120.0)
NOTE_MAX = 300
SESSION_LOG_HEADER = ["t", "action", "result", "detail"]
GPS_FIX = {0: "no GPS", 1: "no fix", 2: "2D fix", 3: "3D fix", 4: "DGPS", 5: "RTK float",
           6: "RTK fixed"}


class ArmedError(mb.BenchError):
    """The FC is armed, or has not said that it is not: nothing is written and no
    restart is asked for."""

    def reason(self) -> str:
        """The first part of the message: why nothing was sent."""
        return str(self).split(":", 1)[0]

    def became(self) -> str:
        """The same for a step that had begun: "the FC became armed", or the reason."""
        return "the FC became armed" if self.reason() == "the FC is armed" else self.reason()


def armed_reason(link: object) -> str | None:
    """Why nothing may be sent now: the FC is armed, or no heartbeat has said that it is
    not (the link's ``armed`` is None). None when it is known to be disarmed."""
    armed = getattr(link, "armed", False)
    if armed is None:
        return "the FC has not said whether it is armed"
    return "the FC is armed" if armed else None


def write_param(link: object, name: str, value: float,
                sleep: Callable[[float], None] = time.sleep, wait_s: float = 2.0) -> float | None:
    """Send one session parameter's value. Returns what the FC answers with, or ``None``."""
    if name not in SESSION_WRITE:
        raise mb.BenchError(f"{name}: not one of this tool's session parameters")
    # Asked here, right before the send: a step may have begun long before, with a read
    # of every parameter in between (finding SIM-F28).
    reason = armed_reason(link)
    if reason:
        raise ArmedError(f"{reason}: {name} is not set")
    conn = link.raw()  # type: ignore[attr-defined]
    link.forget_params((name,))  # type: ignore[attr-defined]
    kind = link.param_types.get(name, MAV_PARAM_TYPE_REAL32)  # type: ignore[attr-defined]
    conn.mav.param_set_send(conn.target_system, conn.target_component, name.encode(),
                            float(value), kind)
    waited = 0.0
    while waited < wait_s:
        if name in link.params:  # type: ignore[attr-defined]
            return float(link.params[name])  # type: ignore[attr-defined]
        sleep(0.05)
        waited += 0.05
    return None


BOOT_WAIT_S = 5.0  # how long the FC's own clock is waited for after the link is back


def restart_fc(link: object) -> int | None:
    """Ask the FC to restart. Returns its answer; the FC may restart before it answers."""
    reason = armed_reason(link)
    if reason:
        raise ArmedError(f"{reason}: a restart is not done")
    conn = link.raw()  # type: ignore[attr-defined]
    link.forget_ack(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN)  # type: ignore[attr-defined]
    conn.mav.command_long_send(conn.target_system, conn.target_component,
                               MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    return link.wait_command_ack(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 3.0)  # type: ignore[attr-defined]


def next_numbered(folder: Path, stem: str, suffix: str) -> Path:
    """``<stem>-NN<suffix>`` with the number one above the highest there."""
    numbers = [int(m.group(1)) for f in folder.glob(f"{stem}-*{suffix}")
               if (m := re.fullmatch(rf"{re.escape(stem)}-(\d+){re.escape(suffix)}", f.name))]
    return folder / f"{stem}-{max(numbers, default=0) + 1:02d}{suffix}"


def sensor_text(s: dict[str, object]) -> str:
    fix = s.get("gps_fix")
    gps = "GPS no data" if fix is None else \
        f"GPS {GPS_FIX.get(int(fix), fix)}, {s.get('gps_sats')} satellites"  # type: ignore[call-overload]
    baro = "barometer no data" if s.get("baro_hpa") is None else \
        f"barometer {s['baro_hpa']} hPa at {s['baro_c']} C"
    imu = "" if s.get("imu_c") is None else f"; IMU {s['imu_c']} C"
    return f"{gps}; {baro}{imu}"


class Session:
    """The session's steps and what they found. The dashboard's controller runs them."""

    def __init__(self, link: object, out: Path,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self._link = link
        self._out = out
        self._clock = clock
        self._sleep = sleep
        self._lock = threading.Lock()
        self._state_path = out / "session-params.json"
        self._saved: dict[str, object] | None = None
        if self._state_path.exists():
            self._saved = json.loads(self._state_path.read_text(encoding="utf-8"))
        self._params: list[dict[str, object]] = []
        self._check: dict[str, str] | None = None
        self._restart_needed = False
        self._static: tuple[float, float] | None = None  # the end on the clock, total seconds
        self._order: dict[str, dict[str, str]] = {}
        self._dump = ""

    # ---- for the page
    def status(self) -> dict[str, object]:
        with self._lock:
            static = None
            if self._static is not None:
                static = {"left_s": max(0, round(self._static[0] - self._clock())),
                          "total_s": round(self._static[1])}
            return {
                "params": list(self._params),
                "saved": bool(self._saved and not self._saved.get("restored")),
                "restart_needed": self._restart_needed,
                "check": dict(self._check) if self._check else None,
                "static": static,
                "sensors": self._link.sensors(),  # type: ignore[attr-defined]
                "order": {k: dict(v) for k, v in self._order.items()},
                "dump": self._dump,
            }

    # ---- helpers
    def log(self, action: str, result: str, detail: str = "") -> None:
        try:
            t = f"{self._link.snapshot().t:.2f}"  # type: ignore[attr-defined]
        except mb.BenchError:
            t = ""
        mb._append(self._out / "session-log.csv", SESSION_LOG_HEADER,
                   [[t, action, result, detail]])

    def _not_armed(self, what: str) -> None:
        reason = armed_reason(self._link)
        if reason:
            raise mb.BenchError(f"{reason}: {what} is not done")

    def _show(self, found: dict[str, float]) -> None:
        with self._lock:
            self._params = [
                {"name": name, "want": want, "got": found.get(name),
                 "ok": found.get(name) == float(want)}
                for name, want in SESSION_WRITE.items()
            ]

    def _store(self, saved: dict[str, object]) -> None:
        self._state_path.write_text(json.dumps(saved, indent=2, sort_keys=True) + "\n",
                                    encoding="utf-8")
        with self._lock:
            self._saved = saved

    def _dump_all(self, stem: str) -> str:
        """Every parameter of the FC into a file a ground station can load."""
        found, total = self._link.read_all_params()  # type: ignore[attr-defined]
        if not found:
            raise mb.BenchError("the FC sent no parameter: nothing was saved")
        path = next_numbered(self._out, stem, ".param")
        lines = [f"# {len(found)} of {total} parameters, read by the motor bench dashboard"]
        lines += [f"{name},{found[name]:.9g}" for name in sorted(found)]
        with path.open("x", encoding="utf-8") as fh:
            fh.write("\n".join(lines) + "\n")
        whole = "all" if total and len(found) >= total else f"ONLY {len(found)} of {total}"
        self.log("save parameters", whole, path.name)
        with self._lock:
            self._dump = path.name
        if whole != "all":
            raise mb.BenchError(f"{path.name} holds {whole} parameters: read it again"
                                " before anything is set")
        return path.name

    def _write(self, name: str, value: float, was: float | None) -> str:
        """Set one parameter. Returns ``"set"``, or what went wrong, as the row holds it."""
        try:
            got = write_param(self._link, name, value, self._sleep)
        except ArmedError as exc:
            self.log(f"set {name}", "not set", exc.reason())
            raise
        result = "set" if got == value else "no answer" if got is None \
            else f"the FC answered {got:g}"
        self.log(f"set {name}", result, f"{'?' if was is None else f'{was:g}'} -> {value:g}")
        return result

    # ---- the steps
    def setup(self, esc: bool) -> str:
        """Save every parameter, then set the session's (two for logging, or all six)."""
        self._not_armed("logging setup")
        link = self._link
        saved = self._saved
        if saved is None or saved.get("restored"):
            # The first setup in this folder: these are the values to go back to. A later
            # setup must not take them again, or "Set back" would keep the session's.
            dump = self._dump_all("fc-params-before")
            before = link.read_params(tuple(SESSION_WRITE))  # type: ignore[attr-defined]
            saved = {"before": before, "dump": dump, "restored": False}
            self._store(saved)
        before = saved["before"]  # type: ignore[assignment]
        found = link.read_params(tuple(SESSION_WRITE))  # type: ignore[attr-defined]
        changed, problems = [], []
        for name in (tuple(SESSION_WRITE) if esc else LOGGING_ONLY):
            want = float(SESSION_WRITE[name])
            if name not in before or name not in found:  # type: ignore[operator]
                self.log(f"set {name}", "not set", "the FC gave no value for it; left alone")
                problems.append(f"no value from the FC for {name}")
            elif found[name] != want:
                try:
                    result = self._write(name, want, found[name])
                except ArmedError as exc:
                    problems.append(f"{exc.became()}: nothing more was set")
                    break
                if result == "set":
                    changed.append(name)
                else:
                    problems.append(f"{name} not set ({result})")
        self._show(link.read_params(tuple(SESSION_WRITE)))  # type: ignore[attr-defined]
        if any(name in NEEDS_RESTART for name in changed):
            with self._lock:
                self._restart_needed = True
        restart = "; restart the FC" if self._restart_needed else ""
        if problems:
            # A setup that left a parameter as it was is not a setup that worked: the page
            # must not show it as done (finding SIM-F22).
            raise mb.BenchError(f"logging setup failed: {'; '.join(problems)}."
                                f" {len(changed)} set{restart}")
        return f"logging setup: {len(changed)} set{restart}"

    def restore(self) -> str:
        """Set the session parameters back to what they were before the first setup."""
        self._not_armed("setting back")
        saved = self._saved
        if saved is None or saved.get("restored"):
            raise mb.BenchError("nothing to set back: no parameter was set from this folder")
        link = self._link
        found = link.read_params(tuple(SESSION_WRITE))  # type: ignore[attr-defined]
        changed, failed = [], []
        for name, was in saved["before"].items():  # type: ignore[union-attr]
            if name not in SESSION_WRITE or found.get(name) == was:
                continue
            try:
                ok = self._write(name, float(was), found.get(name)) == "set"
            except ArmedError as exc:
                failed.append(f"{name} and what follows it ({exc.became()})")
                break
            (changed if ok else failed).append(name)
        self._show(link.read_params(tuple(SESSION_WRITE)))  # type: ignore[attr-defined]
        if failed:
            raise mb.BenchError(f"not set back: {', '.join(failed)}. Try again")
        self._store({**saved, "restored": True})
        if any(name in NEEDS_RESTART for name in changed):
            with self._lock:
                self._restart_needed = True
        return f"set back: {len(changed)} parameters" + (
            "; restart the FC" if self._restart_needed else "")

    def run_check(self) -> str:
        """The ``check`` command's three answers, for the page."""
        link = self._link
        names = tuple(dict.fromkeys((*SESSION_WRITE, *mb.INFO_PARAMS)))
        found = link.read_params(names)  # type: ignore[attr-defined]
        self._show(found)
        # All six that setup manages, SERVO_BLH_TRATE too (finding SIM-F22).
        params_ok = all(found.get(n) == float(v) for n, v in SESSION_WRITE.items())
        esc_ok = bool(link.snapshot().rpm)  # type: ignore[attr-defined]
        first = link.read_logs()  # type: ignore[attr-defined]
        self._sleep(mb.LOG_WAIT_S)
        verdict, line = mb.log_verdict(first, link.read_logs())  # type: ignore[attr-defined]
        check = {"params": "yes" if params_ok else "no", "esc": "yes" if esc_ok else "no",
                 "log": verdict, "log_text": line}
        with self._lock:
            self._check = check
        note = (f"check: parameters {check['params']}, ESC telemetry {check['esc']},"
                f" the FC writes a log {verdict}")
        self.log("check", note.removeprefix("check: "), line)
        return note

    def restart(self) -> tuple[str, bool]:
        """Restart the FC and open the link again. Returns the note and whether the
        restart is known: the FC accepted the request, or its own clock started again
        (then whatever calibration it had open is gone). A port that went away proves
        nothing: a cable does that too, and a FC on its battery runs on. Without one of
        the two, "restart needed" stays and every lock stays (findings SIM-F27, SIM-F28)."""
        before = self._boot_ms(1.0)
        self._not_armed("a restart")
        try:
            answer = mb.ack_verdict(restart_fc(self._link))
        except ArmedError:
            raise
        except (mb.BenchError, OSError):
            # The link failed at the request or in the wait for its answer.
            answer = "no answer; the link dropped"
        if answer.startswith("refused"):
            self.log("restart FC", answer)
            return f"restart of the FC: {answer}", False
        try:
            took = self._link.reconnect()  # type: ignore[attr-defined]
        except mb.BenchError as exc:
            self.log("restart FC", answer, f"the link did not come back: {exc}")
            raise
        after = self._boot_ms(BOOT_WAIT_S)
        new_start = before is not None and after is not None and after < before
        if answer != "accepted" and not new_start:
            clock = "the FC's clock was not read"
            if before is not None and after is not None:
                clock = f"the FC's clock went on ({before / 1000:.0f} s, then {after / 1000:.0f} s)"
            self.log("restart FC", "not verified",
                     f"{answer}; {clock}; the link was opened again after {took:.0f} s")
            return (f"restart of the FC not verified: {answer}, and {clock}. The link was"
                    f" opened again after {took:.0f} s. Restart it again, or take its power"
                    " away and reconnect"), False
        if answer != "accepted":
            answer += "; its clock started again"
        with self._lock:
            self._restart_needed = False
            self._check = None
        self.log("restart FC", answer, f"the link came back after {took:.0f} s")
        return f"FC restarted ({answer}); the link came back after {took:.0f} s", True

    def _boot_ms(self, wait_s: float) -> int | None:
        """The FC's time since its start, or ``None`` if it gives none in ``wait_s``."""
        read = getattr(self._link, "boot_ms", None)
        if read is None:
            return None
        start = self._clock()
        while True:
            try:
                value = read()
            except mb.BenchError:
                value = None
            if value is not None or self._clock() - start >= wait_s:
                return value
            self._sleep(0.1)

    def reconnect(self) -> str:
        took = self._link.reconnect()  # type: ignore[attr-defined]
        self.log("reconnect", "done", f"{took:.0f} s")
        return f"the link is back after {took:.0f} s"

    def save_params(self) -> str:
        return f"every parameter saved to {self._dump_all('fc-params')}"

    def static(self, minutes: float, abort: threading.Event) -> str:
        """Wait while the vehicle stands still; write down the sensors at start and end."""
        if not (STATIC_RANGE_MIN[0] <= minutes <= STATIC_RANGE_MIN[1]):
            raise mb.BenchError(f"static capture of {minutes:g} min: use"
                                f" {STATIC_RANGE_MIN[0]:g} to {STATIC_RANGE_MIN[1]:g}")
        total = minutes * 60.0
        start = self._clock()
        self.log("static capture start", f"{minutes:g} min",
                 sensor_text(self._link.sensors()))  # type: ignore[attr-defined]
        with self._lock:
            self._static = (start + total, total)
        try:
            while self._clock() - start < total and not abort.is_set():
                self._sleep(0.5)
        finally:
            with self._lock:
                self._static = None
        ran = (self._clock() - start) / 60.0
        result = f"stopped after {ran:.1f} min" if abort.is_set() else f"{minutes:g} min done"
        self.log("static capture end", result,
                 sensor_text(self._link.sensors()))  # type: ignore[attr-defined]
        return f"static capture: {result}"

    def note(self, text: str) -> str:
        text = " ".join(text.split())[:NOTE_MAX]
        if not text:
            raise mb.BenchError("the note is empty")
        self.log("note", "", text)
        return "note written"

    def motor_order(self, motor: str, place: str, turns: str) -> str:
        if motor not in mb.MOTORS or place not in PLACES or turns not in TURNS:
            raise mb.BenchError("motor order: a motor A to D, a place and a direction")
        with self._lock:
            self._order[motor] = {"place": place, "turns": turns}
        self.log(f"motor {motor}", "seen", f"{place}; {turns} from above")
        return f"motor {motor}: {place}, {turns}"
