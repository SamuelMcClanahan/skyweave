"""Control for the motor bench dashboard: motor runs, cycles and FC calibrations.

Decision SIM-D6 and findings SIM-F15, SIM-F16 (DRONE_CONTRACTS_D0.md section 11.7).

``motor_bench.py spin`` makes one :class:`Controller` and gives it to the dashboard
server. The page's buttons reach it as JSON over ``POST /control``; the server lets a
request in only with this session's token (``bench_dashboard.py``).

What it can ask the FC for:

- a motor test: one motor, percent, at most 5 s (``motor_bench.one_run``, the same
  function as the keyboard prompt, so the same rows and the same checks);
- a cycle: motor tests on one motor at rising percent with a rest between them. One
  click starts it. It stops at the Stop button, at a step that the FC did not accept, and
  when the page has not asked for the state for ``DEADMAN_S`` (the window is gone, so
  nobody could press Stop);
- a calibration that the FC does itself: gyro, barometer, level, the accelerometer in six
  positions, the compass. The FC stores its own result. This module sends no parameter
  value. After a calibration it reads the result's parameters back for the record.

Each calibration request and its answer is a row in ``calibration-log.csv``.

The session's own steps (logging setup and its way back, the check, a restart of the
FC, the static capture, notes) are in ``bench_session.py`` (decision SIM-D7). This
module starts them as jobs and sends nothing for them itself.
"""

from __future__ import annotations

import hmac
import secrets
import threading
import time
from collections.abc import Callable
from pathlib import Path

import bench_session
import motor_bench as mb

DEADMAN_S = 3.0  # a cycle stops when the page has not asked for the state for this long
MAX_CYCLE_STEPS = 20
REST_RANGE_S = (0.5, 30.0)
CAL_LOG_HEADER = ["t", "action", "fc_answer", "detail"]
# The FC answers gyro, level and the accelerometer's start after its own gyro
# calibration, which it allows 30 s for (EXPECT_DELAY_MS(30000), GCS_Common.cpp).
ACK_WAIT_S = {"gyro": 35.0, "accel": 35.0, "level": 35.0, "baro": 10.0}
ACK_WAIT_DEFAULT_S = 5.0
# At the console's end: how long a job gets to end. A motor job may be in its wait for
# the FC's answer; it then asks for 0 % itself at its first look.
CLOSE_WAIT_MOTOR_S = mb.ACK_WAIT_S + 3.0
# Any other job: its waits for the FC are ended (FcLink.end_waits), so it ends at its
# next look. The longest thing that cannot be ended is one try to open the port with
# its 3 s for a heartbeat, and the 5 s between the two reads of the log list.
CLOSE_WAIT_S = 10.0
# A start that the FC did not answer may have reached it. The lock stays as for a start
# that it accepted (finding SIM-F27).
UNSURE = "no answer: locked until the FC reports the end or is restarted"
# Read back after the calibration, for the record. Names from memory, not from a FC of
# this version: a name that the FC does not have is left out of the row.
READ_BACK = {
    "gyro": ("INS_GYROFFS_X", "INS_GYROFFS_Y", "INS_GYROFFS_Z"),
    "accel": ("INS_ACCOFFS_X", "INS_ACCOFFS_Y", "INS_ACCOFFS_Z",
              "INS_ACCSCAL_X", "INS_ACCSCAL_Y", "INS_ACCSCAL_Z"),
    "level": ("AHRS_TRIM_X", "AHRS_TRIM_Y"),
}
CALIBRATION_ACTIONS = (*mb.CALIBRATIONS, "accel_position")
# While a calibration with steps runs, only its own next steps are taken.
STEPS_OF = {"accelerometer": ("accel_position",),
            "compass": ("compass_accept", "compass_cancel")}


def cycle_steps(start: float, stop: float, step: float) -> list[float]:
    """The percents of a cycle, rising from ``start`` to ``stop``."""
    if not (0.0 < start <= stop <= 100.0):
        raise mb.BenchError(f"cycle from {start:g} to {stop:g} %: use 0 < from <= to <= 100")
    if step <= 0.0:
        raise mb.BenchError(f"cycle step {step:g} %: use more than 0")
    steps = []
    value = start
    while value <= stop + 1e-9:
        steps.append(round(value, 3))
        value += step
    if len(steps) > MAX_CYCLE_STEPS:
        raise mb.BenchError(f"{len(steps)} steps: a cycle has at most {MAX_CYCLE_STEPS}")
    return steps


def _number(payload: dict[str, object], key: str, default: float | None = None) -> float:
    value = payload.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise mb.BenchError(f"{key}: a number is needed")
    return float(value)


class Controller:
    """What the dashboard may ask for, and the state of what is running."""

    def __init__(self, link: object, out: Path, default_s: float = 4.0,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep, watch: bool = True,
                 arbiter: mb.Arbiter | None = None) -> None:
        self.token = secrets.token_urlsafe(18)
        # Shared with the keyboard prompt: one motor run at a time, none with a
        # calibration open, no calibration in a motor run (SIM-F17).
        self.arbiter = arbiter if arbiter is not None else mb.Arbiter()
        self._link = link
        self._out = out
        self._default_s = default_s
        self._clock = clock
        self._sleep = sleep
        self._lock = threading.Lock()
        self._abort = threading.Event()
        self._closed = threading.Event()
        self._job: threading.Thread | None = None
        self._job_text = ""
        self._job_motor: str | None = None
        self._cycle: tuple[int, int] | None = None
        self._last = ""
        self._seen = clock()
        self._results: dict[str, str] = {}
        # The FC may be in an accelerometer calibration: true from its accepted start to
        # the FC's own report of the end. "Abandon" does not clear it (the FC was not
        # told); it only ends this tool's waiting for positions.
        self._accel_active = False
        self._accel_abandoned = False
        self._compass = "idle"  # idle, running, report: open until saved or cancelled
        self.session = bench_session.Session(link, out, clock, sleep)
        if watch:  # a test calls watch_once itself
            threading.Thread(target=self._watch_loop, daemon=True).start()

    # ---- the server's side
    def authorized(self, token: str | None) -> bool:
        return token is not None and hmac.compare_digest(token.encode(), self.token.encode())

    def touch(self) -> None:
        """The page asked for the state with the token: somebody can press Stop."""
        self._seen = self._clock()

    def busy(self) -> bool:
        job = self._job
        return job is not None and job.is_alive()

    def status(self) -> dict[str, object]:
        cal = self._link.cal_state()  # type: ignore[attr-defined]
        step = cal["accel_step"]
        with self._lock:
            return {
                "enabled": True,
                "busy": self.busy(),
                "job": self._job_text if self.busy() else "",
                "cycle": list(self._cycle) if self._cycle and self.busy() else None,
                "last": self._last,
                "results": dict(self._results),
                "accel": {
                    "active": self._accel_active,
                    "abandoned": self._accel_abandoned,
                    "step": step if self._accel_active and not self._accel_abandoned
                    and step in mb.ACCEL_POSITIONS else None,
                    "text": cal["accel_text"] if self._accel_active
                    and not self._accel_abandoned else None,
                },
                "compass": {
                    "phase": self._compass,
                    "compasses": cal["compasses"] if self._compass != "idle" else [],
                },
                "session": self.session.status(),
            }

    def handle(self, payload: object) -> tuple[bool, str]:
        """One request of the page. Returns whether it was taken, and a line for the page."""
        try:
            if not isinstance(payload, dict):
                raise mb.BenchError("the request is not an object")
            action = payload.get("action")
            if action == "stop":
                return True, self.stop()
            if action == "run":
                motor = str(payload.get("motor", "")).upper()
                percent = _number(payload, "percent")
                seconds = _number(payload, "seconds", self._default_s)
                mb.motor_test_fields(motor, percent, seconds)
                self._start(f"motor {motor} at {percent:g} %", motor,
                            lambda: self._run_job(motor, [percent], seconds, 0.0, False))
                return True, f"motor {motor} at {percent:g} % for {seconds:g} s"
            if action == "cycle":
                motor = str(payload.get("motor", "")).upper()
                seconds = _number(payload, "seconds", self._default_s)
                rest = _number(payload, "rest", 2.0)
                steps = cycle_steps(_number(payload, "start"), _number(payload, "stop"),
                                    _number(payload, "step"))
                for percent in steps:
                    mb.motor_test_fields(motor, percent, seconds)
                if not (REST_RANGE_S[0] <= rest <= REST_RANGE_S[1]):
                    raise mb.BenchError(f"rest {rest:g} s: use {REST_RANGE_S[0]:g} to"
                                        f" {REST_RANGE_S[1]:g}")
                self._start(f"cycle on motor {motor}", motor,
                            lambda: self._run_job(motor, steps, seconds, rest, True))
                return True, f"cycle on motor {motor}: {len(steps)} steps"
            if action == "calibrate":
                name = str(payload.get("name", ""))
                if name == "accel_abandon":
                    return True, self._abandon_accel()
                if name not in CALIBRATION_ACTIONS:
                    raise mb.BenchError(f"calibration {name!r}: not one of this tool's")
                running = self._open_calibration()
                if running and (name not in STEPS_OF[running] or self._accel_abandoned):
                    raise mb.BenchError(f"the {running} calibration is open: no other"
                                        " calibration until it has ended")
                step = int(_number(payload, "step")) if name == "accel_position" else None
                mb.calibration_fields(name, step)
                self._start(f"calibration: {name.replace('_', ' ')}", None,
                            lambda: self._cal_job(name, step))
                return True, f"calibration: {name.replace('_', ' ')}"
            if action == "session":
                return True, self._session(payload)
            raise mb.BenchError(f"action {action!r}: not one of this tool's")
        except mb.BenchError as exc:
            return False, str(exc)

    def _session(self, payload: dict[str, object]) -> str:
        """A step of ``bench_session.py``: a note at once, the others as a job."""
        s = self.session
        name = str(payload.get("name", ""))
        if name == "note":
            return s.note(str(payload.get("text", "")))
        if name == "motor_order":
            return s.motor_order(str(payload.get("motor", "")).upper(),
                                 str(payload.get("place", "")), str(payload.get("turns", "")))
        minutes = _number(payload, "minutes", 30.0) if name == "static" else 0.0
        esc = payload.get("esc", True) is not False
        jobs: dict[str, tuple[str, Callable[[], str]]] = {
            "setup": ("logging setup", lambda: s.setup(esc)),
            "restore": ("setting the parameters back", s.restore),
            "check": ("check", s.run_check),
            "restart": ("restart of the FC", self._restart),
            "reconnect": ("reconnect", s.reconnect),
            "save_params": ("saving every parameter", s.save_params),
            "static": (f"static capture, {minutes:g} min", lambda: s.static(minutes, self._abort)),
        }
        if name not in jobs:
            raise mb.BenchError(f"session step {name!r}: not one of this tool's")
        running = self._open_calibration()
        if running and name not in ("check", "restart", "reconnect"):
            raise mb.BenchError(f"the {running} calibration is open: finish it first")
        text, job = jobs[name]
        self._start(text, None, lambda: self._session_job(job))
        return text

    def _session_job(self, job: Callable[[], str]) -> None:
        try:
            note = job()
        except mb.BenchError as exc:
            note = str(exc)
        finally:
            self.arbiter.set_calibration(self._open_calibration())
        with self._lock:
            self._last = note

    def _restart(self) -> str:
        note, restarted = self.session.restart()
        if restarted:  # a restarted FC has no calibration open
            self._accel_active = self._accel_abandoned = False
            self._compass = "idle"
        return note

    def stop(self) -> str:
        """Stop what the dashboard started: no further step, and 0 % for the motor."""
        self._abort.set()
        with self._lock:
            motor = self._job_motor
        if motor is None or not self.busy():
            return "nothing is running"
        self._link.stop_motor(motor)  # type: ignore[attr-defined]
        return f"asked for 0 % on motor {motor}"

    def _abandon_accel(self) -> str:
        """Forget an accelerometer calibration that will not end. MAVLink has no request
        that cancels it on the FC; the FC drops it at its own failure or at a restart."""
        if not self._accel_active or self._accel_abandoned:
            return "no accelerometer calibration is waiting"
        self._accel_abandoned = True
        self._log("accel abandoned", "", "this tool stopped waiting; the FC was not told,"
                  " so motors and calibrations stay locked until the FC reports the end"
                  " or is restarted")
        with self._lock:
            self._results["accel"] = "abandoned; locked until the FC ends it or restarts"
        return "accelerometer calibration abandoned; the lock stays until the FC ends it"

    def _open_calibration(self) -> str | None:
        return ("accelerometer" if self._accel_active
                else "compass" if self._compass != "idle" else None)

    def close(self) -> str:
        """The console ends. No further step; 0 % for a motor that a job turns; and the
        job's end is waited for, so that nothing of it is on the link when the link
        closes (finding SIM-F27). Returns a line for the console, or an empty one."""
        self._closed.set()
        self._abort.set()
        job = self._job
        with self._lock:
            motor = self._job_motor
        if job is None or not job.is_alive():
            return ""
        note = "the dashboard's job was ended"
        if motor is not None:
            try:
                self._link.stop_motor(motor)  # type: ignore[attr-defined]
                note = f"asked for 0 % on motor {motor}"
            except mb.BenchError as exc:
                note = f"0 % for motor {motor} was not sent: {exc}"
        else:
            # A calibration's wait for its answer is 35 s, a parameter list or the port
            # after a restart 40 s: end those waits, then wait for the job (SIM-F37).
            end_waits = getattr(self._link, "end_waits", None)
            if end_waits is not None:
                end_waits()
        job.join(CLOSE_WAIT_MOTOR_S if motor is not None else CLOSE_WAIT_S)
        if job.is_alive():
            # busy() stays true: the caller must not close the link (mb.end_console).
            note += "; its job did not end in time" + (
                ", the FC's own time limit ends the run" if motor is not None else "")
        return note

    # ---- jobs
    def _start(self, text: str, motor: str | None, job: Callable[[], None]) -> None:
        with self._lock:
            if self.busy():
                raise mb.BenchError(f"busy: {self._job_text}")
            if motor is not None:
                # Asked here for a plain answer on the page; one_run asks it again.
                self.arbiter.begin_motor()
                self.arbiter.end_motor()
            else:
                self.arbiter.begin_calibration(text)
            self._abort.clear()
            self._job_text, self._job_motor, self._cycle = text, motor, None
            self._job = threading.Thread(target=job, daemon=True)
            self._job.start()

    def _why_stop(self) -> str | None:
        if self._abort.is_set():
            return "stopped from the dashboard"
        if self._clock() - self._seen > DEADMAN_S:
            return f"the dashboard page was silent for {DEADMAN_S:g} s"
        return None

    def _run_job(self, motor: str, steps: list[float], seconds: float, rest: float,
                 cycle: bool) -> None:
        # ``cycle`` is what the page asked for, not the count of steps: a cycle of one
        # step stops at a silent page as every cycle does (finding SIM-F28).
        note = ""
        try:
            for i, percent in enumerate(steps):
                # Asked again right before each step. Stop, or a silent page, between the
                # rest's last look and this step must not start a motor (finding SIM-F22).
                why = (self._why_stop() if cycle
                       else "stopped from the dashboard" if self._abort.is_set() else None)
                if why is not None:
                    if i == 0:
                        what = (f"cycle on motor {motor}" if cycle
                                else f"motor {motor} at {percent:g} %")
                        note = f"{what}: not started ({why})"
                    else:
                        note += f". Cycle ended before step {i + 1} of {len(steps)} ({why})"
                    break
                with self._lock:
                    self._job_text = f"motor {motor} at {percent:g} %"
                    self._cycle = (i + 1, len(steps)) if cycle else None
                status = mb.one_run(
                    self._link, self._out, motor, percent, seconds,  # type: ignore[arg-type]
                    sleep=self._sleep, arbiter=self.arbiter,
                    stop=(lambda: self._why_stop() is not None) if cycle else self._abort.is_set,
                )
                note = f"motor {motor} at {percent:g} %: {status}"
                if status != "accepted":
                    if cycle:
                        note += f". Cycle ended at step {i + 1} of {len(steps)}"
                        why = self._why_stop()
                        note += f" ({why})" if why else ""
                    break
                if i + 1 < len(steps):
                    end = self._clock() + rest
                    why = None
                    while self._clock() < end and why is None:
                        self._sleep(0.05)
                        why = self._why_stop()
                    if why is not None:
                        note += f". Cycle ended after step {i + 1} of {len(steps)} ({why})"
                        break
            else:
                if cycle:
                    note = f"cycle on motor {motor}: {len(steps)} steps done"
        except mb.BenchError as exc:
            note = str(exc)
        with self._lock:
            self._last = note

    def _cal_job(self, name: str, step: int | None) -> None:
        link = self._link
        label = name if step is None else f"{name} {step}"
        key = "compass" if name.startswith("compass") else "accel" if name.startswith("accel") \
            else name
        sent = False
        try:
            command = link.send_calibration(name, step)  # type: ignore[attr-defined]
            sent = True
            answer = mb.ack_verdict(link.wait_command_ack(  # type: ignore[attr-defined]
                command, ACK_WAIT_S.get(name, ACK_WAIT_DEFAULT_S)))
            detail = ""
            result = answer
            if answer == "no answer":
                result = self._unsure_start(name) or answer
                detail = "the lock stays" if result != answer else ""
            if answer == "accepted":
                if name == "accel":
                    self._accel_active, self._accel_abandoned, result = True, False, "started"
                elif name == "accel_position":
                    result = f"position {step} of 6 taken"
                elif name == "compass_start":
                    self._compass, result = "running", "running"
                elif name == "compass_accept":
                    self._compass, result = "idle", "saved"
                elif name == "compass_cancel":
                    self._compass, result = "idle", "cancelled"
                elif name in READ_BACK:
                    detail = self._read_back_text(name)
            self._log(label, answer, detail)
            said = result if answer == "no answer" else answer
            note = f"calibration {label.replace('_', ' ')}: {said}"
        except mb.BenchError as exc:
            result = note = str(exc)
            if sent and self._unsure_start(name):  # the link failed after the send
                result = note = f"{exc}; {UNSURE}"
        finally:
            self.arbiter.set_calibration(self._open_calibration())
        with self._lock:
            self._results[key] = result
            self._last = note

    def _unsure_start(self, name: str) -> str | None:
        """A start was sent and the FC did not answer: it may be calibrating. Hold the
        lock as for an accepted start. Returns the result's text, or ``None`` for a
        request that opens nothing."""
        if name == "accel":
            self._accel_active, self._accel_abandoned = True, False
            return UNSURE
        if name == "compass_start":
            self._compass = "running"
            return "no answer: locked until it is cancelled or the FC is restarted"
        return None

    def _read_back_text(self, name: str) -> str:
        """The read-back for the row. It is extra: a read that fails must not lose the
        row of a request that the FC answered (finding SIM-F28)."""
        try:
            return self._read_back(name)
        except mb.BenchError as exc:
            return f"read-back failed: {exc}"

    def _sync_lock(self) -> None:
        """The arbiter's calibration mark follows what is open, but never while a job
        runs: a job holds its own mark until its end, and sets it then (SIM-F28)."""
        with self._lock:
            if not self.busy():
                self.arbiter.set_calibration(self._open_calibration())

    def _read_back(self, name: str) -> str:
        found = self._link.read_params(READ_BACK[name])  # type: ignore[attr-defined]
        return "; ".join(f"{k} {found[k]:.6g}" for k in READ_BACK[name] if k in found)

    def _log(self, action: str, answer: str, detail: str) -> None:
        try:
            t = f"{self._link.snapshot().t:.2f}"  # type: ignore[attr-defined]
        except mb.BenchError:
            t = ""
        mb._append(self._out / "calibration-log.csv", CAL_LOG_HEADER,
                   [[t, action, answer, detail]])

    # ---- results that the FC reports later
    def watch_once(self) -> None:
        self._sync_lock()
        if not self._accel_active and self._compass == "idle":
            return
        cal = self._link.cal_state()  # type: ignore[attr-defined]
        if self._accel_active and cal["accel_step"] in (mb.ACCEL_SUCCESS, mb.ACCEL_FAILED):
            ok = cal["accel_step"] == mb.ACCEL_SUCCESS
            self._accel_active = self._accel_abandoned = False
            self._sync_lock()
            self._log("accel result", "done" if ok else "failed",
                      self._read_back_text("accel") if ok else "")
            with self._lock:
                self._results["accel"] = "done" if ok else "failed"
        compasses = cal["compasses"]
        all_done = bool(compasses) and all(c["done"] for c in compasses)
        if self._compass == "running" and all_done:
            self._compass = "report"
            for c in compasses:
                self._log(f"compass {c['id']} result", c["status"],
                          f"fitness {c['fitness']}; offsets {c['offsets']}")
            ok = all(c["status"] == "success" for c in compasses)
            with self._lock:
                self._results["compass"] = "ready to save" if ok else "failed"
        elif self._compass == "report" and compasses and not all_done:
            self._compass = "running"  # the FC began the calibration again by itself
            with self._lock:
                self._results["compass"] = "running"

    def _watch_loop(self) -> None:
        while not self._closed.wait(0.25):
            try:
                self.watch_once()
            except mb.BenchError:
                continue
