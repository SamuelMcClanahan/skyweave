#!/usr/bin/env python3
"""Motor bench console: check the FC's logging, then turn one motor from the keyboard.

Decision SIM-D4 and findings SIM-F10 and SIM-F12 (DRONE_CONTRACTS_D0.md section
11.7); the procedure is in ``v2/docs/SIM_DATA_CAPTURE_RUNBOOK.md``, section 5.3.

This tool is a small ground station for the FC's USB port. Close QGroundControl
first: one program holds the port.

``check``
    Reads only. It shows that the FC answers, the session's parameters against
    the values the runbook asks for, which telemetry arrives (battery voltage,
    ESC telemetry, motor outputs, radio), and the logs on the FC's SD card.

``spin``
    A prompt. ``A 20`` turns motor A at 20 % for 4 s; ``A 20 2`` for 2 s;
    ``sweep A`` asks before each of the default steps; ``status`` prints the
    telemetry; ``q`` ends. While a motor runs it prints RPM, voltage, current and
    output twice per second. Each run adds one row to ``motor-runs.csv`` and all
    of its samples to ``motor-raw.csv``. Every MAVLink message of the session
    goes to a ``.tlog`` file, which a ground station can open. A run counts only
    with the FC's answer: a refused or unanswered motor test is written as that,
    and a value older than 0.5 s is written as missing, not as a reading.
    ``--ui`` also shows the same data on a local page (``bench_dashboard.py``).

What it sends: a ground-station ``HEARTBEAT`` (system 255), message-rate
requests, parameter reads, a log-list request and, in ``spin``, one
``MAV_CMD_DO_MOTOR_TEST`` for each run that a person starts (percent, one motor,
a time limit of at most 5 s that the FC keeps by itself). It sends no parameter
value, no arm and no mode. The parameters are Samuel's to set with the ground
station (fc README section 6).

Usage, from ``v2/``::

    uv run --no-project --with pymavlink==2.4.50 --with pyserial \\
        python deploy/bench/motor_bench.py check
    uv run --no-project --with pymavlink==2.4.50 --with pyserial \\
        python deploy/bench/motor_bench.py spin --out ../_local/bench/<date>

``--fc <device>`` names the port; without it the tool tries each
``/dev/cu.usbmodem*`` port.

Nothing here writes a label. The readings are Provisional until Samuel says
otherwise.
"""

from __future__ import annotations

import argparse
import csv
import glob
import os
import re
import statistics
import struct
import sys
import threading
import time
from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

MOTORS = {"A": 1, "B": 2, "C": 3, "D": 4}
DEFAULT_STEPS = (10, 20, 30, 40, 50, 60, 70, 80, 90, 100)
MAX_RUN_S = 5.0
STALE_S = 0.5  # a value older than this is missing, not a reading
ACK_WAIT_S = 1.5  # how long the FC has to answer a motor test
TAIL_S = 1.0  # samples kept after the run's end
LOG_WAIT_S = 5.0  # between the two reads of the SD card's log list
MAV_CMD_DO_MOTOR_TEST = 209
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MOTOR_TEST_THROTTLE_PERCENT = 0
MAV_RESULT = {0: "accepted", 1: "temporarily rejected", 2: "denied", 3: "unsupported",
              4: "failed", 5: "in progress"}
# SYS_STATUS, ATTITUDE, SERVO_OUTPUT_RAW, RC_CHANNELS, ESC_TELEMETRY_1_TO_4: 10 Hz each.
STREAMS = (1, 30, 36, 65, 11030)
STREAM_US = 100_000

# The runbook's session values (section 4). ``check`` compares; it does not set.
SESSION_PARAMS = {
    "LOG_DISARMED": 1,
    "LOG_BITMASK": 442367,
    "SERIAL5_PROTOCOL": 16,
    "SERVO_BLH_AUTO": 1,
    "SERVO_BLH_POLES": 14,
}
INFO_PARAMS = ("LOG_BACKEND_TYPE", "MOT_PWM_TYPE", "SERVO_BLH_TRATE", "BATT_MONITOR",
               "BATT_AMP_PERVLT", "RC5_OPTION")


class BenchError(RuntimeError):
    """The FC link cannot do what was asked."""


@dataclass(frozen=True)
class Snapshot:
    """The telemetry at one moment. A value that is not fresh is ``None`` or empty."""

    t: float
    volts: float | None = None
    amps: float | None = None
    rpm: tuple[int, ...] = ()
    esc_temp: tuple[int, ...] = ()
    pwm: tuple[int, ...] = ()
    attitude: tuple[float, float, float] | None = None  # roll, pitch, yaw in degrees

    @property
    def fresh(self) -> bool:
        return self.volts is not None or bool(self.rpm) or bool(self.pwm)


# --------------------------------------------------------------------------- pure part


def motor_test_fields(motor: str, percent: float, seconds: float) -> tuple[float, ...]:
    """The seven parameters of ``MAV_CMD_DO_MOTOR_TEST`` for one run."""
    if motor not in MOTORS:
        raise BenchError(f"motor {motor!r}: use one of {', '.join(MOTORS)}")
    if not 0.0 <= percent <= 100.0:
        raise BenchError(f"percent {percent}: out of 0 to 100")
    if not 0.0 < seconds <= MAX_RUN_S:
        raise BenchError(f"run time {seconds} s: the limit is {MAX_RUN_S} s")
    return (float(MOTORS[motor]), float(MOTOR_TEST_THROTTLE_PERCENT), float(percent),
            float(seconds), 1.0, 0.0, 0.0)


def parse_run(line: str, default_s: float) -> tuple[str, float, float]:
    """``"A 20"`` or ``"a 20 2"`` to (motor, percent, seconds), checked."""
    parts = line.split()
    if len(parts) not in (2, 3):
        raise BenchError("type a motor and a percent, for example: A 20")
    try:
        percent = float(parts[1])
        seconds = float(parts[2]) if len(parts) == 3 else default_s
    except ValueError as exc:
        raise BenchError(f"not a number: {exc}") from exc
    motor = parts[0].upper()
    motor_test_fields(motor, percent, seconds)
    return motor, percent, seconds


def fresh_snapshot(
    now: float, t0: float, values: dict[str, object], rx: dict[str, float],
    stale_s: float = STALE_S,
) -> Snapshot:
    """The telemetry at ``now``. ``rx`` holds the receive time of each message kind; a
    kind that was not received within ``stale_s`` gives no value."""

    def live(kind: str) -> bool:
        return kind in rx and now - rx[kind] <= stale_s

    power = live("SYS_STATUS")
    esc = live("ESC_TELEMETRY_1_TO_4")
    return Snapshot(
        t=now - t0,
        volts=values.get("volts") if power else None,  # type: ignore[arg-type]
        amps=values.get("amps") if power else None,  # type: ignore[arg-type]
        rpm=values.get("rpm", ()) if esc else (),  # type: ignore[arg-type]
        esc_temp=values.get("esc_temp", ()) if esc else (),  # type: ignore[arg-type]
        pwm=values.get("pwm", ()) if live("SERVO_OUTPUT_RAW") else (),  # type: ignore[arg-type]
        attitude=values.get("attitude") if live("ATTITUDE") else None,  # type: ignore[arg-type]
    )


def ack_verdict(result: int | None) -> str:
    """The FC's answer to a motor test, as the run's status."""
    if result is None:
        return "no answer"
    if result == 0:
        return "accepted"
    return f"refused: {MAV_RESULT.get(result, 'result')} ({result})"


def run_summary(samples: list[Snapshot], t_start: float, seconds: float) -> dict[str, object]:
    """One row for a run: the second half of the run is taken as settled."""
    in_run = [s for s in samples if s.t >= t_start]
    held = [s for s in in_run if t_start + seconds / 2.0 <= s.t <= t_start + seconds]
    rpm = [max(s.rpm) for s in held if s.rpm]
    volts = [s.volts for s in in_run if s.volts is not None]
    amps = [s.amps for s in in_run if s.amps is not None]
    temps = [max(s.esc_temp) for s in in_run if s.esc_temp]
    pwm = [max(s.pwm) for s in held if s.pwm]
    return {
        "rpm": round(statistics.median(rpm)) if rpm else "",
        "volts_min": round(min(volts), 2) if volts else "",
        "amps_max": round(max(amps), 1) if amps else "",
        "esc_temp_max": max(temps) if temps else "",
        "pwm": round(statistics.median(pwm)) if pwm else "",
        "samples": len([s for s in held if s.fresh]),
    }


def param_report(found: dict[str, float]) -> tuple[list[str], bool]:
    """Lines for the session parameters, and whether every one has its session value."""
    lines: list[str] = []
    all_set = True
    for name, want in SESSION_PARAMS.items():
        got = found.get(name)
        if got is None:
            lines.append(f"  {name:<18} no answer            (runbook: {want})")
            all_set = False
        elif int(got) == want:
            lines.append(f"  {name:<18} {int(got):<10} ok")
        else:
            lines.append(f"  {name:<18} {int(got):<10} NOT the runbook's {want}")
            all_set = False
    return lines, all_set


LogList = dict[int, tuple[int, int, int]]  # log id -> (num_logs, last_log_num, size)


def log_verdict(first: LogList, second: LogList) -> tuple[str, str]:
    """Whether the FC writes a log now, from two reads of its log list.

    ``yes`` needs evidence: a newer log number, or the newest log grew between the reads.
    Logs that only exist are ``unverified``: an old log says nothing about this session.
    """
    if not second:
        return "no", "NONE listed: no card, or no log yet"
    num_logs, last, _ = next(iter(second.values()))
    size2 = second.get(last, (0, 0, 0))[2]
    before = next(iter(first.values()))[1] if first else None
    size1 = first.get(last, (0, 0, 0))[2] if first else 0
    what = f"{num_logs} logs; the newest is number {last}, {size2} bytes"
    if before is not None and last > before:
        return "yes", f"{what} (a new log since the first read)"
    if first and size2 > size1:
        return "yes", f"{what} (it grew by {size2 - size1} bytes between the reads)"
    return "unverified", f"{what} (it did not grow between the reads)"


def next_session_path(folder: Path) -> Path:
    """The next ``motor-session-NN.tlog``: one above the highest number there."""
    numbers = [
        int(m.group(1))
        for f in folder.glob("motor-session-*.tlog")
        if (m := re.fullmatch(r"motor-session-(\d+)\.tlog", f.name))
    ]
    return folder / f"motor-session-{max(numbers, default=0) + 1:02d}.tlog"


# --------------------------------------------------------------------------- the FC link


class FcLink:
    """A ground-station link: telemetry in, and the few requests this tool may send."""

    def __init__(self, device: str, baud: int, tlog: Path | None = None,
                 conn: object | None = None) -> None:
        os.environ.setdefault("MAVLINK20", "1")
        from pymavlink import mavutil

        self._mav = mavutil.mavlink
        if conn is None:
            try:
                conn = mavutil.mavlink_connection(
                    device, baud=baud, source_system=255, dialect="ardupilotmega"
                )
            except Exception as exc:  # noqa: BLE001 - pyserial and socket errors differ
                raise BenchError(
                    f"cannot open {device}: {exc}. Is QGroundControl closed? A serial"
                    " device needs pyserial (see the usage line)"
                ) from exc
        self._conn = conn
        if self._conn.wait_heartbeat(timeout=10) is None:
            self._conn.close()
            raise BenchError(f"no heartbeat from an FC on {device}")
        # The library writes a .tlog for a serial port only, so this class writes it: each
        # message as 8 bytes of time (microseconds, big-endian) and the packet. "xb": a
        # session never writes over the file of another one.
        self.tlog_path = tlog
        self._tlog = tlog.open("xb") if tlog is not None else None
        self.tlog_bytes = 0
        self._t0 = time.monotonic()
        self._lock = threading.Lock()
        self._values: dict[str, object] = {}
        self._rx: dict[str, float] = {}
        self._last_rx = self._t0
        self._ack: int | None = None
        self.rc_count = 0
        self.armed = False
        self.counts: Counter[str] = Counter()
        self.params: dict[str, float] = {}
        self.logs: LogList = {}
        self.texts: list[tuple[float, str]] = []
        self.error: str | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()
        self.request_streams()

    def request_streams(self) -> None:
        for msg_id in STREAMS:
            self._conn.mav.command_long_send(
                self._conn.target_system, self._conn.target_component,
                MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, STREAM_US, 0, 0, 0, 0, 0,
            )

    def _pump(self) -> None:
        try:
            self._pump_loop()
        except Exception as exc:  # noqa: BLE001 - a pulled plug must reach the prompt
            self.error = f"{type(exc).__name__}: {exc}"

    def _pump_loop(self) -> None:
        last_hb = 0.0
        while not self._stop.is_set():
            if time.monotonic() - last_hb > 1.0:
                self._conn.mav.heartbeat_send(
                    self._mav.MAV_TYPE_GCS, self._mav.MAV_AUTOPILOT_INVALID, 0, 0, 0
                )
                last_hb = time.monotonic()
                if self._tlog:
                    self._tlog.flush()  # a .tlog that survives a pulled plug
            msg = self._conn.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            kind = msg.get_type()
            now = time.monotonic()
            if self._tlog and kind != "BAD_DATA":
                packet = struct.pack(">Q", int(time.time() * 1.0e6) & ~3) + msg.get_msgbuf()
                self._tlog.write(packet)
                self.tlog_bytes += len(packet)
            with self._lock:
                self.counts[kind] += 1
                self._rx[kind] = now
                self._last_rx = now
                v = self._values
                if kind == "SYS_STATUS":
                    v["volts"] = (msg.voltage_battery / 1000.0
                                  if msg.voltage_battery not in (0, 65535) else None)
                    v["amps"] = msg.current_battery / 100.0 if msg.current_battery >= 0 else None
                elif kind == "ESC_TELEMETRY_1_TO_4":
                    v["rpm"] = tuple(int(x) for x in msg.rpm)
                    v["esc_temp"] = tuple(int(x) for x in msg.temperature)
                elif kind == "SERVO_OUTPUT_RAW":
                    v["pwm"] = (msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw)
                elif kind == "ATTITUDE":
                    v["attitude"] = tuple(round(x * 57.29578, 1)
                                          for x in (msg.roll, msg.pitch, msg.yaw))
                elif kind == "RC_CHANNELS":
                    self.rc_count = int(msg.chancount)
                elif kind == "HEARTBEAT" and msg.get_srcSystem() == self._conn.target_system:
                    self.armed = bool(msg.base_mode & self._mav.MAV_MODE_FLAG_SAFETY_ARMED)
                elif kind == "PARAM_VALUE":
                    self.params[str(msg.param_id).rstrip("\x00")] = float(msg.param_value)
                elif kind == "LOG_ENTRY":
                    self.logs[int(msg.id)] = (int(msg.num_logs), int(msg.last_log_num),
                                              int(msg.size))
                elif kind == "COMMAND_ACK" and msg.command == MAV_CMD_DO_MOTOR_TEST:
                    self._ack = int(msg.result)
                elif kind == "STATUSTEXT":
                    self.texts = [*self.texts[-19:], (now - self._t0, str(msg.text))]
            if kind == "STATUSTEXT":
                print(f"    FC: {msg.text}")

    def _alive(self) -> None:
        if self.error is not None:
            raise BenchError(f"the FC link stopped: {self.error}")

    def snapshot(self) -> Snapshot:
        self._alive()
        with self._lock:
            return fresh_snapshot(time.monotonic(), self._t0, dict(self._values), dict(self._rx))

    def silent_s(self) -> float:
        """Seconds since the last message of any kind from the FC."""
        with self._lock:
            return time.monotonic() - self._last_rx

    def read_params(self, names: tuple[str, ...], timeout_s: float = 3.0) -> dict[str, float]:
        self._alive()
        for name in names:
            self._conn.mav.param_request_read_send(
                self._conn.target_system, self._conn.target_component, name.encode(), -1
            )
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            with self._lock:
                if all(n in self.params for n in names):
                    break
            time.sleep(0.05)
        with self._lock:
            return {n: self.params[n] for n in names if n in self.params}

    def read_logs(self, timeout_s: float = 2.0) -> LogList:
        self._alive()
        with self._lock:
            self.logs = {}
        self._conn.mav.log_request_list_send(
            self._conn.target_system, self._conn.target_component, 0, 0xFFFF
        )
        time.sleep(timeout_s)
        with self._lock:
            return dict(self.logs)

    def motor_test(self, motor: str, percent: float, seconds: float) -> None:
        self._alive()
        fields = motor_test_fields(motor, percent, seconds)
        with self._lock:
            self._ack = None
        self._conn.mav.command_long_send(
            self._conn.target_system, self._conn.target_component,
            MAV_CMD_DO_MOTOR_TEST, 0, *fields,
        )

    def wait_ack(self, timeout_s: float = ACK_WAIT_S) -> int | None:
        """The FC's result for the last motor test, or ``None`` if it gave none in time."""
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            self._alive()
            with self._lock:
                if self._ack is not None:
                    return self._ack
            time.sleep(0.02)
        return None

    def stop_motor(self, motor: str) -> None:
        """Ask for 0 % on the motor. The FC's own time limit ends a run in any case."""
        self.motor_test(motor, 0.0, 1.0)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        if self._tlog:
            self._tlog.close()
            self._tlog = None
        self._conn.close()


def open_link(device: str, baud: int, tlog: Path | None = None) -> FcLink:
    """The FC link on ``device``; ``auto`` tries each USB modem port of this Mac in turn."""
    if device != "auto":
        return FcLink(device, baud, tlog)
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        raise BenchError("no /dev/cu.usbmodem* port: is the FC on USB? Or name it with --fc")
    for port in ports:
        print(f"trying {port} ...")
        try:
            return FcLink(port, baud, tlog)
        except BenchError as exc:
            print(f"  {exc}")
    raise BenchError("no FC answered on a USB modem port. Is QGroundControl closed?")


# --------------------------------------------------------------------------- commands


def telemetry_lines(link: FcLink) -> tuple[list[str], bool]:
    s = link.snapshot()
    with link._lock:
        rc = link.rc_count
        armed = link.armed
    esc = bool(s.rpm)
    volts = "no fresh reading" if s.volts is None else f"{s.volts:.2f} V"
    amps = "no fresh reading" if s.amps is None else f"{s.amps:.1f} A (scale not this ESC's)"
    lines = [
        f"  last message         {link.silent_s():.1f} s ago",
        f"  armed                {'YES' if armed else 'no'}",
        f"  battery voltage      {volts}",
        f"  battery current      {amps}",
        f"  ESC telemetry        {'yes' if esc else 'NONE in the last 0.5 s'}"
        + (f"   rpm {list(s.rpm)}   temp {list(s.esc_temp)}" if esc else
           "   (needs a battery on the ESC, the session parameters and a restart)"),
        f"  motor outputs        {list(s.pwm) if s.pwm else 'no fresh reading'}",
        f"  radio channels       {rc if rc else 'none seen'}",
    ]
    return lines, esc


def run_check(args: argparse.Namespace) -> int:
    link = open_link(args.fc, args.baud)
    try:
        print("FC answers. Listening for 3 s ...")
        time.sleep(3.0)
        print("Session parameters (set with the ground station; this tool only reads):")
        found = link.read_params(tuple(SESSION_PARAMS) + INFO_PARAMS)
        lines, params_ok = param_report(found)
        print("\n".join(lines))
        for name in INFO_PARAMS:
            got = found.get(name)
            print(f"  {name:<18} {'no answer' if got is None else f'{got:g}'}")
        print("Telemetry:")
        lines, esc_ok = telemetry_lines(link)
        print("\n".join(lines))
        print(f"Logs on the FC's SD card (two reads, {LOG_WAIT_S:g} s apart):")
        first = link.read_logs()
        time.sleep(LOG_WAIT_S)
        verdict, line = log_verdict(first, link.read_logs())
        print(f"  {line}")
        print("Summary:")
        print(f"  parameters as the runbook asks   {'yes' if params_ok else 'NO'}")
        print(f"  ESC telemetry arrives            {'yes' if esc_ok else 'NO'}")
        shown = "yes" if verdict == "yes" else verdict.upper()
        print(f"  the FC writes a log now          {shown}")
        if verdict == "unverified":
            print("  UNVERIFIED: logs are on the card, but this check saw none grow. Pull the"
                  " card after the first run and look for a new file before you trust it.")
        return 0 if (params_ok and esc_ok and verdict == "yes") else 1
    finally:
        link.close()


def _append(path: Path, header: list[str], rows: list[list[object]]) -> None:
    new = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        if new:
            writer.writerow(header)
        writer.writerows(rows)


RUN_HEADER = ["motor", "throttle_pct", "seconds", "status", "rpm", "volts_min", "amps_max",
              "esc_temp_max", "pwm", "samples"]
RAW_HEADER = ["motor", "throttle_pct", "t", "volts", "amps", "rpm1", "rpm2", "rpm3", "rpm4",
              "pwm1", "pwm2", "pwm3", "pwm4"]


def one_run(
    link: FcLink, out: Path, motor: str, percent: float, seconds: float,
    sleep: Callable[[float], None] = time.sleep,
) -> str:
    """One motor run. Returns its status; the row in ``motor-runs.csv`` holds the same."""
    t_start = link.snapshot().t
    link.motor_test(motor, percent, seconds)
    status = ack_verdict(link.wait_ack())
    print(f"    FC answer to the motor test: {status}")
    if status.startswith("refused"):
        _append(out / "motor-runs.csv", RUN_HEADER,
                [[motor, percent, seconds, status, "", "", "", "", "", 0]])
        print("    no run: the row holds the refusal")
        return status
    samples: list[Snapshot] = []
    try:
        next_print = 0.0
        while True:
            s = link.snapshot()
            samples.append(s)
            elapsed = s.t - t_start
            if elapsed >= next_print:
                rpm = max(s.rpm) if s.rpm else "-"
                volts = "-" if s.volts is None else f"{s.volts:.2f}"
                amps = "-" if s.amps is None else f"{s.amps:.1f}"
                pwm = max(s.pwm) if s.pwm else "-"
                print(f"    {elapsed:4.1f} s   rpm {rpm:>6}   {volts:>6} V   {amps:>5} A"
                      f"   output {pwm}")
                next_print += 0.5
            if elapsed >= seconds + TAIL_S:
                break
            sleep(0.1)
    except KeyboardInterrupt:
        link.stop_motor(motor)
        status += "; stopped by Ctrl-C"
        print("    asked for 0 %")
    row = run_summary(samples, t_start, seconds)
    if row["samples"] == 0:
        status += "; no fresh telemetry"
    _append(out / "motor-runs.csv", RUN_HEADER,
            [[motor, percent, seconds, status, *[row[k] for k in RUN_HEADER[4:]]]])

    def four(values: tuple[int, ...]) -> list[object]:
        return [*values[:4], *[""] * (4 - len(values[:4]))]

    _append(out / "motor-raw.csv", RAW_HEADER,
            [[motor, percent, f"{s.t - t_start:.2f}",
              "" if s.volts is None else s.volts, "" if s.amps is None else s.amps,
              *four(s.rpm), *four(s.pwm)] for s in samples])
    print(f"    row written ({status}): rpm {row['rpm'] or 'none'}, lowest voltage"
          f" {row['volts_min'] or 'none'}, {row['samples']} settled samples")
    return status


def run_spin(args: argparse.Namespace) -> int:
    out: Path = args.out
    out.mkdir(parents=True, exist_ok=True)
    tlog = next_session_path(out)
    link = open_link(args.fc, args.baud, tlog)
    print(f"Connected. Every message goes to {tlog}")
    print("Runs go to motor-runs.csv and motor-raw.csv in the same folder.")
    ui = None
    if args.ui:
        import bench_dashboard

        ui = bench_dashboard.serve(link, out, args.ui_port)
        print(f"Dashboard: {ui.url}")
        bench_dashboard.open_window(ui.url)
    print(f"Type: A 20 (motor, percent; {args.seconds:g} s)   A 20 2 (2 s)   sweep A"
          "   status   q")
    print(f"Each run ends by itself; the limit is {MAX_RUN_S:g} s. Ctrl-C in a run asks for 0 %.")
    try:
        while True:
            try:
                line = input("motor> ").strip()
            except EOFError:
                break
            if not line:
                continue
            word = line.split()[0].lower()
            try:
                if word in ("q", "quit", "exit"):
                    break
                if word == "status":
                    print("\n".join(telemetry_lines(link)[0]))
                elif word == "sweep":
                    motor = line.split()[1].upper() if len(line.split()) > 1 else ""
                    motor_test_fields(motor, 0.0, args.seconds)
                    for pct in DEFAULT_STEPS:
                        ask = input(f"  {pct} % on motor {motor}: Enter = run, s = skip,"
                                    " q = stop the sweep: ").strip().lower()
                        if ask == "q":
                            break
                        if ask != "s":
                            one_run(link, out, motor, float(pct), args.seconds)
                else:
                    one_run(link, out, *parse_run(line, args.seconds))
            except BenchError as exc:
                print(f"  {exc}")
                if link.error is not None:
                    break
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        if ui is not None:
            ui.close()
        link.close()
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name, text in (("check", "read the FC's state"), ("spin", "turn one motor at a time")):
        p = sub.add_parser(name, help=text)
        p.add_argument("--fc", default="auto",
                       help="the FC's device; auto (default) tries /dev/cu.usbmodem*")
        p.add_argument("--baud", type=int, default=115200)
        if name == "spin":
            p.add_argument("--out", type=Path, required=True, help="the folder for the records")
            p.add_argument("--seconds", type=float, default=4.0,
                           help=f"run time when none is typed, at most {MAX_RUN_S}")
            p.add_argument("--ui", action=argparse.BooleanOptionalAction, default=True,
                           help="show the dashboard page (default: yes)")
            p.add_argument("--ui-port", type=int, default=8765)
    args = ap.parse_args(argv)
    try:
        return run_check(args) if args.cmd == "check" else run_spin(args)
    except BenchError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
