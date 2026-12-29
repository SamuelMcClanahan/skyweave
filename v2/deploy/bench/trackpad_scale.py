#!/usr/bin/env python3
"""Thrust test with the MacBook trackpad as the force sensor (decision SIM-D4).

Contract findings SIM-F9 to SIM-F11 (DRONE_CONTRACTS_D0.md section 11.7); the
procedure is step SC-05 of ``v2/docs/SIM_DATA_CAPTURE_RUNBOOK.md``.

The trackpad of a MacBook with Force Touch reports a force with each touch.
This tool reads it through Apple's private MultitouchSupport framework, the
way the TrackWeight app does (struct layout from the OpenMultitouchSupport
project, read 2026-12-18). The framework gives a force **only while it sees a
touch**: a finger, or a metal tip that is joined to the MacBook's case.

``probe``
    Print the force live. Use it first, to see that the pad reads the rig.

``run``
    One motor. It takes a tare, then a reference mass at the motor (this turns
    the pad's units into grams of thrust through the rig's lever), then one run
    for each throttle step. Each run adds a row to the thrust CSV file that
    ``thrust_curve.py`` reads, and every sample goes to a raw CSV file.

    Without ``--fc`` the tool sends nothing: a person starts each motor run
    with the ground station. With ``--fc <device>`` the tool is the ground
    station: after an Enter at its prompt it sends one ``MAV_CMD_DO_MOTOR_TEST``
    (percent, one motor, a time limit that the FC keeps by itself) and reads
    the battery voltage, and the motor speed if the FC has ESC telemetry. It
    sends a GCS ``HEARTBEAT``, that command and two message-rate requests, and
    nothing else: no parameter, no arm, no mode.
    The FC link is ``motor_bench.FcLink``, the same one the motor bench console
    uses. It runs only when a person runs it, and each run waits for Enter.

Usage, from ``v2/`` (``--fc`` needs pymavlink and pyserial)::

    python3 deploy/bench/trackpad_scale.py probe
    uv run --no-project --with pymavlink==2.4.50 --with pyserial \\
        python deploy/bench/trackpad_scale.py run --motor A \\
        --fc /dev/cu.usbmodemXXXX --out ../_local/bench/<date>/SC-05-thrust.csv

Nothing here writes a label. The readings are Provisional until Samuel says
otherwise.
"""

from __future__ import annotations

import argparse
import csv
import ctypes
import statistics
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

from motor_bench import MAX_RUN_S, BenchError, ack_verdict, motor_test_fields, open_link

MT_PATH = "/System/Library/PrivateFrameworks/MultitouchSupport.framework/MultitouchSupport"
DEFAULT_STEPS = "10,20,30,40,50,60,70,80,90,100"
REST_S = 0.5  # samples before the motor starts: the tare of that run
SETTLE_S = 2.0  # a still reading (tare, reference)
PLATEAU_FRACTION = 0.9
WINDOW_S = 0.3


class ScaleError(BenchError):
    """The pad cannot give a reading."""


@dataclass(frozen=True)
class Sample:
    t: float
    touches: int
    force: float


# --------------------------------------------------------------------------- pure part


def still_value(samples: list[Sample]) -> float:
    """The force of a rig at rest: the median of the samples."""
    if len(samples) < 5:
        raise ScaleError(
            "the pad gave no force. It reads only under a touch: a finger, or a metal"
            " tip joined to the MacBook's case"
        )
    return statistics.median(s.force for s in samples)


def plateau(samples: list[Sample], rest_s: float, direction: str) -> dict[str, float]:
    """The rise of one motor run above its own tare, in the pad's units.

    The first ``rest_s`` of the samples is the tare. The run is the part where the
    rolling median stays within ``PLATEAU_FRACTION`` of its highest rise.
    """
    if len(samples) < 10:
        raise ScaleError("too few samples: the pad lost the touch in the run")
    sign = 1.0 if direction == "down" else -1.0
    t0 = samples[0].t
    rest = [s.force for s in samples if s.t - t0 <= rest_s]
    if len(rest) < 3:
        raise ScaleError("no samples before the motor start: the tare of the run is missing")
    tare = statistics.median(rest)
    rise = [sign * (s.force - tare) for s in samples]
    rolled: list[float] = []
    lo = 0
    for i, s in enumerate(samples):
        while samples[lo].t < s.t - WINDOW_S:
            lo += 1
        rolled.append(statistics.median(rise[lo : i + 1]))
    peak = max(rolled)
    held = [r for r, m in zip(rise, rolled, strict=True) if m >= PLATEAU_FRACTION * peak]
    held.sort()
    held_s = (samples[-1].t - t0) * len(held) / len(samples)
    return {
        "tare": tare,
        "rise": statistics.median(held),
        "spread": held[(3 * len(held)) // 4] - held[len(held) // 4],
        "held_s": held_s,
    }


def grams(rise: float, ref_rise: float | None, ref_g: float | None) -> float:
    """Pad units to grams of thrust at the motor, through the reference mass."""
    if ref_rise is None or ref_g is None:
        return rise
    if ref_rise <= 0.0:
        raise ScaleError("the reference mass did not move the reading up")
    return rise * ref_g / ref_rise


# --------------------------------------------------------------------------- the trackpad


class _MTPoint(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float)]


class _MTVector(ctypes.Structure):
    _fields_ = [("position", _MTPoint), ("velocity", _MTPoint)]


class _MTTouch(ctypes.Structure):
    _fields_ = [
        ("frame", ctypes.c_int),
        ("timestamp", ctypes.c_double),
        ("identifier", ctypes.c_int),
        ("state", ctypes.c_int),
        ("fingerId", ctypes.c_int),
        ("handId", ctypes.c_int),
        ("normalizedPosition", _MTVector),
        ("total", ctypes.c_float),
        ("pressure", ctypes.c_float),
        ("angle", ctypes.c_float),
        ("majorAxis", ctypes.c_float),
        ("minorAxis", ctypes.c_float),
        ("absolutePosition", _MTVector),
        ("field14", ctypes.c_int),
        ("field15", ctypes.c_int),
        ("density", ctypes.c_float),
    ]


_FRAME_CB = ctypes.CFUNCTYPE(
    None, ctypes.c_void_p, ctypes.POINTER(_MTTouch), ctypes.c_int, ctypes.c_double, ctypes.c_int
)


class Trackpad:
    """Frames of the built-in trackpad: one :class:`Sample` for each frame with a touch."""

    def __init__(self) -> None:
        try:
            self._mt = ctypes.CDLL(MT_PATH)
        except OSError as exc:
            raise ScaleError(f"MultitouchSupport does not load (needs a Mac): {exc}") from exc
        self._mt.MTDeviceCreateDefault.restype = ctypes.c_void_p
        self._mt.MTRegisterContactFrameCallback.argtypes = [ctypes.c_void_p, _FRAME_CB]
        self._mt.MTUnregisterContactFrameCallback.argtypes = [ctypes.c_void_p, _FRAME_CB]
        self._mt.MTDeviceStart.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self._mt.MTDeviceStop.argtypes = [ctypes.c_void_p]
        self._dev = self._mt.MTDeviceCreateDefault()
        if not self._dev:
            raise ScaleError("no trackpad found")
        self._lock = threading.Lock()
        self._samples: list[Sample] = []
        self._cb = _FRAME_CB(self._on_frame)
        self._mt.MTRegisterContactFrameCallback(self._dev, self._cb)
        self._mt.MTDeviceStart(self._dev, 0)

    def _on_frame(self, _dev, touches, count, timestamp, _frame) -> None:  # noqa: ANN001
        force = sum(touches[i].pressure for i in range(count))
        with self._lock:
            self._samples.append(Sample(float(timestamp), int(count), float(force)))

    def collect(self, seconds: float) -> list[Sample]:
        """The samples with a touch in the next ``seconds``."""
        with self._lock:
            self._samples = []
        time.sleep(seconds)
        with self._lock:
            return [s for s in self._samples if s.touches > 0]

    def close(self) -> None:
        self._mt.MTUnregisterContactFrameCallback(self._dev, self._cb)
        self._mt.MTDeviceStop(self._dev)


# --------------------------------------------------------------------------- commands


def run_probe(seconds: float) -> int:
    pad = Trackpad()
    print("Force of the trackpad, 5 lines per second. No line = no touch seen. Ctrl-C ends.")
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            got = pad.collect(0.2)
            if got:
                force = statistics.median(s.force for s in got)
                print(f"  force {force:8.1f}   touches {got[-1].touches}   frames {len(got)}")
            else:
                print("  no touch")
    except KeyboardInterrupt:
        pass
    finally:
        pad.close()
    return 0


def _append(path: Path, header: list[str], rows: list[list[object]]) -> None:
    new = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        if new:
            writer.writerow(header)
        writer.writerows(rows)


def _grab(link: object, box: list) -> None:
    """Keep the FC's telemetry of this moment (a timer calls it in the run)."""
    try:
        box.append(link.snapshot())  # type: ignore[attr-defined]
    except BenchError:
        pass  # the link stopped; the row then has no FC readings


def run_motor(args: argparse.Namespace) -> int:
    motor = args.motor.upper()
    steps = [float(s) for s in args.steps.split(",") if s.strip()]
    motor_test_fields(motor, 0.0, args.seconds)  # refuse a bad motor or time before any run
    out: Path = args.out
    raw: Path = args.raw or out.with_name(out.stem + "-raw.csv")
    out.parent.mkdir(parents=True, exist_ok=True)
    pad = Trackpad()
    link = open_link(args.fc, args.baud) if args.fc else None
    thrust_header = ["motor", "throttle_pct", "scale_g", "volts", "pad_rise", "pad_tare",
                     "pad_spread", "held_s", "ref_g", "ref_rise", "rpm", "fc_status"]
    raw_header = ["motor", "throttle_pct", "t", "touches", "force"]
    try:
        input(f"Motor {motor}. The rig rests on the pad, the motor is stopped. Enter: ")
        tare = still_value(pad.collect(SETTLE_S))
        print(f"  tare {tare:.1f} (pad units)")
        ref_g: float | None = None
        ref_rise: float | None = None
        typed = input("Reference mass in grams, put AT THE MOTOR (empty = none): ").strip()
        if typed:
            ref_g = float(typed)
            input("  Put it on, let it rest. Enter: ")
            sign = 1.0 if args.direction == "down" else -1.0
            ref_rise = sign * (still_value(pad.collect(SETTLE_S)) - tare)
            grams(1.0, ref_rise, ref_g)
            print(f"  {ref_g:.0f} g reads {ref_rise:.1f}: 1 pad unit = {ref_g / ref_rise:.2f} g"
                  " at the motor")
            input("  Take it off. Enter: ")
            back = still_value(pad.collect(SETTLE_S))
            print(f"  tare again {back:.1f} (was {tare:.1f})")
        else:
            print("  no reference: scale_g will be pad units, not grams at the motor")
        _append(out, thrust_header, [[motor, 0, 0.0, "", 0.0, round(tare, 2), "", "", ref_g or "",
                                      "" if ref_rise is None else round(ref_rise, 2), "", ""]])
        for pct in steps:
            who = "this tool turns" if link else "you start"
            ask = input(f"{pct:.0f} %: Enter = {who} motor {motor} for {args.seconds:.0f} s,"
                        " s = skip, q = stop: ").strip().lower()
            if ask == "q":
                break
            if ask == "s":
                continue
            if link is None:
                print("  start the motor test in the ground station now")
            mid_run: list = []
            timers = [
                threading.Timer(REST_S, link.motor_test, (motor, pct, args.seconds)),
                # the FC's readings in the settled part of the run, not after it
                threading.Timer(REST_S + 0.75 * args.seconds, _grab, (link, mid_run)),
            ] if link else []
            for timer in timers:
                timer.start()
            try:
                samples = pad.collect(REST_S + args.seconds + 1.5)
            except KeyboardInterrupt:
                if link:
                    link.stop_motor(motor)
                raise
            _append(raw, raw_header, [[motor, pct, f"{s.t:.4f}", s.touches, f"{s.force:.2f}"]
                                      for s in samples])
            fc_status = ack_verdict(link.wait_ack(0.1)) if link else "not sent by this tool"
            if fc_status.startswith("refused"):
                print(f"  no run: the FC's answer was {fc_status}")
                continue
            try:
                p = plateau(samples, REST_S, args.direction)
            except ScaleError as exc:
                print(f"  no reading: {exc}")
                continue
            thrust = grams(p["rise"], ref_rise, ref_g)
            snap = mid_run[0] if mid_run else None
            volts = snap.volts if snap else None
            rpm = max(snap.rpm) if snap and snap.rpm else None
            unit = "g" if ref_g else "pad units"
            print(f"  thrust {thrust:.0f} {unit}   spread {p['spread']:.1f}   held"
                  f" {p['held_s']:.1f} s   volts {volts if volts else 'not read'}"
                  f"   rpm {rpm if rpm is not None else 'no ESC telemetry'}   FC: {fc_status}")
            if p["held_s"] < 1.0:
                print("  note: the rise held less than 1 s. Did the motor run?")
            _append(out, thrust_header, [[motor, pct, round(thrust, 1), volts or "",
                                          round(p["rise"], 2), round(p["tare"], 2),
                                          round(p["spread"], 2), round(p["held_s"], 2),
                                          ref_g or "",
                                          "" if ref_rise is None else round(ref_rise, 2),
                                          "" if rpm is None else rpm, fc_status]])
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        if link:
            link.close()
        pad.close()
    print(f"rows in {out}; every sample in {raw}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    probe = sub.add_parser("probe", help="print the force live")
    probe.add_argument("--seconds", type=float, default=30.0)
    run = sub.add_parser("run", help="the thrust runs of one motor")
    run.add_argument("--motor", required=True, help="A, B, C or D (the motor test's order)")
    run.add_argument("--out", type=Path, required=True, help="the thrust CSV file (rows are added)")
    run.add_argument("--raw", type=Path, default=None, help="every sample (default: <out>-raw.csv)")
    run.add_argument("--steps", default=DEFAULT_STEPS, help="throttle percents, in order")
    run.add_argument("--seconds", type=float, default=4.0, help=f"run time, at most {MAX_RUN_S}")
    run.add_argument("--direction", choices=("down", "up"), default="down",
                     help="down: the thrust pushes on the pad (default); up: it lifts")
    run.add_argument("--fc", default=None,
                     help="the FC's device, or auto: this tool then sends the motor test itself")
    run.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args(argv)
    try:
        return run_probe(args.seconds) if args.cmd == "probe" else run_motor(args)
    except BenchError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
