"""The process rehearsal ([X17], Provisional): the real ``companiond`` flies the simulator.

The closed loop ([X12], [X14]) flies the companion *core* in one Python
process on an injected clock. On the vehicle two processes run ([C10]):
percepd sends detection packets over UDP, and ``python -m
skyweave2.drone.companiond`` holds the tracker, mission, guidance, FC link,
ground UI and recorder on the board's own clock. One rehearsal flies that
arrangement, in real time, on the loopback interface::

    SITL (--model JSON, speedup 1) <-UDP-> bridge thread (reference plant)
      SERIAL1 <-TCP-> companiond          a child process, started by its real
                                          command line, token in its environment
      SERIAL0 <-TCP-> pilot thread        heartbeat, mode switch by RC override,
                                          SIM_STATE truth (as the harness, [S0])
    camera process: newest truth -> painted picture -> sensor step -> percepd
      pipeline -> [P1] packet -> percepd's UdpSender -> detection port ([C8])
    operator thread: the harness's scripted human (``Script``), commands as
      encoded [P5] packets with the token to the command port, acks on the
      same socket, mission state and FC link health packets from their ports
    ground-page thread: ``GET /state`` with the token header once a second, as
      the page does ([U6])

Clocks ([C1]). The companion's clock, percepd's ``board_clock`` and every
clock here read ``CLOCK_MONOTONIC`` of one machine, so board times compare
across the processes with no offset. The simulator's time is another clock:
truth samples carry SITL's ``time_boot_ms``. :class:`ClockAlignment` maps a
board time onto it for the hit judgement (its docstring says how, and what
its error bound does and does not cover). A frame's ``t_cap`` is the board
clock at the moment the camera process took the newest truth, so the time
the paint, the sensor step and the detector take is real latency, as on the
vehicle. That truth is one sample period (20 ms) plus its transport old at
that moment; the report gives its age.

A run ends when the vehicle has landed and disarmed, on ``--timeout-s``, or
when a child dies. Then the companion gets SIGTERM and must exit by itself
with status 0 and leave a complete recording that replays exactly ([R3]).
Everything started here is stopped on every path.

Limits, all on purpose:

- One rehearsal at a time on a machine: the companion's UDP ports are fixed
  defaults ([C8], contract §9) and its command line cannot move them. A busy
  port is refused before anything starts.
- Probe seeds only. A rehearsal runs in real time on a shared machine and
  does not repeat digit for digit; ``rehearsal.json`` says ``"repeatable":
  false``. It is a development result, never an acceptance result.
- Scenarios S1, S2 and S5 only: their scripts need nothing but commands and
  the mode switch. S3 (scripted detection dropouts), S4 (a relay that blacks
  out the FC link), S6 and the probes (moving objects, other cameras, wind
  and airframes) are refused.
- The companion's command line cannot set the camera model or the mount, so
  a world whose camera is not the default is refused
  (:data:`COMPANIOND_CLI_GAPS`).
- The detector is the red-blob stand-in of [X14], not the flight detector.

The UI token is made fresh for each run (``secrets``), given to the child in
its environment, and used by the operator and the ground-page thread. It is
never printed, logged or written; the child's log and the recording are
searched for it after the run.

Wall-clock reads here are process control and process timing. The report
holds board and simulator times and durations, never a date.
"""

from __future__ import annotations

import bisect
import json
import math
import multiprocessing
import os
import secrets
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.request
from collections.abc import Callable, Iterable, Mapping, Sequence
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from pathlib import Path
from statistics import fmean
from typing import Any

from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.camera import CameraModel
from skyweave2.drone.companiond import UI_ENV_VAR
from skyweave2.drone.core import replay
from skyweave2.drone.fullsim.bridge import DEFAULT_PHYSICS_HZ, SimBridge, Simulator
from skyweave2.drone.fullsim.json_backend import backend_port
from skyweave2.drone.fullsim.loop import (
    fullsim_sitl,
    fullsim_sitl_params,
    hit_report,
    mission_event_times,
    pass_report,
    plant_wind,
    target_radius_m,
)
from skyweave2.drone.fullsim.model import load_model
from skyweave2.drone.fullsim.percepd_feed import RedBlobBackend
from skyweave2.drone.fullsim.picture_camera import PictureRuntime, detection_frame
from skyweave2.drone.fullsim.picture_painter import (
    Ellipse,
    PaintedPictureMaker,
    picture_rotation,
    project_ellipse,
)
from skyweave2.drone.fullsim.picture_service import PictureObject, PicturePose
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.fullsim.sensor import SensorModel
from skyweave2.drone.ground_ui import STATE_PATH, TOKEN_HEADER
from skyweave2.drone.harness.batch import versions
from skyweave2.drone.harness.camera_sim import Pose, mount_with_error
from skyweave2.drone.harness.scenarios import (
    APPROVE_IDLE_PWM,
    SWITCH_PWM,
    Script,
    SendCommand,
    SetSwitch,
    SwitchPosition,
    World,
    build_world,
)
from skyweave2.drone.harness.scorecard import END_LANDED, TruthSample
from skyweave2.drone.harness.seeds import SeedSet, check_seed
from skyweave2.drone.harness.sitl_loop import (
    GCS_HEARTBEAT_MS,
    RC_REFRESH_MS,
    TRUTH_HZ,
    TRUTH_STALL_MS,
    UI_POLL_MS,
    Home,
    truth_from_sim_state,
)
from skyweave2.drone.mission import MissionConfig
from skyweave2.drone.packets import (
    AckPacket,
    CommandPacket,
    DetectionPacket,
    FcLinkHealthPacket,
    GateState,
    MissionStatePacket,
    PacketKind,
)
from skyweave2.drone.percepd.detect import Backend
from skyweave2.drone.percepd.sources import board_clock
from skyweave2.drone.recording import RecordingError, Stream, read_records
from skyweave2.drone.sitl import DEFAULT_HOME, PilotLink, SitlPaths, ensure_sitl, instance_ports
from skyweave2.drone.types import Clock
from skyweave2.drone.udp import DEFAULT_PORTS, LOOPBACK, Address, UdpReceiver, UdpSender
from skyweave2.drone.vehicle_state import LinkConfig

# Every number below is Provisional ([X17]); none is tuned on a gate scene.

SUPPORTED_SCENARIOS = ("S1", "S2", "S5")
"""Scenarios whose script needs only commands and the mode switch."""
TOUCH_SCENARIOS = ("S2",)
"""Scenarios whose rehearsal must end with a hit in the pass."""

DEFAULT_CAMERA_FPS = 15.0
DEFAULT_INSTANCE = 30
DEFAULT_TIMEOUT_S = 480.0
"""Wall seconds from the companion's start: about 45 s to a GPS position, the
180 s flight budget, the return and the landing, and room to spare."""

PACE_MIN = 0.9
PACE_WINDOW_S = 2.0
"""The pace check: simulated seconds per wall second, over every window of
:data:`PACE_WINDOW_S` wall seconds of the flight, must not fall under
:data:`PACE_MIN`. A slower simulator means the companion, which runs on the
real clock, flew a vehicle that answered late."""

STOP_GRACE_S = 10.0  # from SIGTERM to the companion's own exit
END_AFTER_DISARM_MS = 1_000  # the run ends this long after the vehicle disarmed
TRUTH_LOST_MS = 10_000  # no truth for this long ends the run (SITL or the bridge stopped)
ALIGN_WINDOW_MS = 500
STARTUP_TIMEOUT_S = 60.0

COMPANION_UDP_PORTS = tuple(DEFAULT_PORTS.values())
"""The fixed ports of [C8] (contract §9): the companion binds detection and
command; the rehearsal listens on mission state and FC link health."""

COMPANIOND_CLI_GAPS = (
    "the camera model: mount, lens and distortion (the default c3_forward, e1_f1000 always)",
    "the guidance law and every guidance, mission and tracker constant",
    "the UDP ports and hosts: detection and command (bound), track, mission state and FC link "
    "health (published to 127.0.0.1 only, so a listener on the ground laptop cannot get them)",
    "the FC link constants (system and component ids, the approve channel, the bounds)",
    "the FC connect timeout and retry period",
    "a way to say it is ready: a starter can only wait for its packets or read its log",
    "the log level",
)
"""What ``companiond``'s command line cannot set (``companiond.config_from_args``)."""

_EKF_GPS_TEXTS = ("EKF3 IMU0 is using GPS", "EKF3 IMU1 is using GPS")
_PREARM_BIT = mavlink2.MAV_SYS_STATUS_PREARM_CHECK
_TRUTH_WIRE = struct.Struct("<qq6d")  # board ms, simulator ms, N, E, D, roll, pitch, yaw
_TOKEN_REMOVED = "[token removed]"

_ORDER_START: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("the prime's ack", ("cmd:prime:accepted",)),
    ("PRIMED->LAUNCH", ("transition:PRIMED->LAUNCH",)),
    ("LAUNCH->SEARCH", ("transition:LAUNCH->SEARCH",)),
    ("a candidate", ("candidate:",)),
    ("ACQUIRING->ENGAGED", ("transition:ACQUIRING->ENGAGED",)),
)
_ORDER_END: Mapping[str, tuple[tuple[str, tuple[str, ...]], ...]] = {
    "S1": (
        ("hold_complete", ("hold_complete",)),
        ("ENGAGED->COMPLETE", ("transition:ENGAGED->COMPLETE",)),
        ("COMPLETE->RETURN", ("transition:COMPLETE->RETURN",)),
        ("RETURN->LAND", ("transition:RETURN->LAND",)),
    ),
    "S2": (
        ("the commit", ("commit:",)),
        ("ENGAGED->TOUCH", ("transition:ENGAGED->TOUCH",)),
        (
            "TOUCH->MISS or TOUCH->COMPLETE",
            ("transition:TOUCH->MISS", "transition:TOUCH->COMPLETE"),
        ),
        ("the return", ("transition:MISS->RETURN", "transition:COMPLETE->RETURN")),
        ("RETURN->LAND", ("transition:RETURN->LAND",)),
    ),
    "S5": (
        ("the commit", ("commit:",)),
        ("ENGAGED->TOUCH", ("transition:ENGAGED->TOUCH",)),
        ("TOUCH->ABORT", ("transition:TOUCH->ABORT",)),
        ("ABORT->RETURN", ("transition:ABORT->RETURN",)),
        ("RETURN->LAND", ("transition:RETURN->LAND",)),
    ),
}
"""The mission events a scenario must publish, in this order (each entry is a
label and the event-name prefixes that satisfy it). The scenario rows are
those of the [S8] scorecard."""


class RehearsalRefused(ValueError):
    """The rehearsal will not start, and why (exit status 2)."""


class StartupError(RuntimeError):
    """A part of the rehearsal did not come up."""


# ---------------------------------------------------------------------------
# The companion's command line, the token, ports
# ---------------------------------------------------------------------------


def new_token() -> str:
    """A fresh UI token for one run: 43 characters of ``[A-Za-z0-9_-]``, inside
    the [P5c] pattern and the deploy rule (B-F18)."""
    return secrets.token_urlsafe(32)


def companion_argv(*, fc_port: int, recording: Path, ui_port: int) -> list[str]:
    """The real companion's command line for a rehearsal ([F1]: the literal
    loopback, the SITL mode, the setpoint gate unlocked; never the token)."""
    return [
        sys.executable,
        "-m",
        "skyweave2.drone.companiond",
        "--fc",
        f"tcp:{LOOPBACK}:{fc_port}",
        "--record",
        str(recording),
        "--enable-setpoints",
        "--ui-port",
        str(ui_port),
    ]


def companion_env(token: str, base: Mapping[str, str] | None = None) -> dict[str, str]:
    """The child's environment: the caller's, plus the token ([P5c]: not argv)."""
    env = dict(os.environ if base is None else base)
    env[UI_ENV_VAR] = token
    return env


def busy_ports(udp: Iterable[int] = (), tcp: Iterable[int] = ()) -> list[str]:
    """The named ports something already holds on this machine."""
    busy = []
    for port in udp:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.bind((LOOPBACK, port))
            except OSError:
                busy.append(f"UDP {port}")
    for port in tcp:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            # A port that only waits out an old connection is free for SITL too.
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(("0.0.0.0", port))
            except OSError:
                busy.append(f"TCP {port}")
    return busy


def check_ports_free(udp: Iterable[int] = (), tcp: Iterable[int] = ()) -> None:
    """Refuse when a port the rehearsal needs is taken."""
    busy = busy_ports(udp, tcp)
    if busy:
        raise RehearsalRefused(
            f"in use on this machine: {', '.join(busy)}. The companion's UDP ports are fixed "
            "defaults ([C8]), so one rehearsal (or companion) runs at a time; stop the other "
            "one, or pick another --instance for the SITL ports"
        )


def free_tcp_port() -> int:
    """A TCP port that is free now on the loopback (for the ground UI)."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind((LOOPBACK, 0))
        return int(sock.getsockname()[1])


def stop_child(
    proc: subprocess.Popen[bytes], grace_s: float = STOP_GRACE_S
) -> tuple[int | None, bool]:
    """SIGTERM, then wait for the child's own exit. A child that is still there
    after ``grace_s`` is killed. Returns its status and whether it was killed."""
    if proc.poll() is None:
        proc.terminate()
    try:
        return proc.wait(timeout=grace_s), False
    except subprocess.TimeoutExpired:
        proc.kill()
        with suppress(subprocess.TimeoutExpired):
            proc.wait(timeout=5.0)
        return proc.returncode, True


def scrub_token(path: Path, token: str) -> bool:
    """Whether the file held the token. If it did, the file is rewritten
    without it, so the secret does not stay on the disk."""
    try:
        data = path.read_bytes()
    except OSError:
        return False
    secret = token.encode("ascii")
    if secret not in data:
        return False
    path.write_bytes(data.replace(secret, _TOKEN_REMOVED.encode("ascii")))
    return True


# ---------------------------------------------------------------------------
# Clocks and pace
# ---------------------------------------------------------------------------


class ClockAlignment:
    """Board ms to simulator ms, from truth samples seen on both clocks.

    Each pair is a sample's simulator time and the board time at which the
    pilot thread read it. A sample is read after its instant, so ``board -
    simulator`` is the true offset of the clocks at that moment plus the
    sample's transport delay, which is never negative. For a board time ``T``
    the offset used is the smallest one among the pairs read within
    ``window_ms`` of ``T`` (the least delayed sample), and ``T`` minus that is
    the simulator time.

    :meth:`error_ms` is the spread of the offsets in that window. It covers
    the transport jitter and any drift of the simulator against real time
    inside the window (a stall of 30 ms shows as 30 ms). It cannot show a
    delay that every sample in the window shares; on the loopback that is the
    reader's poll period (2 ms) plus the kernel's. With no pair inside the
    window the nearest pair is used, and the error bound grows by the
    distance to it.
    """

    def __init__(self, pairs: Iterable[tuple[int, int]], window_ms: int = ALIGN_WINDOW_MS) -> None:
        ordered = sorted(pairs)
        self._board = [board for board, _ in ordered]
        self._offset = [board - sim for board, sim in ordered]
        self.window_ms = window_ms

    def __len__(self) -> int:
        return len(self._board)

    def _offsets(self, board_ms: float) -> tuple[list[int], float]:
        if not self._board:
            raise ValueError("no clock pairs")
        lo = bisect.bisect_left(self._board, board_ms - self.window_ms)
        hi = bisect.bisect_right(self._board, board_ms + self.window_ms)
        if lo < hi:
            return self._offset[lo:hi], 0.0
        i = min(max(lo - 1, 0), len(self._board) - 1)
        j = min(lo, len(self._board) - 1)
        if abs(self._board[j] - board_ms) < abs(self._board[i] - board_ms):
            i = j
        return [self._offset[i]], abs(self._board[i] - board_ms)

    def to_sim(self, board_ms: float) -> float:
        offsets, _ = self._offsets(board_ms)
        return board_ms - min(offsets)

    def error_ms(self, board_ms: float) -> float:
        offsets, gap = self._offsets(board_ms)
        return float(max(offsets) - min(offsets) + gap)


class PaceMeter:
    """Simulated time against wall time, read at each physics step of the bridge."""

    def __init__(
        self,
        timer: Callable[[], float] = time.monotonic,
        *,
        sample_s: float = 0.1,
        stall_s: float = 0.02,
    ) -> None:
        self._timer = timer
        self._sample_s = sample_s
        self._stall_s = stall_s
        self._last: float | None = None
        self._newest: tuple[float, float] | None = None
        self.samples: list[tuple[float, float]] = []  # (wall s, simulated s)
        self.stalls: list[tuple[float, float]] = []  # (wall s at its end, length s)

    def on_step(self, sim_s: float) -> None:
        now = self._timer()
        last = self._last
        if last is not None and now - last >= self._stall_s:
            self.stalls.append((now, now - last))
        self._last = now
        self._newest = (now, sim_s)
        if not self.samples or now - self.samples[-1][0] >= self._sample_s:
            self.samples.append((now, sim_s))

    def report(
        self, t_from_s: float, t_to_s: float, window_s: float = PACE_WINDOW_S
    ) -> dict[str, Any]:
        """The pace between two wall times: over the whole span, over its slowest
        window of ``window_s``, and the longest time the bridge took no step."""
        rows = [row for row in self.samples if t_from_s <= row[0] <= t_to_s]
        newest = self._newest
        if rows and newest is not None and rows[-1][0] < newest[0] <= t_to_s:
            rows.append(newest)  # the last step, between two kept samples
        out: dict[str, Any] = {
            "wall_s": None,
            "sim_s": None,
            "pace": None,
            "window_s": window_s,
            "slowest_window_pace": None,
            "slowest_window_at_s": None,
            "longest_stall_ms": None,
            "stalls_over_100_ms": 0,
        }
        if len(rows) < 2:
            return out
        wall = rows[-1][0] - rows[0][0]
        sim = rows[-1][1] - rows[0][1]
        stalls = [length for end, length in self.stalls if t_from_s <= end <= t_to_s]
        if self._last is not None and self._last < t_to_s:
            stalls.append(t_to_s - max(self._last, t_from_s))  # no step up to the end
        slowest: tuple[float, float] | None = None
        j = 0
        for i, (wall_i, sim_i) in enumerate(rows):
            j = max(j, i)
            while j < len(rows) and rows[j][0] - wall_i < window_s:
                j += 1
            if j == len(rows):
                break
            pace = (rows[j][1] - sim_i) / (rows[j][0] - wall_i)
            if slowest is None or pace < slowest[0]:
                slowest = (pace, wall_i - rows[0][0])
        out.update(
            wall_s=wall,
            sim_s=sim,
            pace=sim / wall if wall > 0 else None,
            longest_stall_ms=1000.0 * max(stalls, default=0.0),
            stalls_over_100_ms=sum(length > 0.1 for length in stalls),
        )
        if slowest is not None:
            out.update(slowest_window_pace=slowest[0], slowest_window_at_s=slowest[1])
        return out


# ---------------------------------------------------------------------------
# The camera and percepd, in their own process ([C10])
# ---------------------------------------------------------------------------


class WireRuntime(PictureRuntime):
    """[X14]'s percepd runtime with the packets leaving on percepd's real
    ``UdpSender``. ``frame_seq`` is percepd's own count of grabbed frames."""

    def __init__(self, backend: Backend, sender: UdpSender) -> None:
        super().__init__(backend)
        self.udp = sender

    def send(self, packet: DetectionPacket) -> bool:
        if not self.udp.send(packet):
            return False
        self.packet = packet
        return True


class CameraSender:
    """One frame: truth, painted picture, sensor step, percepd, one UDP packet.

    ``clock`` is the board clock; the frame's ``t_cap`` is its reading when
    :meth:`frame` is called with the newest truth ([C1]).
    """

    def __init__(
        self,
        world: World,
        sender: UdpSender,
        *,
        clock: Clock,
        seed: int,
        sensor_step: bool = True,
        backend: Backend | None = None,
    ) -> None:
        self.clock = clock
        self.seed = seed
        self.scene = world.scene
        self.target = world.target
        self.true_cam = mount_with_error(world.camera_model, world.camera.boresight_error_rad)
        self.runtime = WireRuntime(RedBlobBackend() if backend is None else backend, sender)
        self.sender = sender
        self._painter = PaintedPictureMaker()
        self._sensor = SensorModel() if sensor_step else None
        self.frames = 0
        self.capture_to_send_ms: list[float] = []
        self.truth_age_ms: list[int] = []

    def frame(self, pose: Pose, truth_board_ms: int | None = None) -> DetectionPacket | None:
        """Paint what the camera sees from ``pose`` now and send its packet.
        Returns the packet, or ``None`` when percepd sent none."""
        t_cap = self.clock()
        start = time.perf_counter()
        k = self.frames
        self.frames += 1
        north, east, down = (float(value) for value in pose.pos_ned)
        picture_pose = PicturePose((north, east, down), (pose.roll, pose.pitch, pose.yaw))
        r_ned_b = picture_rotation(picture_pose)
        target: Ellipse | None = None
        painted: list[Ellipse] = []
        for obj in self.scene:
            if not obj.present(t_cap):
                continue
            o_north, o_east, o_down = (float(value) for value in obj.position(t_cap))
            shape = PictureObject(
                obj.name, (o_north, o_east, o_down), float(obj.width_m), float(obj.height_m)
            )
            ellipse = project_ellipse(self.true_cam, r_ned_b, picture_pose.pos_ned, shape)
            if obj.name == self.target:
                target = ellipse
            if ellipse is not None:
                painted.append(ellipse)
        image = self._painter.paint(self.true_cam, r_ned_b, painted)
        painted_at = time.perf_counter()
        if self._sensor is not None:
            image, _ = self._sensor.apply(image, seed=self.seed, frame=k)
        sensed_at = time.perf_counter()
        packet = self.runtime.detect(image, t_cap, k)
        sent_at = time.perf_counter()
        self.capture_to_send_ms.append((sent_at - start) * 1000.0)
        if truth_board_ms is not None:
            self.truth_age_ms.append(t_cap - truth_board_ms)
        if packet is not None:
            self.runtime.frames.append(
                detection_frame(
                    packet,
                    self.true_cam,
                    target,
                    painted,
                    (painted_at - start) * 1000.0,
                    (sensed_at - painted_at) * 1000.0 if self._sensor is not None else 0.0,
                    (sent_at - sensed_at) * 1000.0,
                )
            )
        return packet

    def report(self) -> dict[str, Any]:
        """The detection side of ``rehearsal.json`` (process timing, Provisional)."""
        doc = self.runtime.report()
        percepd = self.runtime.percepd
        doc.update(
            frames_painted=self.frames,
            packets_sent=percepd.sent,
            send_errors=percepd.send_errors + self.sender.errors,
            capture_to_send_ms=_mean_max(self.capture_to_send_ms),
            truth_age_ms=_mean_max(self.truth_age_ms),
        )
        return doc


def _mean_max(values: Sequence[float]) -> dict[str, float | None]:
    return {
        "mean": fmean(values) if values else None,
        "max": float(max(values)) if values else None,
    }


def camera_process(
    conn: Any, scenario: str, seed: int, fps: float, sensor_step: bool, detection_port: int
) -> None:
    """The camera and percepd as their own process, as on the vehicle ([C10]).

    It gets the vehicle's truth as datagrams on a loopback port of its own
    (the newest one wins), paints a frame every ``1 / fps`` s, and sends the
    packets to the companion's detection port. A frame that is late is not
    made up for (no burst), so a slow stage lowers the frame rate, as
    percepd's keep-latest slot does. Anything on ``conn`` stops it; its
    report goes back on ``conn``. It never has the UI token.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the parent stops it
    world = build_world(scenario, seed)
    truth = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    truth.bind((LOOPBACK, 0))
    truth.setblocking(False)
    sender = UdpSender(LOOPBACK, detection_port)
    camera = CameraSender(world, sender, clock=board_clock(), seed=seed, sensor_step=sensor_step)
    period = 1.0 / fps
    newest: bytes | None = None
    due: float | None = None
    first: float | None = None
    last = 0.0
    late = 0
    conn.send({"truth_port": truth.getsockname()[1]})
    try:
        while True:
            now = time.monotonic()
            if conn.poll(0.01 if due is None else max(0.0, due - now)):
                break
            while True:  # the newest truth wins
                try:
                    newest = truth.recv(_TRUTH_WIRE.size)
                except (BlockingIOError, InterruptedError):
                    break
            if newest is None or len(newest) != _TRUTH_WIRE.size:
                continue
            now = time.monotonic()
            if due is not None and now < due:
                continue
            board_ms, _, north, east, down, roll, pitch, yaw = _TRUTH_WIRE.unpack(newest)
            pose = Pose(pos_ned=(north, east, down), roll=roll, pitch=pitch, yaw=yaw)
            camera.frame(pose, board_ms)
            first = now if first is None else first
            last = time.monotonic()
            due = (now if due is None else due) + period
            if due <= last:
                late += 1
                due = last
    except (EOFError, OSError):
        pass  # the parent went away
    finally:
        doc = camera.report()
        span = None if first is None else last - first
        doc.update(
            fps_asked=fps,
            fps_achieved=(camera.frames - 1) / span if span and camera.frames > 1 else None,
            frames_late=late,
            sensor_step=sensor_step,
            detector="red",
        )
        with suppress(OSError, ValueError):
            conn.send(doc)
        sender.close()
        truth.close()


class CameraChild:
    """The parent's handle on :func:`camera_process`."""

    def __init__(
        self, scenario: str, seed: int, fps: float, sensor_step: bool, detection_port: int
    ) -> None:
        ctx = multiprocessing.get_context("spawn")  # a clean interpreter: no forked threads
        self._conn, child_conn = ctx.Pipe()
        self._child_conn = child_conn
        self._proc = ctx.Process(
            target=camera_process,
            args=(child_conn, scenario, seed, fps, sensor_step, detection_port),
            name="rehearsal-camera",
            daemon=True,
        )
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        self._addr: Address | None = None
        self.truth_send_errors = 0

    def start(self, timeout_s: float = STARTUP_TIMEOUT_S) -> None:
        self._proc.start()
        self._child_conn.close()
        try:
            if not self._conn.poll(timeout_s):
                raise StartupError(f"the camera process said nothing for {timeout_s:g} s")
            hello = self._conn.recv()
        except (EOFError, OSError):
            raise StartupError("the camera process ended while starting") from None
        self._addr = (LOOPBACK, int(hello["truth_port"]))

    def send_truth(self, board_ms: int, sim_ms: int, pose: Pose) -> None:
        """The newest truth, to the camera. Never blocks: a full buffer drops it."""
        if self._addr is None:
            return
        north, east, down = pose.pos_ned
        data = _TRUTH_WIRE.pack(
            board_ms, sim_ms, north, east, down, pose.roll, pose.pitch, pose.yaw
        )
        try:
            self._sock.sendto(data, self._addr)
        except OSError:
            self.truth_send_errors += 1

    def alive(self) -> bool:
        return self._proc.is_alive()

    def stop(self, timeout_s: float = 15.0) -> dict[str, Any] | None:
        """Stop the process and return its report (``None`` if it gave none)."""
        report = None
        if self._proc.is_alive():
            with suppress(OSError, ValueError, EOFError):
                self._conn.send("stop")
                if self._conn.poll(timeout_s):
                    report = self._conn.recv()
        elif self._proc.pid is not None:
            with suppress(OSError, ValueError, EOFError):
                if self._conn.poll(0):
                    report = self._conn.recv()
        self.kill()
        return report if isinstance(report, dict) else None

    def kill(self) -> None:
        """End the process for certain. Safe to call again."""
        if self._proc.pid is not None:
            self._proc.join(timeout=5.0)
            if self._proc.is_alive():
                self._proc.terminate()
                self._proc.join(timeout=5.0)
            if self._proc.is_alive():
                self._proc.kill()
                self._proc.join(timeout=5.0)
        with suppress(OSError):
            self._conn.close()
        self._sock.close()


# ---------------------------------------------------------------------------
# The pilot's side (SERIAL0), as the harness plays it
# ---------------------------------------------------------------------------


class PilotSide:
    """SERIAL0: the GCS heartbeat, the mode switch by RC override, and the truth
    stream, as ``harness.sitl_loop`` does them ([S0]). Only the pilot thread
    calls :meth:`step`; the operator sets :attr:`switch`.

    A truth sample keeps SITL's ``time_boot_ms`` (the simulator's clock) and,
    beside it, the board time at which it was read. The scene is asked for
    its objects at that board time: the rehearsal's world runs on the board
    clock, like its script.
    """

    def __init__(
        self,
        pilot: PilotLink,
        *,
        clock: Clock,
        world: World,
        home: Home,
        link: LinkConfig,
        on_truth: Callable[[int, int, Pose], None] | None = None,
    ) -> None:
        self._pilot = pilot
        self._clock = clock
        self._world = world
        self._home = home
        self._fc_ids = (link.fc_sysid, link.fc_compid)
        self._approve_channel = link.approve_channel
        self.on_truth = on_truth
        self.switch = SwitchPosition.MANUAL
        self._switch_sent: SwitchPosition | None = None
        self._boot_ms: int | None = None
        self._ekf_gps: set[str] = set()
        self.prearm_ok = False
        self.armed: bool | None = None
        self.was_armed = False
        self.disarmed_at_ms: int | None = None
        self.samples: list[TruthSample] = []
        self.rx_board_ms: list[int] = []
        self.truth_rerequests = 0
        self._next_request = 0
        self._next_rc = 0
        self._next_heartbeat = 0

    @property
    def ready(self) -> bool:
        """What the GCS shows before the human primes: both EKF cores on GPS,
        the pre-arm checks passing, disarmed."""
        return len(self._ekf_gps) == len(_EKF_GPS_TEXTS) and self.prearm_ok and self.armed is False

    @property
    def newest_rx_ms(self) -> int | None:
        return self.rx_board_ms[-1] if self.rx_board_ms else None

    def landed(self, now_ms: int, hold_ms: int = END_AFTER_DISARM_MS) -> bool:
        """The vehicle flew and has been disarmed for ``hold_ms``."""
        at = self.disarmed_at_ms
        return self.was_armed and self.armed is False and at is not None and now_ms - at >= hold_ms

    def step(self) -> None:
        now = self._clock()
        for msg in self._pilot.poll():
            if (msg.get_srcSystem(), msg.get_srcComponent()) == self._fc_ids:
                self._on_message(msg, now)
        self._periodic(now)

    def _on_message(self, msg: Any, now: int) -> None:
        kind = msg.get_type()
        if kind == "ATTITUDE":
            self._boot_ms = int(msg.time_boot_ms)
        elif kind == "SIM_STATE" and self._boot_ms is not None:
            sim_ms = self._boot_ms
            if self.samples and sim_ms <= self.samples[-1].t_ms:
                return  # the same ATTITUDE again: one sample for each instant
            pose, vel = truth_from_sim_state(msg, self._home)
            objects = {}
            for obj in self._world.scene:
                if obj.present(now) or obj.name == self._world.target:
                    p = obj.position(now)
                    objects[obj.name] = (float(p[0]), float(p[1]), float(p[2]))
            self.samples.append(TruthSample(t_ms=sim_ms, pose=pose, vel_ned=vel, objects=objects))
            self.rx_board_ms.append(now)
            if self.on_truth is not None:
                self.on_truth(now, sim_ms, pose)
        elif kind == "HEARTBEAT":
            armed = bool(msg.base_mode & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed:
                self.was_armed = True
                self.disarmed_at_ms = None
            elif self.armed and self.was_armed:
                self.disarmed_at_ms = now
            self.armed = armed
        elif kind == "STATUSTEXT":
            for text in _EKF_GPS_TEXTS:
                if text in msg.text:
                    self._ekf_gps.add(text)
        elif kind == "SYS_STATUS":
            self.prearm_ok = bool(msg.onboard_control_sensors_health & _PREARM_BIT)

    def _send_rc(self) -> None:
        vals = [65535] * 8 + [0] * 10  # ch1-8: 65535 = no override; ch9-18: 0 = no override
        vals[4] = SWITCH_PWM[self.switch]  # channel 5: FLTMODE_CH
        vals[self._approve_channel - 1] = APPROVE_IDLE_PWM
        self._pilot.send(
            mavlink2.MAVLink_rc_channels_override_message(self._fc_ids[0], self._fc_ids[1], *vals)
        )
        self._switch_sent = self.switch

    def _periodic(self, now: int) -> None:
        newest = self.newest_rx_ms
        if (newest is None or now - newest > TRUTH_STALL_MS) and now >= self._next_request:
            # SITL can drop requests while it boots, so they repeat until truth flows.
            if newest is not None:
                self.truth_rerequests += 1
            for msg_id in (mavlink2.MAVLINK_MSG_ID_ATTITUDE, mavlink2.MAVLINK_MSG_ID_SIM_STATE):
                self._pilot.request_interval(msg_id, TRUTH_HZ)
            self._pilot.request_interval(mavlink2.MAVLINK_MSG_ID_SYS_STATUS, 2.0)
            self._next_request = now + TRUTH_STALL_MS
        if now >= self._next_rc or self.switch is not self._switch_sent:
            self._send_rc()
            self._next_rc = now + RC_REFRESH_MS
        if now >= self._next_heartbeat:
            self._pilot.heartbeat()
            self._next_heartbeat = now + GCS_HEARTBEAT_MS


# ---------------------------------------------------------------------------
# The operator: the harness's scripted human over the real ports
# ---------------------------------------------------------------------------


class Operator:
    """``harness.scenarios.Script`` over the real ports, on the board clock.

    The script is the harness's, unchanged: it primes after the vehicle shows
    ready, moves the switch after the prime's ack, approves the candidate it
    sees after the settle time, and so on. It reacts to the mission state
    packets on their port ([C8]) and to the acks the companion sends back to
    the command socket ([P5]). The event times in those packets are the
    companion's board times, which this thread's clock shares.

    What differs from the harness: the ack and the mission state packet of one
    command arrive on two sockets, so their order is not fixed; and "ready"
    also waits for an FC link health packet that says the link is up and the
    gate enabled, which stands for the harness's look into ``fc_link``.
    """

    def __init__(
        self,
        script: Script,
        token: str,
        *,
        clock: Clock,
        pilot: Any,
        states: UdpReceiver,
        health: UdpReceiver,
        commands: UdpReceiver,
        command_addr: Address,
    ) -> None:
        self._script = script
        self._token = token
        self._clock = clock
        self._pilot = pilot
        self._states_rx = states
        self._health_rx = health
        self._commands = commands
        self._command_addr = command_addr
        self._ready = False
        self.states: list[tuple[int, MissionStatePacket]] = []  # (board ms read, packet)
        self.acks: list[tuple[int, AckPacket]] = []
        self.sent: list[dict[str, Any]] = []
        self.switches: list[tuple[int, str]] = []
        self.health: FcLinkHealthPacket | None = None
        self.health_packets = 0
        self.send_errors = 0
        self.stuck: str | None = None

    def step(self) -> None:
        now = self._clock()
        acks = [r.packet for r in self._commands.poll() if isinstance(r.packet, AckPacket)]
        states = [
            r.packet for r in self._states_rx.poll() if isinstance(r.packet, MissionStatePacket)
        ]
        self.acks.extend((now, ack) for ack in acks)
        self.states.extend((now, pkt) for pkt in states)
        if acks or states:
            self._script.on_output(now, states, acks)
        for r in self._health_rx.poll():
            if isinstance(r.packet, FcLinkHealthPacket):
                self.health = r.packet
                self.health_packets += 1
        if not self._ready and self._vehicle_ready():
            self._ready = True
            self._script.on_ready(now)
        for action in self._script.pop_due(now):
            self._do(action, now)
        self.stuck = self._script.stuck(now)

    def _vehicle_ready(self) -> bool:
        health = self.health
        return (
            bool(self._pilot.ready)
            and health is not None
            and health.fc_link_up
            and health.gate_state is GateState.ENABLED
        )

    def _do(self, action: Any, now: int) -> None:
        if isinstance(action, SendCommand):
            packet = CommandPacket(
                cmd_id=action.cmd_id,
                token=self._token,
                command=action.command,
                params=action.params,
            )
            if not self._commands.reply(packet, self._command_addr):
                self.send_errors += 1
            self.sent.append(
                {"t_ms": now, "command": action.command.value, "cmd_id": action.cmd_id}
            )
        elif isinstance(action, SetSwitch):
            self._pilot.switch = action.position
            self.switches.append((now, action.position.value))
        else:
            raise RuntimeError(f"the rehearsal cannot do {type(action).__name__}")


class GroundPage:
    """The page's state poll ([U6]): ``GET /state`` with the token in its header,
    never through a proxy. Each poll the companion accepts is a ground heartbeat."""

    def __init__(self, ui_port: int, token: str) -> None:
        self._request = urllib.request.Request(
            f"http://{LOOPBACK}:{ui_port}{STATE_PATH}", headers={TOKEN_HEADER: token}
        )
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.polls = 0
        self.heartbeats = 0
        self.errors = 0

    def step(self) -> None:
        try:
            with self._opener.open(self._request, timeout=2.0) as response:
                body = json.loads(response.read())
        except (OSError, ValueError):
            self.errors += 1  # counted only: an error's text is never logged
            return
        self.polls += 1
        if isinstance(body, dict) and body.get("heartbeat") is True:
            self.heartbeats += 1


class _Worker:
    """One thread that calls ``step`` every ``period_s`` until stopped."""

    def __init__(self, name: str, step: Callable[[], None], period_s: float) -> None:
        self._step = step
        self._period_s = period_s
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=name, daemon=True)
        self.name = name
        self.error: BaseException | None = None

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                self._step()
                self._stop.wait(self._period_s)
        except Exception as exc:  # noqa: BLE001 - the run ends on it and reports it
            self.error = exc

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=5.0)


# ---------------------------------------------------------------------------
# The report
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class FlightLog:
    """Everything one rehearsal gathered; :func:`rehearsal_report` judges it."""

    scenario: str
    seed: int
    vehicle: str
    end_reason: str
    states: Sequence[tuple[int, MissionStatePacket]]  # (board ms read, packet), in arrival order
    truth: Sequence[TruthSample]  # ``t_ms`` on the simulator's clock
    truth_rx_board_ms: Sequence[int]
    target: str
    target_radius_m: float | None
    camera: Mapping[str, Any] | None
    pace: Mapping[str, Any]
    replay_exact: bool
    replay_mismatch: str | None
    recording: Mapping[str, Any]
    companion_exit: int | None
    companion_killed: bool
    companion_exited_early: bool
    operator: Mapping[str, Any]
    ground_page: Mapping[str, Any]
    token_found_in: Sequence[str] = ()
    command_line: Sequence[str] = ()
    run_versions: Mapping[str, str] | None = None


def mission_order_problems(scenario: str, names: Sequence[str]) -> list[str]:
    """What is missing from the scenario's order of mission events
    (:data:`_ORDER_END`): the first step that does not follow the one before it."""
    steps = _ORDER_START + _ORDER_END[scenario]
    at = 0
    before = "the start"
    for label, prefixes in steps:
        hit = next((i for i in range(at, len(names)) if names[i].startswith(prefixes)), None)
        if hit is None:
            return [f"mission state order: {label} is missing after {before}"]
        at = hit + 1
        before = label
    return []


def recording_summary(path: Path) -> dict[str, Any]:
    """Whether the companion left a whole recording: it starts with ``meta``,
    every line parses, and the last line is finished.

    ``detection_frames_missing`` counts the gaps in ``frame_seq`` from the
    first recorded detection to the last: packets percepd sent that the
    companion never took in. Packets sent before the companion bound its port
    come before the first record and are not counted.
    """
    out: dict[str, Any] = {
        "file": path.name,
        "complete": False,
        "records": 0,
        "mission_state_records": 0,
        "detection_records": 0,
        "detection_first_frame_seq": None,
        "detection_frames_missing": None,
        "ground_hb_records": 0,
        "error": None,
    }
    try:
        data = path.read_bytes()
        counts: dict[Stream, int] = {}
        first = None
        seqs: list[int] = []
        for record in read_records(path):
            first = record.stream if first is None else first
            counts[record.stream] = counts.get(record.stream, 0) + 1
            if isinstance(record.packet, DetectionPacket):
                seqs.append(record.packet.frame_seq)
    except OSError as exc:
        out["error"] = type(exc).__name__
        return out
    except RecordingError as exc:
        out["error"] = str(exc)
        return out
    out.update(
        records=sum(counts.values()),
        mission_state_records=counts.get(Stream.MISSION_STATE, 0),
        detection_records=counts.get(Stream.DETECTION, 0),
        ground_hb_records=counts.get(Stream.GROUND_HB, 0),
    )
    if seqs:
        out.update(
            detection_first_frame_seq=min(seqs),
            detection_frames_missing=max(seqs) - min(seqs) + 1 - len(set(seqs)),
        )
    if first is not Stream.META:
        out["error"] = "the first record is not meta"
    elif not data.endswith(b"\n"):
        out["error"] = "the last line is not finished"
    else:
        out["complete"] = True
    return out


def replay_check(path: Path) -> tuple[bool, str | None]:
    """The project's replay check ([R3]) on a recording: exact, or why not."""
    try:
        result = replay(path)
    except RecordingError as exc:
        return False, str(exc)
    except Exception as exc:  # noqa: BLE001 - a recording replay cannot read is not exact
        return False, type(exc).__name__
    return result.matches, result.mismatch()


def rehearsal_report(log: FlightLog) -> dict[str, Any]:
    """``rehearsal.json``: what was flown, its numbers, and every problem.

    The engage, commit and pass-end times are the mission events' own board
    times, mapped onto the simulator's clock (:class:`ClockAlignment`) before
    ``hit_report`` and ``pass_report`` read the truth samples.
    """
    packets = [packet for _, packet in log.states]
    events = [event for packet in packets for event in packet.events]
    names = [event.name for event in events]
    states: list[dict[str, Any]] = []
    for packet in packets:
        if not states or states[-1]["state"] != packet.mission_state.value:
            states.append({"t_ms": packet.t, "state": packet.mission_state.value})

    board = dict(
        zip(("engaged", "commit", "pass_end"), mission_event_times(packets), strict=True)
    )
    align = ClockAlignment(
        zip(log.truth_rx_board_ms, (sample.t_ms for sample in log.truth), strict=True)
    )
    sim: dict[str, int | None] = {}
    errors: list[float] = []
    for name, t_board in board.items():
        if t_board is None or not len(align):
            sim[name] = None
        else:
            sim[name] = round(align.to_sim(t_board))
            errors.append(align.error_ms(t_board))
    times = (sim["engaged"], sim["commit"], sim["pass_end"])
    hit = hit_report(log.truth, log.target, *times, log.target_radius_m)
    approach = pass_report(log.truth, log.target, *times)

    problems = mission_order_problems(log.scenario, names)
    if log.end_reason != END_LANDED:
        problems.append(f"no landing: the run ended with {log.end_reason!r}")
    if log.scenario in TOUCH_SCENARIOS and hit["hit_in_pass"] is not True:
        closest = approach["closest_run_m"]
        problems.append(
            f"no hit in the pass ({log.scenario} is a touch scenario): hit {hit['hit']}, "
            f"hit_in_pass {hit['hit_in_pass']}, closest "
            + ("unknown" if closest is None else f"{closest:.2f} m")
        )
    if not log.replay_exact:
        problems.append(f"the recording does not replay exactly ([R3]): {log.replay_mismatch}")
    if not log.recording.get("complete"):
        problems.append(f"the recording is not complete: {log.recording.get('error')}")
    elif log.recording.get("mission_state_records") != len(packets):
        problems.append(
            f"mission state packets: {len(packets)} came over UDP, the recording holds "
            f"{log.recording.get('mission_state_records')}"
        )
    if log.companion_exited_early:
        problems.append(
            f"the companion exited by itself during the run, status {log.companion_exit}"
        )
    elif log.companion_killed:
        problems.append(
            f"the companion did not exit within {STOP_GRACE_S:g} s of SIGTERM and was killed"
        )
    elif log.companion_exit != 0:
        problems.append(f"the companion's exit status after SIGTERM is {log.companion_exit}, not 0")
    slowest = log.pace.get("slowest_window_pace")
    if slowest is None:
        problems.append("the pace of the simulator is unknown: the bridge took no steps")
    elif slowest < PACE_MIN:
        problems.append(
            f"pace: {slowest:.2f} of real time over a {PACE_WINDOW_S:g} s window, "
            f"{log.pace.get('slowest_window_at_s'):.1f} s into the flight (limit {PACE_MIN:g}; "
            f"whole flight {log.pace.get('pace'):.2f})"
        )
    if log.camera is None:
        problems.append("the camera process gave no report")
    elif log.camera.get("send_errors"):
        problems.append(f"detection UDP send errors: {log.camera['send_errors']}")
    if log.operator.get("send_errors"):
        problems.append(f"command UDP send errors: {log.operator['send_errors']}")
    if not log.ground_page.get("heartbeats"):
        problems.append("no state poll of the ground page was accepted as a heartbeat ([U6])")
    for name in log.token_found_in:
        problems.append(f"{name} held the UI token ([P5c]); it was removed from the file")

    camera = dict(log.camera or {})
    return {
        "format": "skyweave-drone-rehearsal",
        "format_v": 1,
        "status": "Provisional",
        "repeatable": False,
        "scenario": log.scenario,
        "seed": log.seed,
        "seed_set": SeedSet.PROBE.value,
        "vehicle": log.vehicle,
        "versions": dict(log.run_versions or {}),
        "end_reason": log.end_reason,
        "passed": not problems,
        "problems": problems,
        "hit": hit["hit"],
        "hit_in_pass": hit["hit_in_pass"],
        "closest_run_m": approach["closest_run_m"],
        "pass": {
            "target_radius_m": hit["target_radius_m"],
            "hit_minus_commit_ms": hit["hit_minus_commit_ms"],
            "range_at_commit_m": approach["range_at_commit_m"],
            "speed_at_commit_mps": approach["speed_at_commit_mps"],
            "closest_minus_commit_ms": approach["closest_minus_commit_ms"],
            "board_ms": board,
            "sim_ms": sim,
            "truth_samples": len(log.truth),
            "clock_alignment": {
                "method": "smallest (board - simulator) offset of the truth samples read "
                f"within {ALIGN_WINDOW_MS} ms of the event",
                "error_bound_ms": max(errors, default=None),
                "not_covered": "a delay shared by every sample in the window "
                "(the reader's 2 ms poll period and the kernel's loopback)",
            },
        },
        "mission": {
            "packets": len(packets),
            "states": states,
            "final_state": states[-1]["state"] if states else None,
            "events": [{"t_ms": event.t, "name": event.name} for event in events],
        },
        "detection": {
            "frames_painted": camera.pop("frames_painted", None),
            "packets_sent": camera.pop("packets_sent", None),
            "capture_to_send_ms": camera.pop("capture_to_send_ms", None),
            "target_wholly_in_view": camera.pop("target_wholly_in_view", None),
            "target_found": camera.pop("target_found", None),
            **camera,
        },
        "pace": {**log.pace, "limit": PACE_MIN},
        "replay": {"exact": log.replay_exact, "mismatch": log.replay_mismatch},
        "recording": dict(log.recording),
        "companion": {
            "exit_status": log.companion_exit,
            "killed": log.companion_killed,
            "exited_early": log.companion_exited_early,
            "command_line": list(log.command_line),
            "command_line_cannot_set": list(COMPANIOND_CLI_GAPS),
        },
        "operator": dict(log.operator),
        "ground_page": dict(log.ground_page),
    }


# ---------------------------------------------------------------------------
# One rehearsal
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class RehearsalSpec:
    """One rehearsal: a scenario, a probe seed, a vehicle and where to write."""

    scenario: str
    seed: int
    out_dir: Path
    vehicle: str = "cone_x_tmotor"
    camera_fps: float = DEFAULT_CAMERA_FPS
    detector: str = "red"
    sensor_step: bool = True
    instance: int = DEFAULT_INSTANCE
    timeout_s: float = DEFAULT_TIMEOUT_S
    physics_hz: int = DEFAULT_PHYSICS_HZ
    sitl_paths: SitlPaths | None = None  # ``None``: the pinned SITL (``ensure_sitl``)

    def __post_init__(self) -> None:
        for name in ("camera_fps", "timeout_s"):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"{name} must be a finite number > 0, got {value!r}")
        if isinstance(self.instance, bool) or not isinstance(self.instance, int):
            raise ValueError(f"instance must be an int, got {self.instance!r}")
        if not 0 <= self.instance <= 99:
            raise ValueError(f"instance must be in [0, 99], got {self.instance!r}")


def check_world(spec: RehearsalSpec) -> World:
    """The scenario's world, or the reason the rehearsal cannot fly it."""
    if spec.scenario not in SUPPORTED_SCENARIOS:
        raise RehearsalRefused(
            f"the rehearsal flies {', '.join(SUPPORTED_SCENARIOS)} only: {spec.scenario} needs a "
            "scripted dropout, an FC link relay, moving objects or another world, which it "
            "does not have"
        )
    if spec.detector != "red":
        raise RehearsalRefused(
            f"the rehearsal's detector is the red-blob stand-in only, not {spec.detector!r}"
        )
    try:
        check_seed(SeedSet.PROBE, spec.scenario, spec.seed)  # probe seeds only ([S7])
    except ValueError as exc:
        raise RehearsalRefused(str(exc)) from None
    world = build_world(spec.scenario, spec.seed)
    if world.camera_model != CameraModel():
        raise RehearsalRefused(
            f"the world of {spec.scenario} flies the camera {world.camera_model.mount} / "
            f"{world.camera_model.lens}, and the companion's command line cannot set a camera: "
            "it would steer with the default one"
        )
    return world


def run_rehearsal(spec: RehearsalSpec) -> dict[str, Any]:
    """Fly one rehearsal and write ``rehearsal.json`` in ``spec.out_dir``.

    Raises :class:`RehearsalRefused` before anything starts when it cannot be
    flown as asked. Otherwise it returns the report, whatever happened.
    """
    world = check_world(spec)
    out = spec.out_dir
    recording = out / "flight.jsonl"
    log_path = out / "companiond.log"
    if recording.exists():
        raise RehearsalRefused(
            f"{recording.name} is already in the output directory; the companion never "
            "overwrites a recording"
        )
    serial0, serial1, serial2 = instance_ports(spec.instance)
    check_ports_free(
        udp=(*COMPANION_UDP_PORTS, backend_port(spec.instance)), tcp=(serial0, serial1, serial2)
    )
    sitl_paths = ensure_sitl() if spec.sitl_paths is None else spec.sitl_paths
    out.mkdir(parents=True, exist_ok=True)

    token = new_token()
    clock = board_clock()
    link = LinkConfig()
    model = load_model(spec.vehicle)
    meter = PaceMeter()
    script = Script(
        world,
        approve_settle_ms=MissionConfig().approve_settle_ms,
        camera_latency_ms=math.ceil(world.camera.latency_ms),
    )
    end_reason = "not started"
    pilot: PilotSide | None = None
    operator: Operator | None = None
    page: GroundPage | None = None
    camera_report: dict[str, Any] | None = None
    exit_status: int | None = None
    killed = False
    exited_early = False
    t_end_s = time.monotonic()
    argv: list[str] = []
    proc: subprocess.Popen[bytes] | None = None
    found: list[str] = []

    def scrub_artifact(path: Path) -> None:
        if scrub_token(path, token):
            found.append(path.name)

    with ExitStack() as stack:
        # Scrub after shutdown and log close, even if the run or cleanup raises.
        stack.callback(scrub_artifact, recording)
        stack.callback(scrub_artifact, log_path)
        try:
            sim = Simulator(
                model,
                ReferencePlant(model),
                wind=plant_wind(world.wind, spec.seed),
                physics_hz=spec.physics_hz,
            )
            bridge = SimBridge(
                sim, instance=spec.instance, on_sample=lambda sample: meter.on_step(sample.t)
            )
            stack.callback(bridge.close)
            bridge_stop = threading.Event()
            bridge_thread = threading.Thread(
                target=bridge.serve, args=(bridge_stop,), name="rehearsal-bridge", daemon=True
            )
            bridge_thread.start()
            stack.callback(bridge_thread.join, 5.0)
            stack.callback(bridge_stop.set)

            camera = CameraChild(
                spec.scenario,
                spec.seed,
                spec.camera_fps,
                spec.sensor_step,
                DEFAULT_PORTS[PacketKind.DETECTION],
            )
            stack.callback(camera.kill)
            camera.start()

            sitl = fullsim_sitl(
                sitl_paths,
                instance=spec.instance,
                speedup=1.0,
                extra_params=fullsim_sitl_params(model, spec.physics_hz),
            )
            stack.callback(sitl.stop)
            pilot = PilotSide(
                sitl.start(timeout_s=STARTUP_TIMEOUT_S),
                clock=clock,
                world=world,
                home=Home.parse(DEFAULT_HOME),
                link=link,
            )
            workers = [_Worker("rehearsal-pilot", pilot.step, 0.002)]
            stack.callback(workers[0].stop)
            workers[0].start()
            deadline = time.monotonic() + 30.0
            while pilot.newest_rx_ms is None:
                if workers[0].error is not None:
                    raise workers[0].error
                if time.monotonic() > deadline:
                    raise StartupError("no ATTITUDE / SIM_STATE on SERIAL0 within 30 s")
                time.sleep(0.01)

            # The listeners are bound before the companion starts, so no packet is lost.
            states_rx = UdpReceiver(
                PacketKind.MISSION_STATE, LOOPBACK, DEFAULT_PORTS[PacketKind.MISSION_STATE]
            )
            stack.callback(states_rx.close)
            health_rx = UdpReceiver(
                PacketKind.FC_LINK_HEALTH, LOOPBACK, DEFAULT_PORTS[PacketKind.FC_LINK_HEALTH]
            )
            stack.callback(health_rx.close)
            command_sock = UdpReceiver(PacketKind.ACK, LOOPBACK, 0)
            stack.callback(command_sock.close)
            operator = Operator(
                script,
                token,
                clock=clock,
                pilot=pilot,
                states=states_rx,
                health=health_rx,
                commands=command_sock,
                command_addr=(LOOPBACK, DEFAULT_PORTS[PacketKind.COMMAND]),
            )
            ui_port = free_tcp_port()
            page = GroundPage(ui_port, token)
            argv = companion_argv(fc_port=serial1, recording=recording, ui_port=ui_port)
            log_file = stack.enter_context(open(log_path, "wb"))
            proc = subprocess.Popen(
                argv,
                env=companion_env(token),
                stdout=log_file,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
            )
            stack.callback(stop_child, proc)
            pilot.on_truth = camera.send_truth  # the camera sees the world from here on
            workers.append(_Worker("rehearsal-operator", operator.step, 0.005))
            workers.append(_Worker("rehearsal-ground-page", page.step, UI_POLL_MS / 1000.0))
            for worker in workers[1:]:
                stack.callback(worker.stop)  # before their sockets close
                worker.start()

            end_reason = _wait_for_end(spec, proc, pilot, operator, camera, workers, clock, token)
            t_end_s = time.monotonic()
            # percepd first: a packet to a port the companion has closed is no send error.
            camera_report = camera.stop()
            exited_early = proc.poll() is not None
            exit_status, killed = stop_child(proc)
            for worker in workers[1:]:
                worker.stop()
            operator.step()  # what the companion published last
        except Exception as exc:  # noqa: BLE001 - the report carries it; clean-up follows
            # The text can hold a machine path, so the report gets the type only.
            detail = str(exc).replace(token, _TOKEN_REMOVED)
            print(f"rehearsal error: {type(exc).__name__}: {detail}", file=sys.stderr)
            end_reason = f"error: {type(exc).__name__}"
            t_end_s = time.monotonic()

    if proc is not None and exit_status is None:
        exit_status = proc.returncode  # stopped by the clean-up, after an error
    replay_exact, mismatch = replay_check(recording)
    states = operator.states if operator is not None else []
    t_flight_s = states[0][0] / 1000.0 if states else t_end_s
    log = FlightLog(
        scenario=spec.scenario,
        seed=spec.seed,
        vehicle=model.name,
        end_reason=end_reason,
        states=states,
        truth=pilot.samples if pilot is not None else [],
        truth_rx_board_ms=pilot.rx_board_ms if pilot is not None else [],
        target=world.target,
        target_radius_m=target_radius_m(world),
        camera=camera_report,
        pace=meter.report(t_flight_s, t_end_s),
        replay_exact=replay_exact,
        replay_mismatch=mismatch,
        recording=recording_summary(recording),
        companion_exit=exit_status,
        companion_killed=killed,
        companion_exited_early=exited_early,
        operator={
            "commands": operator.sent if operator is not None else [],
            "acks": [
                {"t_ms": t, "cmd_id": ack.cmd_id, "result": ack.result.value}
                for t, ack in (operator.acks if operator is not None else [])
            ],
            "switch": [
                {"t_ms": t, "position": position}
                for t, position in (operator.switches if operator is not None else [])
            ],
            "send_errors": operator.send_errors if operator is not None else 0,
            "health_packets": operator.health_packets if operator is not None else 0,
            "truth_rerequests": pilot.truth_rerequests if pilot is not None else 0,
        },
        ground_page={
            "polls": page.polls if page is not None else 0,
            "heartbeats": page.heartbeats if page is not None else 0,
            "errors": page.errors if page is not None else 0,
        },
        token_found_in=found,
        # No machine path in the report: the interpreter and the file by name.
        command_line=["python", *argv[1:6], recording.name, *argv[7:]] if argv else [],
        run_versions=versions(),
    )
    report = rehearsal_report(log)
    text = json.dumps(report, indent=1, sort_keys=True, allow_nan=False) + "\n"
    (out / "rehearsal.json").write_text(text, encoding="utf-8")
    return report


def _wait_for_end(
    spec: RehearsalSpec,
    proc: subprocess.Popen[bytes],
    pilot: PilotSide,
    operator: Operator,
    camera: CameraChild,
    workers: Sequence[_Worker],
    clock: Clock,
    token: str,
) -> str:
    """Wait for the landing, a dead child, a stuck launch or the time limit."""
    deadline = time.monotonic() + spec.timeout_s
    while True:
        time.sleep(0.05)
        now = clock()
        if proc.poll() is not None:
            return "companion_exited"
        for worker in workers:
            if worker.error is not None:
                detail = str(worker.error).replace(token, _TOKEN_REMOVED)
                print(
                    f"rehearsal error in {worker.name}: {type(worker.error).__name__}: {detail}",
                    file=sys.stderr,
                )
                return f"error: {type(worker.error).__name__} in {worker.name}"
        if not camera.alive():
            return "camera_exited"
        if pilot.landed(now):
            return END_LANDED
        if operator.stuck is not None:
            return operator.stuck
        newest = pilot.newest_rx_ms
        if newest is not None and now - newest > TRUTH_LOST_MS:
            return "truth_lost"
        if time.monotonic() > deadline:
            return "timeout"


__all__ = [
    "COMPANIOND_CLI_GAPS",
    "DEFAULT_CAMERA_FPS",
    "DEFAULT_INSTANCE",
    "DEFAULT_TIMEOUT_S",
    "PACE_MIN",
    "PACE_WINDOW_S",
    "SUPPORTED_SCENARIOS",
    "CameraSender",
    "ClockAlignment",
    "FlightLog",
    "GroundPage",
    "Operator",
    "PaceMeter",
    "PilotSide",
    "RehearsalRefused",
    "RehearsalSpec",
    "busy_ports",
    "check_ports_free",
    "check_world",
    "companion_argv",
    "companion_env",
    "mission_order_problems",
    "new_token",
    "rehearsal_report",
    "run_rehearsal",
    "scrub_token",
    "stop_child",
]
