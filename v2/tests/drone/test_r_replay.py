"""R series: the companion core and replay (DRONE_CONTRACTS_D0.md §3, [R2]-[R4]).

The fixture ``fixtures/r_touch_trial.jsonl`` is a whole-flight recording of one
scripted touch trial, made by the code path a live companion uses: the real
:class:`CompanionCore` with a real :class:`FcLink`, which writes the
``mavlink`` rx and tx records itself (velocity setpoints included), against a
loopback TCP peer that plays the FC with pymavlink-encoded MAVLink2 frames as
system 1 / component 1. Time is an injected step clock ([C1]); nothing reads
the wall clock. The script: UI polls throughout; prime; the pilot cycles the
mode switch into GUIDED; takeoff telemetry; a confirmed track; a radio approve
after the settle time; the approach; commit; the pass; MISS; RETURN; landing.
It also sends a UI approve that is rejected, an abort with the wrong token,
and one malformed command datagram.

The committed fixture pins replay against an older recording; the fresh
recording made at test time pins the live path against replay. Regenerate the
committed fixture only with a reason:

    SKYWEAVE_REGENERATE_DRONE_FIXTURES=1 uv run pytest -q tests/drone/test_r_replay.py

Expected values are the recording's own output records (or, for [R4], its
logged ``miss:`` event); nothing here re-derives mission or guidance logic.
"""

from __future__ import annotations

import base64
import dataclasses
import hmac
import io
import json
import math
import os
import random
import select
import shutil
import socket
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import Any

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.core import (
    CompanionCore,
    CoreConfig,
    CoreOutput,
    ReplayResult,
    miss_vectors_from_recording,
    recorded_setpoint_keys,
    replay,
    setpoint_key,
)
from skyweave2.drone.fc_link import FcLink
from skyweave2.drone.guidance import GuidanceConfig
from skyweave2.drone.mission import MissionConfig
from skyweave2.drone.packets import (
    AckPacket,
    AckResult,
    Box,
    CommandName,
    CommandPacket,
    DetectionPacket,
    MissionState,
    MissionStatePacket,
    PrimeParams,
    TrackPacket,
    TrackState,
    TrialType,
    canonical_json,
    strict_json_loads,
)
from skyweave2.drone.recording import Record, Recorder, RecordingError, Stream, read_records
from skyweave2.drone.tracker import id_base_from_start
from skyweave2.drone.types import LandedState, VelocityCommand
from skyweave2.drone.vehicle_state import LinkConfig, parse_frames
from tests.drone.fc_attitude import attitude_frame

S = MissionState

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "r_touch_trial.jsonl"
PRE_B_D7_FIXTURE = FIXTURE.with_name("r_pre_b_d7_ground_link.jsonl")
"""A recording in which the old T18 ground-link rule fired. It was made on
commit 65f7522, the last before B-D7, by the U bench (real core, real
recorder, real MAVLink frames, a step clock): prime at 10100 ms (the last
ground heartbeat), the switch into GUIDED, takeoff, then an FC tick every
250 ms and no heartbeat. T18 fired at 15250 ms with ``failsafe:ground_link``.
The current code cannot make this recording again; do not regenerate it."""
PRE_V_D9_FIXTURE = FIXTURE.with_name("r_tracker_pre_v_d9.jsonl")
"""A recording from a core that runs the world-angle tracker, made with the
code of commit 329c369, the last before V-D9 (E2a-5): the first 46 frames of
``_tracker_recording(_tracker_detections(seed=20261121))``. Its
``meta.config.tracker`` has no ``publish_dw`` and its track records carry no
``dw``. The current code cannot make this recording again; do not
regenerate it."""

PRE_B_D11_FIXTURE = FIXTURE.with_name("r_pre_b_d11_refused_arm.jsonl")
"""A recording with a refused arm, made by the code before B-D11 (commit
893e84d) with this file's bench as it was then, plus an arm switch on the FC
peer (the FC refuses the arm while the switch is low): prime at 1300 ms; the
switch into GUIDED 500 ms later; T03 at 2000 ms with one arm request, refused;
the arm switch goes high at 5500 ms, and nothing arms, because that code
asked one time; the pilot's mode switch leaves GUIDED at 7000 ms (T20, T22).
Its ``meta.config.mission`` has no ``launch_arm_window_ms``. The current code
cannot make this recording again; do not regenerate it."""
REGENERATE = os.environ.get("SKYWEAVE_REGENERATE_DRONE_FIXTURES") == "1"

# -- the scripted trial's facts ----------------------------------------------

T0 = 1_000  # board ms at the start of the recording
TICK_MS = 50  # contract §9 tick_hz = 20 (Provisional)
BUNDLE_EVERY = 5  # the fake FC sends its [M2a] telemetry every 5th tick (250 ms)
FC_BOOT_OFFSET_MS = 7_000  # FC time_boot_ms is its own clock ([F2]: stored, not mapped)
TRACK_ID = 1_000_001  # [K4]: id_base = start_t_ms * 1000 for a tracker started at 1000 ms
UI_TOKEN = "ui-fixture-token"  # not a credential; must never reach a recording ([P5c])
WRONG_TOKEN = "wrong-ui-token"
RC_LOW, RC_HIGH = 1000, 2000  # approve channel PWM, inside the [F7] valid range
GUIDED, LOITER, RTL = 4, 5, 6  # ArduCopter custom_mode numbers (fixture facts)
CLIMB_MPS, DESCENT_MPS = 5.0, 5.0  # the fake FC's takeoff and RTL-landing rates

CONFIG = CoreConfig(link=LinkConfig(setpoints_enabled=True))  # gate on: the peer proves SITL
PRIME = PrimeParams(trial_type=TrialType.TOUCH)  # contract §9 prime defaults otherwise
MALFORMED = (
    b'{"v":1,"cmd_id":"ui-0002-bad","token":"' + UI_TOKEN.encode() + b'","command":"launch"}'
)

TRIAL_PATH = [
    "transition:UNPRIMED->PRIMED",
    "transition:PRIMED->LAUNCH",
    "transition:LAUNCH->SEARCH",
    "transition:SEARCH->ACQUIRING",
    "transition:ACQUIRING->ENGAGED",
    "transition:ENGAGED->TOUCH",
    "transition:TOUCH->MISS",
    "transition:MISS->RETURN",
    "transition:RETURN->LAND",
]


class _Clock:
    """The injected board clock ([C1], [F11]); the bench moves it by hand."""

    def __init__(self, t: int) -> None:
        self.t = t

    def __call__(self) -> int:
        return self.t


class _FakeFc:
    """The FC: a loopback TCP peer speaking real MAVLink2 as system 1 /
    component 1, with just enough vehicle behaviour for one trial. It sends
    the SITL proof once ([F1] (b)), ATTITUDE every tick, the [M2a] telemetry
    every 250 ms, and obeys the arm, takeoff, mode, and setpoint frames
    fc_link writes."""

    def __init__(self) -> None:
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(1)
        self.endpoint = f"tcp:127.0.0.1:{self.listener.getsockname()[1]}"
        self.conn: socket.socket | None = None
        self._mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
        self._parser = mavlink2.MAVLink(None)
        self._parser.robust_parsing = True
        self._tx_seen = 0
        self._n = 0
        self.mode = LOITER
        self.armed = False
        self.arm_switch_high = True  # B-D11: while low, the FC refuses the arm
        self.landed = LandedState.ON_GROUND
        self.alt = 0.0
        self.yaw = 0.4
        self.ch8 = RC_LOW
        self._takeoff_alt: float | None = None
        self._rtl_t: int | None = None
        self._setpoint: Any = None  # newest SET_POSITION_TARGET_LOCAL_NED

    def accept(self) -> None:
        self.conn, _ = self.listener.accept()
        self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)  # no Nagle stalls

    def close(self) -> None:
        if self.conn is not None:
            self.conn.close()
        self.listener.close()

    def advance(self, t: int) -> None:
        """One tick of vehicle motion."""
        dt = TICK_MS / 1000.0
        if self.armed and self._takeoff_alt is not None:
            self.landed = LandedState.TAKEOFF
            self.alt = min(self._takeoff_alt, self.alt + CLIMB_MPS * dt)
            if self.alt >= self._takeoff_alt:
                self.landed = LandedState.IN_AIR
                self._takeoff_alt = None
        elif self.armed and self.mode == RTL and self._rtl_t is not None:
            if t - self._rtl_t >= 1_000:  # the return leg, then the descent
                self.landed = LandedState.LANDING
                self.alt = max(0.0, self.alt - DESCENT_MPS * dt)
                if self.alt == 0.0:
                    self.landed = LandedState.ON_GROUND
                    self.armed = False
        elif self.armed and self.mode == GUIDED and self._setpoint is not None:
            self.yaw = math.remainder(self.yaw + self._setpoint.yaw_rate * dt, 2.0 * math.pi)
            self.alt = max(0.0, self.alt - self._setpoint.vz * dt)

    def telemetry(self, link: FcLink, t: int) -> None:
        mav, boot = self._mav, t + FC_BOOT_OFFSET_MS
        msgs: list[Any] = []
        if self._n == 0:
            msgs.append(mav.simstate_encode(0, 0, 0, 0, 0, -9.8, 0, 0, 0, 370000000, -1220000000))
        msgs.append(mav.attitude_encode(boot, 0.01, -0.03, self.yaw, 0.0, 0.0, 0.0))
        if self._n % BUNDLE_EVERY == 0:
            base = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if self.armed:
                base |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
            chans = [1500] * 18
            chans[7] = self.ch8
            alt_mm = round(self.alt * 1000)
            msgs += [
                mav.heartbeat_encode(
                    mavlink2.MAV_TYPE_QUADROTOR,
                    mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base,
                    self.mode,
                    mavlink2.MAV_STATE_ACTIVE,
                ),
                mav.extended_sys_state_encode(0, int(self.landed)),
                mav.global_position_int_encode(
                    boot, 370000000, -1220000000, 10_000 + alt_mm, alt_mm, 0, 0, 0, 0
                ),
                mav.local_position_ned_encode(boot, 0.0, 0.0, -self.alt, 0.0, 0.0, 0.0),
                mav.sys_status_encode(0, 0, 0, 0, 12000, 100, 87, 0, 0, 0, 0, 0, 0),
                mav.rc_channels_encode(boot, 16, *chans, 255),
            ]
        self._n += 1
        assert self.conn is not None
        self.conn.sendall(b"".join(bytes(m.pack(mav)) for m in msgs))
        want = link.rx_frames + len(msgs)
        for _ in range(400):
            fd = link.fileno()
            assert fd is not None
            select.select([fd], [], [], 0.05)
            link.poll()
            if link.rx_frames >= want:
                return
        raise AssertionError("fc_link did not read the FC's frames")

    def react(self, link: FcLink, t: int) -> None:
        """Read every frame fc_link wrote this tick and obey it."""
        assert self.conn is not None
        want = link.tx_frames - self._tx_seen
        frames: list[Any] = []
        while len(frames) < want:
            if not select.select([self.conn], [], [], 2.0)[0]:
                raise AssertionError("fc_link's writes did not reach the FC")
            got = self._parser.parse_buffer(self.conn.recv(65536)) or []
            frames += [m for m in got if m.get_type() != "BAD_DATA"]
        self._tx_seen += len(frames)
        for m in frames:
            kind = m.get_type()
            if kind == "SET_POSITION_TARGET_LOCAL_NED":
                self._setpoint = m
            elif kind == "COMMAND_LONG":
                if m.command == mavlink2.MAV_CMD_COMPONENT_ARM_DISARM and m.param1 == 1:
                    on_stand = self.mode == GUIDED and self.landed is LandedState.ON_GROUND
                    if on_stand and self.arm_switch_high:
                        self.armed = True
                elif m.command == mavlink2.MAV_CMD_NAV_TAKEOFF and self.armed:
                    self._takeoff_alt = float(m.param7)
                elif m.command == mavlink2.MAV_CMD_DO_SET_MODE and self.mode == GUIDED:
                    self.mode = int(m.param2)
                    self._rtl_t = t if self.mode == RTL else None


def _forward(link: FcLink, out: CoreOutput) -> None:
    """What the live process does with a core output: requests, then the setpoint."""
    for req in out.requests:
        link.request(req)
    if out.setpoint is not None:
        link.send_velocity(out.setpoint)


def _ui_command(cmd_id: str, command: CommandName, token: str = UI_TOKEN) -> CommandPacket:
    params = PRIME.to_obj() if command is CommandName.PRIME else None
    return CommandPacket(cmd_id=cmd_id, token=token, command=command, params=params)


def _auth(cmd: CommandPacket) -> bool:
    """The receiver's [P5c] compare; the core only ever sees the result."""
    return hmac.compare_digest(cmd.token.encode("ascii"), UI_TOKEN.encode("ascii"))


class _Script:
    """The humans and the tracker, reacting to what the companion shows."""

    def __init__(self) -> None:
        self.prime_t: int | None = None
        self.search_t: int | None = None
        self.acq_t: int | None = None
        self.eng_t: int | None = None
        self.landed_t: int | None = None
        self.n_trk = 0
        self.k_eng = 0
        self.done = False

    def inputs(self, core: CompanionCore, link: FcLink, t: int) -> None:
        """Inputs that arrive before this tick: UI polls and commands, tracks."""
        state = core.mission.state
        if t % 1_000 == 0:
            _forward(link, core.on_ground_heartbeat(t))  # a UI poll [U6]
        if self.prime_t is None and t >= T0 + 300:
            cmd = _ui_command("ui-0001-prime", CommandName.PRIME)
            _forward(link, core.on_command(cmd, _auth(cmd), t))
            self.prime_t = t
        if self.search_t is None:
            return
        since = t - self.search_t
        if since == 100:
            core.on_malformed_command(MALFORMED, t)  # [P5b]
        elif since == 150:
            cmd = _ui_command("ui-0003-approve", CommandName.APPROVE_ENGAGE)  # rejected_state
            _forward(link, core.on_command(cmd, _auth(cmd), t))
        elif since == 200:
            cmd = _ui_command("ui-0004-abort", CommandName.ABORT, token=WRONG_TOKEN)
            _forward(link, core.on_command(cmd, _auth(cmd), t))  # rejected_auth
        if since >= 300 and state in (S.SEARCH, S.ACQUIRING, S.ENGAGED):
            _forward(link, core.on_track(self._track(t, state), t))

    def _track(self, t: int, state: MissionState | None) -> TrackPacket:
        """One tracker packet: far and steady until ENGAGED, then closing."""
        self.n_trk += 1
        n = self.n_trk
        if state is S.ENGAGED:
            self.k_eng += 1
        k = self.k_eng
        w = 40.0 + 60.0 * k
        return TrackPacket(
            t_cap=t - 20,
            track_id=TRACK_ID,
            state=TrackState.TENTATIVE if n < 3 else TrackState.CONFIRMED,
            u=1010.0 - 2.0 * k,
            v_px=640.0 - 2.5 * k,
            du=-40.0,
            dv=-50.0,
            w=w,
            h=1.2 * w,
            hits=n,
            misses=0,
            age_frames=n,
        )

    def after_tick(self, core: CompanionCore, fc: _FakeFc, t: int) -> None:
        """The pilot, reacting to the state the tick left."""
        state = core.mission.state
        if state is S.PRIMED and self.prime_t is not None and t >= self.prime_t + 500:
            fc.mode = GUIDED  # the pilot moves the switch into GUIDED after priming (E1-D4)
        if state is S.SEARCH and self.search_t is None:
            self.search_t = t
        if state is S.ACQUIRING:
            if self.acq_t is None:
                self.acq_t = t
            elif t >= self.acq_t + 1_100:  # [M8]: past approve_settle_ms
                fc.ch8 = RC_HIGH
        if state is S.ENGAGED and self.eng_t is None:
            self.eng_t = t
        if self.eng_t is not None and t >= self.eng_t + 300:
            fc.ch8 = RC_LOW
        if state is S.LAND and not fc.armed:
            if self.landed_t is None:
                self.landed_t = t
            elif t >= self.landed_t + 500:
                self.done = True


def record_touch_trial(path: Path) -> None:
    """Fly the scripted touch trial through the live path and record it."""
    clock = _Clock(T0)
    fc = _FakeFc()
    rec = Recorder(path)
    link = FcLink(fc.endpoint, clock, CONFIG.link, recorder=rec)
    try:
        core = CompanionCore(CONFIG, vehicle=link.state, recorder=rec, t_start_ms=T0)
        link.connect(timeout_s=2.0)
        fc.accept()
        script = _Script()
        t = T0
        while not script.done:
            if t > T0 + 30_000:
                raise AssertionError(f"the scripted trial stalled in {core.mission.state}")
            clock.t = t
            fc.advance(t)
            fc.telemetry(link, t)
            script.inputs(core, link, t)
            _forward(link, core.on_tick(t))
            link.maybe_health()
            fc.react(link, t)
            script.after_tick(core, fc, t)
            t += TICK_MS
    finally:
        link.close()
        fc.close()
        rec.close()


# -- fixtures -----------------------------------------------------------------


@pytest.fixture(scope="module")
def fresh(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """The trial recorded now, through the live path."""
    path = tmp_path_factory.mktemp("r_replay") / "touch_trial.jsonl"
    record_touch_trial(path)
    if REGENERATE:
        FIXTURE.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, FIXTURE)
    return path


@pytest.fixture(scope="module")
def committed(fresh: Path) -> list[str]:
    """The committed fixture's lines (rewritten first when regenerating)."""
    if not FIXTURE.exists():
        pytest.fail(f"{FIXTURE} is missing; regenerate with SKYWEAVE_REGENERATE_DRONE_FIXTURES=1")
    return FIXTURE.read_text(encoding="ascii").splitlines()


@pytest.fixture(scope="module")
def committed_replay(committed: list[str]) -> ReplayResult:
    return replay(committed)


def _events(result: ReplayResult) -> list[tuple[int, str]]:
    return [(e.t, e.name) for _, pkt in result.recorded_mission_states for e in pkt.events]


def _commit_key(result: ReplayResult) -> tuple[int, int]:
    names = [n for _, n in _events(result) if n.startswith("commit:")]
    assert len(names) == 1
    _, track_id, t_cap = names[0].split(":")
    return int(track_id), int(t_cap)


def _frames(obj: dict[str, Any]) -> list[Any]:
    return parse_frames(base64.b64decode(obj["raw"]))


def _feed(core: CompanionCore, records: Iterable[Record]) -> None:
    """Drive ``core`` with a recording's input records in file order, the way
    the companion received them ([R3]); output records are skipped."""
    for r in records:
        if r.stream is Stream.MAVLINK and r.direction == "rx":
            assert r.raw is not None
            core.on_mavlink_rx(r.raw, r.t_rx)
        elif r.stream is Stream.TRACK:
            assert isinstance(r.packet, TrackPacket)
            core.on_track(r.packet, r.t_rx)
        elif r.stream is Stream.COMMAND:
            assert isinstance(r.packet, CommandPacket) and r.auth_ok is not None
            core.on_command(r.packet, r.auth_ok, r.t_rx)
        elif r.stream is Stream.TICK:
            core.on_tick(r.t_rx)
        elif r.stream is Stream.GROUND_HB:
            core.on_ground_heartbeat(r.t_rx)


def _recorded(buf: io.StringIO, stream: str) -> list[dict[str, Any]]:
    return [o for o in map(json.loads, buf.getvalue().splitlines()) if o["stream"] == stream]


# -- [R3] replay determinism ---------------------------------------------------


def test_r3_live_recording_replays_exactly(fresh: Path) -> None:
    """[R3], [R2], [F10]: a recording made by the live path (the core plus a real
    fc_link writing the mavlink records) replays in a fresh core to the same
    mission_state records, acks (other than rejected_malformed), and setpoint
    sequence (frame, type_mask, velocity, yaw rate at float32)."""
    result = replay(fresh)
    assert result.mismatch() is None
    assert result.recorded_mission_states and result.recorded_acks and result.recorded_setpoints


def test_r3_committed_fixture_replays_exactly(committed_replay: ReplayResult) -> None:
    """[R3]: the committed recording replays exactly under the current code."""
    assert committed_replay.mismatch() is None


def test_r3_b_d7_recording_made_under_the_old_ground_link_rule_does_not_replay() -> None:
    """[R3], [R2], B-D7, B-F41: a recording in which the old T18 rule fired
    (one failsafe:ground_link event) still reads, but it cannot replay,
    because this code never fires that rule. Replay stops with a clear error
    that names B-D7. Discrimination: the same recording cut before the stamp
    at which the old rule fired replays exactly."""
    lines = PRE_B_D7_FIXTURE.read_text(encoding="ascii").splitlines()
    records = list(read_records(lines))
    fired = [
        r.t_rx
        for r in records
        if isinstance(r.packet, MissionStatePacket)
        for e in r.packet.events
        if e.name == "failsafe:ground_link"
    ]
    assert len(fired) == 1
    with pytest.raises(RecordingError, match="B-D7"):
        replay(lines)
    before = [line for line, r in zip(lines, records, strict=True) if r.t_rx < fired[0]]
    cut = replay(before)
    assert cut.mismatch() is None and cut.recorded_mission_states
    assert cut.transitions[-1][3] is S.SEARCH


def test_r3_fixture_covers_the_whole_touch_trial(
    committed: list[str], committed_replay: ReplayResult
) -> None:
    """[R3], [F7], [M9], [M8], [P5c]: the replay check spans every phase of the
    trial. The recording's own mission_state records walk the scripted path
    with commit, miss, pass_done and the [M9] death clear in TOUCH; the radio
    approve is acked accepted under an ``rc:approve:`` id and is never a
    command record (replay re-derives it from the mavlink rx record); the UI
    acks are the scripted accepted prime, rejected_state approve, and
    rejected_auth abort."""
    events = _events(committed_replay)
    names = [n for _, n in events]
    assert [n for n in names if n.startswith("transition:")] == TRIAL_PATH
    assert any(n.startswith("commit:") for n in names)
    assert any(n.startswith("miss:") for n in names)
    assert "pass_done" in names
    touch_t = next(t for t, n in events if n == "transition:ENGAGED->TOUCH")
    miss_t = next(t for t, n in events if n == "transition:TOUCH->MISS")
    assert any(touch_t < t < miss_t and n == f"track_dead:{TRACK_ID}" for t, n in events)
    acks = {ack.cmd_id: ack.result for _, ack in committed_replay.recorded_acks}
    rc_ids = [cmd_id for cmd_id in acks if cmd_id.startswith("rc:approve:")]
    assert len(rc_ids) == 1 and acks[rc_ids[0]] is AckResult.ACCEPTED
    assert acks["ui-0001-prime"] is AckResult.ACCEPTED
    assert acks["ui-0003-approve"] is AckResult.REJECTED_STATE
    assert acks["ui-0004-abort"] is AckResult.REJECTED_AUTH
    commands = [json.loads(line) for line in committed if '"stream":"command"' in line]
    assert {c["pkt"]["cmd_id"] for c in commands} == {
        "ui-0001-prime",
        "ui-0003-approve",
        "ui-0004-abort",
    }


def _prime_record(result: ReplayResult) -> Callable[[dict[str, Any]], bool]:
    return lambda o: o["stream"] == "command" and o["pkt"]["command"] == "prime"


def _commit_track_record(result: ReplayResult) -> Callable[[dict[str, Any]], bool]:
    key = _commit_key(result)
    return lambda o: o["stream"] == "track" and (o["pkt"]["track_id"], o["pkt"]["t_cap"]) == key


def _approve_rc_record(result: ReplayResult) -> Callable[[dict[str, Any]], bool]:
    """The RC_CHANNELS rx record whose receive time the ``rc:approve:<t>`` id names."""
    (cmd_id,) = [a.cmd_id for _, a in result.recorded_acks if a.cmd_id.startswith("rc:")]
    t_sample = int(cmd_id.split(":")[2])

    def is_approve(o: dict[str, Any]) -> bool:
        if o["stream"] != "mavlink" or o["dir"] != "rx" or o["t_rx"] != t_sample:
            return False
        return any(f.get_type() == "RC_CHANNELS" and f.chan8_raw >= RC_HIGH for f in _frames(o))

    return is_approve


def _launch_tick_record(result: ReplayResult) -> Callable[[dict[str, Any]], bool]:
    t_launch = next(t for t, n in _events(result) if n == "transition:PRIMED->LAUNCH")
    return lambda o: o["stream"] == "tick" and o["t_rx"] == t_launch


@pytest.mark.parametrize(
    "select_record",
    [_prime_record, _commit_track_record, _approve_rc_record, _launch_tick_record],
    ids=["command:prime", "track:commit", "mavlink_rx:rc_approve", "tick:launch"],
)
def test_r3_removing_one_input_record_changes_the_output(
    committed: list[str],
    committed_replay: ReplayResult,
    select_record: Callable[[ReplayResult], Callable[[dict[str, Any]], bool]],
) -> None:
    """[R3] discrimination: replay is driven by the input records. Dropping one
    load-bearing input record of each kind (the prime command, the committing
    track packet, the RC frame carrying the radio approve, the tick that
    launched) makes the replay differ from the recorded outputs. A single UI
    poll is not one of the cases: polls are 1 s apart against the 5 s ground
    link timeout, so dropping one rightly changes nothing."""
    pred = select_record(committed_replay)
    hits = [i for i, line in enumerate(committed) if pred(json.loads(line))]
    assert len(hits) == 1
    lines = committed[: hits[0]] + committed[hits[0] + 1 :]
    assert replay(lines).mismatch() is not None


def test_r3_p5b_malformed_ack_is_not_replayed(
    committed: list[str], committed_replay: ReplayResult
) -> None:
    """[R3], [P5b]: the recording holds the receiver's rejected_malformed ack
    (written with no input record); replay skips it, produces no ack for that
    id, and still matches."""
    malformed = [
        json.loads(line)["pkt"]["cmd_id"]
        for line in committed
        if '"stream":"ack"' in line and '"result":"rejected_malformed"' in line
    ]
    assert malformed == ["ui-0002-bad"]
    assert committed_replay.skipped_malformed == 1
    assert all(ack.cmd_id != "ui-0002-bad" for _, ack in committed_replay.acks)
    assert all(ack.cmd_id != "ui-0002-bad" for _, ack in committed_replay.recorded_acks)
    assert committed_replay.mismatch() is None


def test_r3_f5_locked_gate_recording_replays_without_setpoints(
    committed: list[str], committed_replay: ReplayResult
) -> None:
    """[R3], [F5]: the gate setting in meta.config decides whether setpoints
    reach the mavlink log. The same flight recorded with the gate locked (no
    setpoint tx records) replays exactly with no setpoints and the same
    mission states."""
    meta = json.loads(committed[0])
    meta["config"]["link"]["setpoints_enabled"] = False
    meta["config"]["gate"] = "locked"
    lines = [canonical_json(meta).decode("ascii")]
    for line in committed[1:]:
        o = json.loads(line)
        if o["stream"] == "mavlink" and o["dir"] == "tx":
            if any(f.get_type() == "SET_POSITION_TARGET_LOCAL_NED" for f in _frames(o)):
                continue
        lines.append(line)
    result = replay(lines)
    assert result.mismatch() is None
    assert result.setpoints == () and committed_replay.setpoints != ()
    assert result.mission_states == committed_replay.mission_states


def test_r3_f6_replay_setpoint_key_is_what_fc_link_writes() -> None:
    """[R3], [F6], [F10]: replay's key for a setpoint is the one in the tx record
    fc_link itself writes, hard limits included. The command exceeds
    v_xy_hard, v_z_hard and yaw_rate_hard, so a replay that skipped the [F6]
    limits would key it differently (the trial never reaches the limits)."""
    buf = io.StringIO()
    fc = _FakeFc()
    link = FcLink(fc.endpoint, _Clock(T0), CONFIG.link, recorder=Recorder(buf))
    cmd = VelocityCommand(vn=6.0, ve=-8.0, vd=-3.0, yaw_rate=-4.0)
    try:
        link.connect(timeout_s=2.0)
        fc.accept()
        fc.telemetry(link, T0)  # carries the SITL proof
        assert link.send_velocity(cmd)
    finally:
        link.close()
        fc.close()
    keys = [
        key
        for r in read_records(buf.getvalue().splitlines())
        if r.stream is Stream.MAVLINK and r.direction == "tx" and r.raw is not None
        for key in recorded_setpoint_keys(r.raw)
    ]
    unlimited = LinkConfig(v_xy_hard=1e3, v_z_hard=1e3, yaw_rate_hard=1e3)
    assert keys == [setpoint_key(cmd, CONFIG.link)]
    assert keys[0] != setpoint_key(cmd, unlimited)


# -- CC-1: a radio approve is a CMD input at its sample's stamp ([F7], [M8]) -----


def _rc_channels(t: int, ch8: int) -> bytes:
    """One real MAVLink2 RC_CHANNELS frame from the FC (system 1 / component 1)
    with the approve channel ([F7], RC 8) at ``ch8``."""
    mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
    chans = [1500] * 18
    chans[7] = ch8
    return bytes(mav.rc_channels_encode(t + FC_BOOT_OFFSET_MS, 16, *chans, 255).pack(mav))


@pytest.mark.parametrize(
    ("offset_ms", "result", "state"),
    [(-5, AckResult.REJECTED_STATE, S.ACQUIRING), (0, AckResult.ACCEPTED, S.ENGAGED)],
    ids=["settle-5ms:rejected_state", "settle:accepted"],
)
def test_cc1_f7_m8_radio_approve_judged_at_its_sample_stamp(
    committed: list[str],
    committed_replay: ReplayResult,
    offset_ms: int,
    result: AckResult,
    state: MissionState,
) -> None:
    """CC-1, [F7], [M8], [M2], [R2], [R3]: a radio approve is its own CMD input
    stamped with its RC_CHANNELS sample's t_rx, so [M8] settles at the sample,
    not at the next tick. The committed flight is fed to a fresh core up to
    ACQUIRING; a low then a high RC sample arrive, the high one at
    ``approve_settle_ms`` + offset after T05, and the next input is a tick past
    the settle boundary. 5 ms short of it: ``rc:approve:<t>`` is acked
    rejected_state at the sample stamp and the state stays ACQUIRING; exactly
    at it: accepted, with T07 at the sample stamp. Replay of what the core
    recorded reproduces its mission states and acks (the approve drains at the
    same input in both)."""
    t05 = next(t for t, n in _events(committed_replay) if n == "transition:SEARCH->ACQUIRING")
    settle = committed_replay.config.mission.approve_settle_ms
    t_low, t_high, t_tick = t05 + settle - 20, t05 + settle + offset_ms, t05 + settle + 45
    buf = io.StringIO()
    core = CompanionCore(committed_replay.config, recorder=Recorder(buf), t_start_ms=T0)
    _feed(core, (r for r in read_records(committed) if r.t_rx < t_low))
    assert core.mission.state is S.ACQUIRING and core.mission.candidate_id == TRACK_ID
    core.on_mavlink_rx(_rc_channels(t_low, RC_LOW), t_low)
    core.on_mavlink_rx(_rc_channels(t_high, RC_HIGH), t_high)
    out = core.on_tick(t_tick)
    ack = AckPacket(cmd_id=f"rc:approve:{t_high}", result=result)
    assert out.rc_acks == ((t_high, ack),) and out.acks == ()
    rc_records = [o for o in _recorded(buf, "ack") if o["pkt"]["cmd_id"].startswith("rc:")]
    assert [(o["t_rx"], o["pkt"]["result"]) for o in rc_records] == [(t_high, result.value)]
    assert core.mission.state is state
    t07 = [(t, src, dst) for t, tid, src, dst, _ in core.mission.transition_log if tid == "T07"]
    if result is AckResult.ACCEPTED:
        assert t07 == [(t_high, S.ACQUIRING, S.ENGAGED)]
        names = [(e.t, e.name) for pkt in out.mission_states for e in pkt.events]
        assert (t_high, "transition:ACQUIRING->ENGAGED") in names
    else:
        assert t07 == []
    replayed = replay(buf.getvalue().splitlines())
    assert replayed.acks == replayed.recorded_acks
    assert replayed.mission_states == replayed.recorded_mission_states


# -- E1-D12: an approve that names its track is recorded and replayed -----------


def test_r3_e1_d12_approve_track_id_is_recorded_and_drives_replay(
    committed: list[str], committed_replay: ReplayResult
) -> None:
    """[R3], [R2], [M8], [P5] approve params, E1-D12: the committed flight is
    fed to a fresh core up to the settle time in ACQUIRING. Two UI approves
    follow: one naming another track (rejected_state), one naming the
    candidate (accepted, T07). Their command records keep ``params.track_id``
    and no token, and replay of what the core recorded reproduces its acks
    and mission states. Discrimination: with the accepted approve's recorded
    ``track_id`` changed to the other track, replay no longer matches, so
    replay judges the approve by the id in the record."""
    t05 = next(t for t, n in _events(committed_replay) if n == "transition:SEARCH->ACQUIRING")
    t_cmd = t05 + committed_replay.config.mission.approve_settle_ms
    buf = io.StringIO()
    core = CompanionCore(committed_replay.config, recorder=Recorder(buf), t_start_ms=T0)
    _feed(core, (r for r in read_records(committed) if r.t_rx < t_cmd))
    assert core.mission.state is S.ACQUIRING and core.mission.candidate_id == TRACK_ID
    other = TRACK_ID + 1
    results = []
    for i, track_id in enumerate((other, TRACK_ID)):
        cmd = CommandPacket(
            cmd_id=f"ui-d12-{i}",
            token=UI_TOKEN,
            command=CommandName.APPROVE_ENGAGE,
            params={"track_id": track_id},
        )
        results.append(core.on_command(cmd, _auth(cmd), t_cmd + i).acks[0].result)
    assert results == [AckResult.REJECTED_STATE, AckResult.ACCEPTED]
    assert core.mission.state is S.ENGAGED and core.mission.engaged_track_id == TRACK_ID

    named = [o for o in _recorded(buf, "command") if o["pkt"]["cmd_id"].startswith("ui-d12-")]
    assert [o["pkt"]["params"] for o in named] == [{"track_id": other}, {"track_id": TRACK_ID}]
    assert all("token" not in o["pkt"] and o["auth_ok"] is True for o in named)
    lines = buf.getvalue().splitlines()
    replayed = replay(lines)
    assert replayed.acks == replayed.recorded_acks
    assert replayed.mission_states == replayed.recorded_mission_states
    assert (t_cmd + 1, AckPacket(cmd_id="ui-d12-1", result=AckResult.ACCEPTED)) in replayed.acks

    changed = []
    for line in lines:
        o = json.loads(line)
        if o["stream"] == "command" and o["pkt"]["cmd_id"] == "ui-d12-1":
            o["pkt"]["params"]["track_id"] = other
            line = canonical_json(o).decode("ascii")
        changed.append(line)
    assert changed != lines
    rerun = replay(changed)
    assert rerun.acks != rerun.recorded_acks
    assert (t_cmd + 1, AckPacket(cmd_id="ui-d12-1", result=AckResult.REJECTED_STATE)) in rerun.acks


# -- [P5c] / [R2] the token -----------------------------------------------------


def _keys(obj: Any) -> list[str]:
    """Every object key at any depth."""
    out: list[str] = []
    if isinstance(obj, dict):
        for key, val in obj.items():
            out.append(key)
            out += _keys(val)
    elif isinstance(obj, list):
        for val in obj:
            out += _keys(val)
    return out


def test_p5c_r2_token_never_recorded(fresh: Path, committed: list[str]) -> None:
    """[P5c], [R2]: neither the UI token nor a wrong one appears anywhere in a
    recording (the malformed datagram carried the token too); no record has a
    token field, and meta.config names none."""
    for text in (fresh.read_text(encoding="ascii"), "\n".join(committed)):
        assert UI_TOKEN not in text and WRONG_TOKEN not in text
        objs = [json.loads(line) for line in text.splitlines()]
        assert all("token" not in k.lower() for o in objs for k in _keys(o))


# -- [R4] miss vector offline ----------------------------------------------------


def test_r4_offline_miss_vector_equals_logged(
    committed: list[str], committed_replay: ReplayResult
) -> None:
    """[R4], [G6]: the miss vector recomputed from the recording alone (the
    committing track record, the accepted prime's target_width_m, the camera in
    meta.config) equals the logged ``miss:`` event within its %.3f rounding."""
    misses = miss_vectors_from_recording(committed)
    assert len(misses) == 1
    m = misses[0]
    assert (m.track_id, m.t_cap) == _commit_key(committed_replay)
    assert m.target_width_m == PRIME.target_width_m
    assert m.logged_m is not None
    got = (*m.vector.miss_m, m.vector.z_m)
    assert all(abs(a - b) <= 0.0005 + 1e-9 for a, b in zip(got, m.logged_m, strict=True))
    assert any(abs(v) > 0.001 for v in m.logged_m[:2])  # a real offset, not 0 == 0


def test_cc2_r4_p5a_retry_of_an_older_prime_does_not_replace_the_trial(
    committed: list[str], committed_replay: ReplayResult
) -> None:
    """CC-2, [R4], [P5a], T02: a true retry of an older prime is acked
    ``accepted`` again but executes nothing, so it is not the trial in force.
    The committed flight is fed to a fresh core with a recorder; right after
    prime A it gets prime B with a different ``target_width_m`` (accepted, T02),
    then A re-sent with the same id and body (the page's retry path); the
    flight then runs on to its commit. The offline miss vector uses B's width
    and equals the logged ``miss:`` event within its %.3f rounding."""
    records = list(read_records(committed))
    i_a = next(i for i, r in enumerate(records) if r.stream is Stream.COMMAND)
    prime_a = records[i_a]
    assert isinstance(prime_a.packet, CommandPacket)
    assert prime_a.packet.command is CommandName.PRIME and prime_a.auth_ok is True
    width_b = 2.0 * PRIME.target_width_m
    prime_b = CommandPacket(
        cmd_id="ui-0005-prime-b",
        token=UI_TOKEN,
        command=CommandName.PRIME,
        params=dataclasses.replace(PRIME, target_width_m=width_b).to_obj(),
    )
    buf = io.StringIO()
    core = CompanionCore(committed_replay.config, recorder=Recorder(buf), t_start_ms=T0)
    _feed(core, records[: i_a + 1])
    t = prime_a.t_rx
    out_b = core.on_command(prime_b, True, t)
    out_retry = core.on_command(prime_a.packet, True, t)  # same id, same body
    _feed(core, records[i_a + 1 :])
    assert [a.result for a in (*out_b.acks, *out_retry.acks)] == [AckResult.ACCEPTED] * 2
    assert out_retry.acks[0].cmd_id == prime_a.packet.cmd_id
    tids = [tid for _, tid, _, _, _ in core.mission.transition_log]
    assert tids[:2] == ["T01", "T02"] and tids.count("T02") == 1  # the retry executed nothing
    misses = miss_vectors_from_recording(buf.getvalue().splitlines())
    assert len(misses) == 1
    m = misses[0]
    assert m.target_width_m == width_b
    assert m.logged_m is not None
    got = (*m.vector.miss_m, m.vector.z_m)
    assert all(abs(a - b) <= 0.0005 + 1e-9 for a, b in zip(got, m.logged_m, strict=True))
    (original,) = miss_vectors_from_recording(committed)  # flown on A's width
    assert original.logged_m is not None and abs(m.logged_m[2] - original.logged_m[2]) > 0.01


# -- [R2] meta.config -------------------------------------------------------------


def test_r2_core_config_round_trips_and_refuses_strays() -> None:
    """[R2], [P5c]: meta.config carries mission, guidance, camera, link, law,
    coast_cap, track_timeout_ms and the gate setting and reads back equal; an
    unknown key (a token among them) or a top-level copy that disagrees with
    the nested value is refused."""
    config = CoreConfig(
        mission=MissionConfig(coast_cap=7, track_timeout_ms=400),
        guidance=GuidanceConfig(Kp=0.6),
        link=LinkConfig(setpoints_enabled=True),
    )
    obj = config.to_obj()
    assert (obj["coast_cap"], obj["track_timeout_ms"], obj["gate"]) == (7, 400, "enabled")
    assert CoreConfig.from_obj(strict_json_loads(canonical_json(obj).decode("ascii"))) == config
    for stray in ({"token": "x"}, {"coast_cap": 20}, {"gate": "locked"}):
        with pytest.raises(ValueError):
            CoreConfig.from_obj({**obj, **stray})


def test_m2_core_input_stamps_must_not_decrease() -> None:
    """[M2], [R3]: the core's now is the input stamp and the file order is the
    input order, so an input stamped before the previous one is refused."""
    core = CompanionCore(CoreConfig())
    core.on_tick(100)
    core.on_ground_heartbeat(100)  # equal stamps are fine
    with pytest.raises(ValueError):
        core.on_tick(99)


# -- B-D11: the arm is requested again in LAUNCH ([M12]) ----------------------------

ARM_SWITCH_HIGH_AFTER_MS = 3_200  # the pilot's last launch step, after the T03 stamp
ARM_EVENT = "fc_request:ARM_AND_TAKEOFF"


def record_arm_switch_trial(path: Path) -> int:
    """A launch with the arm switch as its last step, through the live path
    (the real core, a real FcLink, the FC peer). The peer's arm switch is low
    at the prime and when the pilot moves the mode switch into GUIDED, so the
    FC refuses each arm frame. The switch goes high ARM_SWITCH_HIGH_AFTER_MS
    after T03. Once the mission is in SEARCH the pilot moves the mode switch
    to RTL (T20) and the vehicle lands. Returns the T03 stamp."""
    clock = _Clock(T0)
    fc = _FakeFc()
    fc.arm_switch_high = False
    rec = Recorder(path)
    link = FcLink(fc.endpoint, clock, CONFIG.link, recorder=rec)
    try:
        core = CompanionCore(CONFIG, vehicle=link.state, recorder=rec, t_start_ms=T0)
        link.connect(timeout_s=2.0)
        fc.accept()
        t = T0
        launch_t: int | None = None
        end_t: int | None = None
        while end_t is None or t < end_t:
            if t > T0 + 30_000:
                raise AssertionError(f"the scripted launch stalled in {core.mission.state}")
            clock.t = t
            fc.advance(t)
            fc.telemetry(link, t)
            if t % 1_000 == 0:
                _forward(link, core.on_ground_heartbeat(t))
            if t == T0 + 300:
                cmd = _ui_command("ui-0001-prime", CommandName.PRIME)
                _forward(link, core.on_command(cmd, _auth(cmd), t))
            _forward(link, core.on_tick(t))
            link.maybe_health()
            fc.react(link, t)
            state = core.mission.state
            if state is S.PRIMED and t >= T0 + 800:
                fc.mode = GUIDED  # the mode switch, after the prime (E1-D4)
            if state is S.LAUNCH and launch_t is None:
                launch_t = t
            if launch_t is not None and t >= launch_t + ARM_SWITCH_HIGH_AFTER_MS:
                fc.arm_switch_high = True
            if state is S.SEARCH and fc.mode == GUIDED:
                fc.mode, fc._rtl_t = RTL, t  # the pilot's hard abort ends the flight
            if state is S.LAND and not fc.armed and end_t is None:
                end_t = t + 500
            t += TICK_MS
    finally:
        link.close()
        fc.close()
        rec.close()
    assert launch_t is not None
    return launch_t


def _with_mission_config(lines: list[str], change: Callable[[dict[str, Any]], None]) -> list[str]:
    """The recording with its ``meta.config.mission`` object changed in place."""
    meta = json.loads(lines[0])
    change(meta["config"]["mission"])
    return [canonical_json(meta).decode("ascii"), *lines[1:]]


def _arm_frames(lines: list[str]) -> list[int]:
    """Stamps of the arm frames fc_link wrote (``mavlink`` tx records)."""
    out: list[int] = []
    for o in map(json.loads, lines):
        if o["stream"] == "mavlink" and o["dir"] == "tx":
            out += [
                o["t_rx"]
                for f in _frames(o)
                if f.get_type() == "COMMAND_LONG"
                and f.command == mavlink2.MAV_CMD_COMPONENT_ARM_DISARM
            ]
    return out


def test_r3_b_d11_arm_refused_then_accepted_launches_and_replays(tmp_path: Path) -> None:
    """[M12], [R3], [R2], B-D11: the launch order "prime, mode switch into
    GUIDED, arm switch high" through the live path. The FC peer refuses every
    arm frame until its arm switch goes high 3200 ms after T03. The recording
    shows one request per exit_retry_ms from the T03 stamp, each one an arm
    frame on the link; the first request after the switch went high arms the
    vehicle, and no request follows it. The mission reaches SEARCH. The
    recording carries launch_arm_window_ms and replays exactly. Replayed with
    the key at 0 (the rule before B-D11) it does not match: the key drives
    replay."""
    path = tmp_path / "arm_switch_last.jsonl"
    launch_t = record_arm_switch_trial(path)
    lines = path.read_text(encoding="ascii").splitlines()
    result = replay(lines)
    assert result.mismatch() is None
    mission = result.config.mission
    assert mission.launch_arm_window_ms == MissionConfig().launch_arm_window_ms > 0
    events = _events(result)
    asks = [t for t, n in events if n == ARM_EVENT]
    high_t = launch_t + ARM_SWITCH_HIGH_AFTER_MS
    n_refused = -(-ARM_SWITCH_HIGH_AFTER_MS // mission.exit_retry_ms)  # asks before the switch
    assert asks == [launch_t + k * mission.exit_retry_ms for k in range(n_refused + 1)]
    assert asks[-2] < high_t <= asks[-1]
    assert _arm_frames(lines) == asks
    names = [n for _, n in events]
    assert [n for n in names if n.startswith("transition:")][:3] == TRIAL_PATH[:3]
    assert "launch_arm:expired" not in names
    search_t = next(t for t, n in events if n == "transition:LAUNCH->SEARCH")
    assert search_t > asks[-1]

    def old_rule(mission_obj: dict[str, Any]) -> None:
        mission_obj["launch_arm_window_ms"] = 0

    assert (replay(_with_mission_config(lines, old_rule)).mismatch() or "").startswith(
        "mission_state"
    )


def test_r3_b_d11_recording_made_before_b_d11_with_a_refused_arm_replays_exactly(
    committed: list[str], committed_replay: ReplayResult
) -> None:
    """[R3], [R2], B-D11, finding B-F62 (the B-F1 precedent, not the B-F41
    refusal): a recording made before B-D11 has no launch_arm_window_ms in
    meta.config.mission and reads as 0, the rule that code had. So the
    committed recording in which the arm was refused replays exactly: 5000 ms
    in LAUNCH, disarmed, on one request and one arm frame. Read with the
    present default window instead, replay asks again and does not match:
    the absent key must not read as the new default. The committed touch
    trial has no key either and replays (its own test above)."""
    lines = PRE_B_D11_FIXTURE.read_text(encoding="ascii").splitlines()
    assert "launch_arm_window_ms" not in json.loads(lines[0])["config"]["mission"]
    result = replay(lines)
    assert result.mismatch() is None
    assert result.config.mission.launch_arm_window_ms == 0
    events = _events(result)
    launch_t = next(t for t, n in events if n == "transition:PRIMED->LAUNCH")
    abort_t = next(t for t, n in events if n == "transition:LAUNCH->ABORT")
    assert abort_t - launch_t >= 5 * result.config.mission.exit_retry_ms
    assert [t for t, n in events if n == ARM_EVENT] == [launch_t] == _arm_frames(lines)
    assert [row[1] for row in result.transitions] == ["T01", "T03", "T20", "T22"]

    def new_default(mission_obj: dict[str, Any]) -> None:
        mission_obj["launch_arm_window_ms"] = MissionConfig().launch_arm_window_ms

    assert (replay(_with_mission_config(lines, new_default)).mismatch() or "").startswith(
        "mission_state"
    )
    assert "launch_arm_window_ms" not in json.loads(committed[0])["config"]["mission"]
    assert committed_replay.config.mission.launch_arm_window_ms == 0


# -- E2-D5: the tracker inside the companion core ----------------------------------

TRACKER_T0 = 5_000  # board ms when the tracker-in-core recording starts
FRAME_MS = 33


def _tracker_detections(seed: int) -> list[DetectionPacket]:
    """Seeded frames for one recording: target A crosses the frame with noise;
    target B is seen, drops out long enough to die ([P2a], coast_cap 5), and
    returns as a new track; a false box flickers (tentative deletions); one
    frame repeats an old t_cap (dropped as stale)."""
    rng = random.Random(seed)
    dets = []
    for i in range(90):
        boxes = [Box(x=300.0 + 6.0 * i + rng.gauss(0.0, 1.5), y=400.0, w=60.0, h=45.0, conf=0.9)]
        if not 20 <= i < 40:
            x_b = 1200.0 - 3.0 * i + rng.gauss(0.0, 1.5)
            boxes.append(Box(x=x_b, y=700.0 + rng.gauss(0.0, 1.0), w=50.0, h=50.0, conf=0.8))
        if rng.random() < 0.15:
            x_f, y_f = rng.uniform(0.0, 1800.0), rng.uniform(0.0, 1100.0)
            boxes.append(Box(x=x_f, y=y_f, w=20.0, h=20.0, conf=0.3))
        dets.append(
            DetectionPacket(t_cap=TRACKER_T0 + FRAME_MS * i, frame_seq=i, boxes=tuple(boxes))
        )
    dets.insert(50, dataclasses.replace(dets[48], frame_seq=999))  # [P1]: stale t_cap
    return dets


def _tracker_recording(
    dets: list[DetectionPacket], fc_silent: tuple[int, int] | None = None
) -> list[str]:
    """A core that runs the tracker, fed the frames (each 10 ms after capture),
    the FC's ATTITUDE every 20 ms (a slow yaw and a small pitch, so the
    tracker really de-rotates, V-D10) and a tick every 50 ms, recorded. The FC
    sends no ATTITUDE in the board-ms window ``fc_silent`` (start, end)."""
    buf = io.StringIO()
    config = CoreConfig(mission=MissionConfig(coast_cap=5)).with_tracker(TRACKER_T0)
    core = CompanionCore(config, recorder=Recorder(buf), t_start_ms=TRACKER_T0)
    t_tick = t_att = last = TRACKER_T0
    for det in dets:
        t = max(det.t_cap + 10, last)  # the stale frame arrives in order
        while t_att <= t:
            s = (t_att - TRACKER_T0) / 1000.0
            rpy = (0.0, 0.02 * math.sin(2.0 * s), 0.05 * s)
            if fc_silent is None or not fc_silent[0] <= t_att < fc_silent[1]:
                core.on_mavlink_rx(attitude_frame(t_att, rpy), t_att)
            t_att += 20
        while t_tick <= t:
            core.on_tick(t_tick)
            t_tick += 50
        core.on_detection(det, t)
        last = t
    return buf.getvalue().splitlines()


def test_r3_e2d5_replay_reruns_the_tracker_and_matches_every_track_record() -> None:
    """[R3], E2-D5, [K1]-[K4], [P2a]: a recording made by a core that runs the
    tracker replays from its detection records to the same track records, every
    field and stamp, through births, confirmations, coasting, a death, a re-birth
    under a new id, tentative deletions, and a stale frame. Moving one box by a
    tenth of a pixel, or losing one track record, shows up as a track mismatch."""
    lines = _tracker_recording(_tracker_detections(seed=20261121))
    result = replay(lines)
    assert result.mismatch() is None
    recorded = [p for _, p in result.recorded_tracks]
    assert len({p.track_id for p in recorded}) >= 3  # A, B, and B again after its death
    assert any(p.state is TrackState.COASTING and p.misses > 5 for p in recorded)  # a death

    idx = next(
        i for i, ln in enumerate(lines) if '"stream":"detection"' in ln and '"frame_seq":60' in ln
    )
    obj = json.loads(lines[idx])
    obj["pkt"]["boxes"][0]["x"] += 0.1
    moved = lines[:idx] + [canonical_json(obj).decode("ascii")] + lines[idx + 1 :]
    assert (replay(moved).mismatch() or "").startswith("track #")

    first_track = next(i for i, ln in enumerate(lines) if '"stream":"track"' in ln)
    assert (replay(lines[:first_track] + lines[first_track + 1 :]).mismatch() or "").startswith(
        "track"
    )


def _with_tracker_config(lines: list[str], change: Callable[[dict[str, Any]], None]) -> list[str]:
    """The recording with its ``meta.config.tracker`` object changed in place."""
    meta = json.loads(lines[0])
    change(meta["config"]["tracker"])
    return [canonical_json(meta).decode("ascii"), *lines[1:]]


def test_r3_e2a4d1_frames_dropped_for_a_held_attitude_replay_exactly() -> None:
    """[R3], [R2], [K1], E2a4-D1: the hold rule reads only what the recording
    carries (each frame's t_cap, the ATTITUDE receive times, and
    attitude_hold_max_ms in meta.config.tracker), so replay drops the same
    frames. The FC is silent from 600 to 700 ms into the run; its last sample
    before that is at 580. The frames captured at 627 and 660 arrive on that
    sample held 47 and 80 ms: they are recorded as detections and have no
    track record. Every other frame has one. Replay matches every track
    record. Replayed with a limit of 100 in meta.config, the two frames are
    tracked, which shows up as a track mismatch: the key drives replay."""
    dets = _tracker_detections(seed=20261128)
    lines = _tracker_recording(dets, fc_silent=(TRACKER_T0 + 600, TRACKER_T0 + 700))
    result = replay(lines)
    assert result.mismatch() is None
    assert result.config.tracker is not None and result.config.tracker.attitude_hold_max_ms == 30
    tracked = {p.t_cap for _, p in result.recorded_tracks}
    assert [d.t_cap for d in dets if d.t_cap not in tracked] == [
        TRACKER_T0 + 627,
        TRACKER_T0 + 660,
    ]

    def lift(tracker: dict[str, Any]) -> None:
        tracker["attitude_hold_max_ms"] = 100

    assert (replay(_with_tracker_config(lines, lift)).mismatch() or "").startswith("track")


def test_r2_e2a4f18_recording_without_attitude_hold_max_ms_does_not_read() -> None:
    """[R2], [R3], finding E2a4-F18 (the E2a4-F11 rule): every tracker key is
    required in meta.config.tracker. A recording made before E2a4-D1 has no
    attitude_hold_max_ms; replay refuses it with an error that names the
    key, and never guesses a limit."""
    lines = _tracker_recording(_tracker_detections(seed=20261128)[:5])
    old = _with_tracker_config(lines, lambda tracker: tracker.pop("attitude_hold_max_ms"))
    with pytest.raises(RecordingError, match="attitude_hold_max_ms"):
        replay(old)


def test_r3_vd9_recording_made_before_dw_replays_to_its_own_track_records() -> None:
    """[R3], [R2], [P2c], V-D9 (finding E2a5-F6): a recording made with the
    world-angle tracker before the width rate existed still reads and still
    replays exactly. The committed fixture was recorded by the code of commit
    329c369. Its tracker object has no publish_dw; it reads as false. Replay
    re-runs the tracker from the detection records and reproduces every track
    record, none of which carries dw, through a confirmation, a death and a
    new id. Discrimination: the same recording with publish_dw true in its
    meta line no longer replays (the tracker then adds dw to every packet),
    so the key drives replay."""
    lines = PRE_V_D9_FIXTURE.read_text(encoding="ascii").splitlines()
    assert "publish_dw" not in json.loads(lines[0])["config"]["tracker"]
    result = replay(lines)
    assert result.config.tracker is not None and result.config.tracker.publish_dw is False
    assert result.mismatch() is None
    recorded = [p for _, p in result.recorded_tracks]
    assert len(recorded) == 90 and all(p.dw is None and p.los is not None for p in recorded)
    assert len({p.track_id for p in recorded}) >= 3
    assert any(p.state is TrackState.COASTING and p.misses > 5 for p in recorded)  # a death

    def publish(tracker: dict[str, Any]) -> None:
        tracker["publish_dw"] = True

    assert (replay(_with_tracker_config(lines, publish)).mismatch() or "").startswith("track #0:")


def test_r3_vd9_new_recording_carries_dw_and_replay_compares_it() -> None:
    """[R3], [R2], [P2c], V-D9: a recording made now has publish_dw true in
    meta.config.tracker and dw on every track record, and it replays
    exactly. The R series frames with every box 1 % wider per frame, so the
    width rates are not all zero. Replay compares the field: with one
    recorded dw moved by 1e-6 px/s, replay reports a track mismatch at that
    record."""
    dets = [
        dataclasses.replace(
            det,
            boxes=tuple(dataclasses.replace(b, w=b.w * (1.0 + 0.01 * i)) for b in det.boxes),
        )
        for i, det in enumerate(_tracker_detections(seed=20261121))
    ]
    lines = _tracker_recording(dets)
    assert json.loads(lines[0])["config"]["tracker"]["publish_dw"] is True
    result = replay(lines)
    assert result.mismatch() is None
    recorded = [p for _, p in result.recorded_tracks]
    assert recorded and all(p.dw is not None for p in recorded)
    assert sum(1 for p in recorded if abs(p.dw) > 1.0) > len(recorded) // 2

    track_lines = [i for i, ln in enumerate(lines) if '"stream":"track"' in ln]
    idx = track_lines[40]
    obj = json.loads(lines[idx])
    obj["pkt"]["dw"] += 1e-6
    moved = lines[:idx] + [canonical_json(obj).decode("ascii")] + lines[idx + 1 :]
    assert (replay(moved).mismatch() or "").startswith("track #40:")


def test_r2_e2d5_tracker_config_rides_in_meta_and_shares_coast_cap() -> None:
    """[R2], [P2a], [K4], E2-D5: meta.config carries the tracker the core ran,
    with the id_base of its start, and reads back equal; a tracker whose
    coast_cap differs from the mission's is refused, here and in meta.config;
    a config without the tracker key is a core fed track packets."""
    config = CoreConfig(mission=MissionConfig(coast_cap=7)).with_tracker(4_000)
    assert config.tracker is not None and config.tracker.id_base == id_base_from_start(4_000)
    obj = config.to_obj()
    assert CoreConfig.from_obj(strict_json_loads(canonical_json(obj).decode("ascii"))) == config
    assert CoreConfig.from_obj(CoreConfig().to_obj()).tracker is None
    with pytest.raises(ValueError):
        dataclasses.replace(config, tracker=dataclasses.replace(config.tracker, coast_cap=8))
    with pytest.raises(ValueError):
        CoreConfig.from_obj({**obj, "tracker": {**obj["tracker"], "coast_cap": 8}})
    with pytest.raises(ValueError):
        CoreConfig.from_obj({**obj, "tracker": {**obj["tracker"], "token": "x"}})


def test_c10_e2d5_a_core_takes_one_route_detections_or_tracks() -> None:
    """[C10], [R3], E2-D5: a core that runs the tracker refuses outside track
    packets, and a core without one refuses detections, so a recording holds
    one route and replay follows it."""
    det = DetectionPacket(
        t_cap=1_000, frame_seq=0, boxes=(Box(x=10.0, y=10.0, w=8.0, h=8.0, conf=1.0),)
    )
    trk = CompanionCore(CoreConfig().with_tracker(1_000))
    trk.on_mavlink_rx(attitude_frame(1_000), 1_000)  # V-D10: the attitude at t_cap
    (pkt,) = trk.on_detection(det, 1_010).tracks
    with pytest.raises(ValueError):
        trk.on_track(pkt, 1_020)
    with pytest.raises(ValueError):
        CompanionCore(CoreConfig()).on_detection(det, 1_010)
