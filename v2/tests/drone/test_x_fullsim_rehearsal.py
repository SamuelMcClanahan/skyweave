"""[X17] the process rehearsal, Provisional (fullsim/README.md; contract [C1], [C8],
[C10], [P5], [F1]).

Fast tier: the parts of ``fullsim.rehearsal`` that need no SITL, each driven
through the real code on the loopback: the companion's own argument parser,
the frozen packet codec, the harness's ``Script``, percepd's pipeline and UDP
sender. Slow tier: one rehearsal with the real ``companiond`` process on the
pinned SITL.
"""

from __future__ import annotations

import json
import math
import re
import select
import signal
import socket
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

import skyweave2.drone.fullsim.rehearsal as rehearsal
from skyweave2.drone.camera import CameraModel
from skyweave2.drone.companiond import UI_ENV_VAR, config_from_args
from skyweave2.drone.fc_link import check_endpoint
from skyweave2.drone.fullsim.rehearsal import (
    PACE_MIN,
    CameraSender,
    ClockAlignment,
    FlightLog,
    Operator,
    PaceMeter,
    PilotSide,
    RehearsalRefused,
    RehearsalSpec,
    busy_ports,
    check_ports_free,
    check_world,
    companion_argv,
    companion_env,
    new_token,
    rehearsal_report,
    run_rehearsal,
    scrub_token,
    stop_child,
)
from skyweave2.drone.harness.camera_sim import Pose
from skyweave2.drone.harness.scenarios import (
    HUMAN_REACTION_MS,
    READY_MARGIN_MS,
    S5_ABORT_AFTER_COMMIT_MS,
    SWITCH_DELAY_MS,
    SWITCH_PWM,
    Script,
    SwitchPosition,
    build_world,
)
from skyweave2.drone.harness.scorecard import END_LANDED, TruthSample
from skyweave2.drone.harness.seeds import gate_seeds, probe_seeds
from skyweave2.drone.harness.sitl_loop import Home, core_config
from skyweave2.drone.mission import MissionConfig
from skyweave2.drone.packets import (
    AckPacket,
    AckResult,
    CommandName,
    CommandPacket,
    Event,
    FcLinkHealthPacket,
    GateState,
    MissionState,
    MissionStatePacket,
    PacketKind,
    decode,
    encode,
)
from skyweave2.drone.sitl import DEFAULT_HOME, SitlPaths, free_instance
from skyweave2.drone.udp import LOOPBACK, UdpReceiver, UdpSender
from skyweave2.drone.vehicle_state import LinkConfig

S = MissionState


def _readable(*receivers: UdpReceiver) -> None:
    """Wait (no sleep) until every loopback socket has its datagram."""
    for receiver in receivers:
        assert select.select([receiver.fileno()], [], [], 2.0)[0], "no datagram on the loopback"


# ---------------------------------------------------------------------------
# The companion's command line and the token
# ---------------------------------------------------------------------------


def test_x17_the_command_line_is_the_sitl_companion_the_harness_flies(tmp_path: Path) -> None:
    """[X17], [F1], [F5], [C10]: the rehearsal starts ``companiond`` by its module, on
    the literal loopback, with the setpoint gate unlocked and never ``--real-fc``. The
    companion's own parser turns that line into the core configuration the harness
    flies for the same world, and the token is in the environment, not in argv."""
    token = new_token()
    argv = companion_argv(fc_port=6062, recording=tmp_path / "flight.jsonl", ui_port=18080)
    assert argv[:3] == [sys.executable, "-m", "skyweave2.drone.companiond"]
    assert "--enable-setpoints" in argv and "--real-fc" not in argv
    assert all(token not in arg for arg in argv)

    config = config_from_args(argv[3:])
    check_endpoint(config.fc_endpoint)  # [F1] (a): passes the companion's own interlock
    assert config.fc_endpoint == f"tcp:{LOOPBACK}:6062"
    assert (config.ui_host, config.ui_port, config.bind_host) == (LOOPBACK, 18080, LOOPBACK)
    assert config.core.gate is GateState.ENABLED and config.core.link.real_fc is False
    world = build_world("S2", probe_seeds("S2", 1)[0])
    assert config.core == core_config("pure_pursuit", world.camera_model)

    env = companion_env(token, {"PATH": "/usr/bin"})
    assert env == {"PATH": "/usr/bin", UI_ENV_VAR: token}


def test_x17_the_token_is_fresh_and_fits_the_p5_pattern(tmp_path: Path) -> None:
    """[P5], [P5c], B-F18: each run's token is new, the frozen codec takes it in a
    command packet, and it fits the deploy rule. A log that holds it is found and
    cleaned; a log without it is left as it is."""
    token, other = new_token(), new_token()
    assert token != other
    packet = CommandPacket(cmd_id="x17-token", token=token, command=CommandName.ABORT)
    assert decode(PacketKind.COMMAND, encode(packet)) == packet
    assert re.fullmatch(r"[A-Za-z0-9._-]{8,256}", token)

    leaky = tmp_path / "companiond.log"
    leaky.write_text(f"INFO command with token {token} accepted\n", encoding="ascii")
    clean = tmp_path / "clean.log"
    clean.write_text(f"INFO command with token {other} accepted\n", encoding="ascii")
    assert scrub_token(leaky, token) is True
    assert token not in leaky.read_text(encoding="ascii")
    assert scrub_token(clean, token) is False
    assert other in clean.read_text(encoding="ascii")
    assert scrub_token(tmp_path / "absent.log", token) is False


@pytest.mark.parametrize("failure", ["interrupt", "cleanup", "run"])
def test_x17_scrubs_shutdown_output_on_failure(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    failure: str,
) -> None:
    """[X17], [P5c]: scrub both artifacts after the child flushes its final output."""
    token = "synthetic-rehearsal-token"
    recording = tmp_path / "flight.jsonl"
    log = tmp_path / "companiond.log"
    saved_report = tmp_path / "rehearsal.json"
    interrupt = KeyboardInterrupt()
    cleanup_error = RuntimeError("synthetic SITL cleanup failure")

    def popen(_argv: list[str], *, stdout: Any, env: dict[str, str], **_: Any) -> Any:
        child_token = env[UI_ENV_VAR]
        proc = SimpleNamespace(returncode=None)

        def terminate() -> None:
            stdout.write(f"shutdown: {child_token}\n".encode("ascii"))
            recording.write_text(json.dumps({"stream": child_token}) + "\n", encoding="ascii")
            proc.returncode = 0

        proc.terminate = terminate
        proc.poll = lambda: proc.returncode
        proc.wait = lambda timeout: proc.returncode
        return proc

    def stop_sitl() -> None:
        if failure == "cleanup":
            raise cleanup_error

    def wait_for_end(*_: Any) -> str:
        if failure == "interrupt":
            raise interrupt
        if failure == "run":
            raise ValueError(f"synthetic error with {token}")
        return "timeout"

    def noop() -> None:
        pass

    bridge = SimpleNamespace(serve=lambda stop: stop.wait(), close=noop)
    camera = SimpleNamespace(start=noop, stop=dict, kill=noop, send_truth=noop)
    pilot = SimpleNamespace(
        newest_rx_ms=1, step=noop, samples=[], rx_board_ms=[], truth_rerequests=0
    )
    sitl = SimpleNamespace(start=lambda **_: None, stop=stop_sitl)
    monkeypatch.setattr(rehearsal, "check_ports_free", lambda **_: None)
    monkeypatch.setattr(rehearsal, "new_token", lambda: token)
    monkeypatch.setattr(rehearsal, "SimBridge", lambda *a, **k: bridge)
    monkeypatch.setattr(rehearsal, "CameraChild", lambda *a: camera)
    monkeypatch.setattr(rehearsal, "fullsim_sitl", lambda *a, **k: sitl)
    monkeypatch.setattr(rehearsal, "PilotSide", lambda *a, **k: pilot)
    monkeypatch.setattr(rehearsal, "UdpReceiver", lambda *a: SimpleNamespace(close=noop, poll=list))
    monkeypatch.setattr(
        rehearsal,
        "subprocess",
        SimpleNamespace(Popen=popen, STDOUT=subprocess.STDOUT, DEVNULL=subprocess.DEVNULL),
    )
    monkeypatch.setattr(rehearsal, "_wait_for_end", wait_for_end)
    spec = RehearsalSpec(
        scenario="S2",
        seed=probe_seeds("S2", 1)[0],
        out_dir=tmp_path,
        sitl_paths=SitlPaths(binary=tmp_path / "not-run", parm=tmp_path / "not-read"),
    )

    if failure == "run":
        report = run_rehearsal(spec)
        assert report["end_reason"] == "error: ValueError"
        assert report["companion"]["exit_status"] == 0
        assert [p for p in report["problems"] if "held the UI token" in p] == [
            f"{path.name} held the UI token ([P5c]); it was removed from the file"
            for path in (log, recording)
        ]
        assert token not in saved_report.read_text(encoding="utf-8")
    else:
        error = interrupt if failure == "interrupt" else cleanup_error
        with pytest.raises(type(error)) as caught:
            run_rehearsal(spec)
        assert caught.value is error
        assert not saved_report.exists()

    assert log.read_text(encoding="ascii") == "shutdown: [token removed]\n"
    assert recording.read_text(encoding="ascii") == '{"stream": "[token removed]"}\n'
    captured = capsys.readouterr()
    assert token not in captured.out + captured.err
    if failure == "run":
        assert "synthetic error with [token removed]" in captured.err


# ---------------------------------------------------------------------------
# Ports and children
# ---------------------------------------------------------------------------


def test_x17_a_bound_port_is_refused() -> None:
    """[X17], [C8]: the companion's ports are fixed, so a port something holds is
    named and the rehearsal refuses; free ports pass."""
    with (
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp,
        socket.socket(socket.AF_INET, socket.SOCK_STREAM) as tcp,
    ):
        udp.bind((LOOPBACK, 0))
        tcp.bind(("0.0.0.0", 0))  # as SITL binds its serial ports
        udp_port, tcp_port = udp.getsockname()[1], tcp.getsockname()[1]
        assert busy_ports(udp=[udp_port], tcp=[tcp_port]) == [f"UDP {udp_port}", f"TCP {tcp_port}"]
        with pytest.raises(RehearsalRefused, match=f"UDP {udp_port}"):
            check_ports_free(udp=[udp_port])
    assert busy_ports(udp=[udp_port], tcp=[tcp_port]) == []
    check_ports_free(udp=[udp_port], tcp=[tcp_port])


def test_x17_a_child_that_ignores_sigterm_is_killed_and_reported() -> None:
    """[X17]: nothing the rehearsal started outlives it. A child that does not exit
    on SIGTERM is killed after the limit, and the caller is told."""
    code = (
        "import signal, time\n"
        "signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
        "print('deaf', flush=True)\n"
        "time.sleep(60)\n"
    )
    proc = subprocess.Popen([sys.executable, "-S", "-c", code], stdout=subprocess.PIPE)
    try:
        assert proc.stdout is not None and proc.stdout.readline() == b"deaf\n"
        status, killed = stop_child(proc, grace_s=0.2)
    finally:
        proc.kill()
        proc.wait()
        proc.stdout.close()
    assert killed is True and status == -signal.SIGKILL
    assert stop_child(proc, grace_s=0.2) == (-signal.SIGKILL, False)  # already gone: no kill


def test_x17_what_the_rehearsal_refuses_to_fly(monkeypatch: pytest.MonkeyPatch) -> None:
    """[X17], [S7]: probe seeds only; only the scenarios whose script it can play;
    and no world whose camera the companion's command line cannot set."""
    out = Path("unused")
    seed = probe_seeds("S2", 1)[0]
    assert check_world(RehearsalSpec(scenario="S2", seed=seed, out_dir=out)).scenario == "S2"
    with pytest.raises(RehearsalRefused, match="gate seed"):
        check_world(RehearsalSpec(scenario="S2", seed=gate_seeds("S2")[0], out_dir=out))
    with pytest.raises(RehearsalRefused, match="S1, S2, S5 only"):
        check_world(RehearsalSpec(scenario="S4", seed=probe_seeds("S4", 1)[0], out_dir=out))
    with pytest.raises(RehearsalRefused, match="red-blob"):
        check_world(RehearsalSpec(scenario="S2", seed=seed, out_dir=out, detector="onnx"))

    up = replace(build_world("S2", seed), camera_model=CameraModel.named(mount="cone_up"))
    monkeypatch.setattr(rehearsal, "build_world", lambda scenario, seed: up)
    with pytest.raises(RehearsalRefused, match="cone_up.*cannot set a camera"):
        check_world(RehearsalSpec(scenario="S2", seed=seed, out_dir=out))


# ---------------------------------------------------------------------------
# The operator, the camera sender, the pilot's side
# ---------------------------------------------------------------------------


def test_x17_the_operator_sends_the_scripts_commands_over_the_command_port() -> None:
    """[X17], [P5], [C8]: fed a made-up flight on the real sockets, the operator sends
    the harness script's prime, approve and abort as encoded command packets with the
    token, each at the script's moment on the board clock, and moves the mode switch
    after the prime's ack arrives on the command socket."""
    token = new_token()
    world = build_world("S5", probe_seeds("S5", 1)[0])
    settle_ms = MissionConfig().approve_settle_ms
    now = [100_000]
    pilot = SimpleNamespace(ready=True, switch=SwitchPosition.MANUAL)
    companion = UdpReceiver(PacketKind.COMMAND, LOOPBACK, 0)  # stands on the command port
    states_rx = UdpReceiver(PacketKind.MISSION_STATE, LOOPBACK, 0)
    health_rx = UdpReceiver(PacketKind.FC_LINK_HEALTH, LOOPBACK, 0)
    acks_rx = UdpReceiver(PacketKind.ACK, LOOPBACK, 0)
    publish_state = UdpSender(*states_rx.address)
    publish_health = UdpSender(*health_rx.address)
    operator = Operator(
        Script(world, approve_settle_ms=settle_ms, camera_latency_ms=28),
        token,
        clock=lambda: now[0],
        pilot=pilot,
        states=states_rx,
        health=health_rx,
        commands=acks_rx,
        command_addr=companion.address,
    )

    def step_at(t: int, expect: int = 0) -> list[Any]:
        now[0] = t
        before = len(operator.sent)
        operator.step()
        assert len(operator.sent) - before == expect  # the operator's own count
        if expect:
            _readable(companion)
        got = companion.poll()
        for received in got:  # the companion acks to the command's sender ([P5])
            ack = AckPacket(cmd_id=received.packet.cmd_id, result=AckResult.ACCEPTED)
            assert companion.reply(ack, received.addr)
            _readable(acks_rx)
        return [received.packet for received in got]

    def publish(t: int, state: MissionState, *names: str) -> None:
        assert publish_state.send(
            MissionStatePacket(
                t=t,
                mission_state=state,
                engaged_track_id=None,
                trial=world.prime.echo(),
                events=tuple(Event(t=t, name=name) for name in names),
            )
        )
        _readable(states_rx)

    try:
        assert step_at(100_000) == []  # the GCS is ready, but no FC link health yet
        up = FcLinkHealthPacket(
            t=100_000,
            attitude_age_ms=5,
            fc_link_up=True,
            rc_seen=True,
            gate_state=GateState.ENABLED,
            last_setpoint_t=None,
        )
        assert publish_health.send(up)
        _readable(health_rx)
        assert step_at(100_010) == []
        t_prime = 100_010 + READY_MARGIN_MS
        assert step_at(t_prime - 1) == []
        (prime,) = step_at(t_prime, expect=1)
        assert (prime.command, prime.token) == (CommandName.PRIME, token)
        assert prime.params == world.prime.to_obj()

        assert pilot.switch is SwitchPosition.MANUAL
        step_at(t_prime + 5)  # the ack is read here
        step_at(t_prime + 5 + SWITCH_DELAY_MS - 1)
        assert pilot.switch is SwitchPosition.MANUAL
        step_at(t_prime + 5 + SWITCH_DELAY_MS)
        assert pilot.switch is SwitchPosition.GUIDED

        t_candidate = 120_000  # the event's own stamp counts, not when it was read
        publish(t_candidate, S.ACQUIRING, "candidate:7", "transition:SEARCH->ACQUIRING")
        t_approve = t_candidate + settle_ms + HUMAN_REACTION_MS
        assert step_at(t_candidate + 40) == [] and step_at(t_approve - 1) == []
        (approve,) = step_at(t_approve, expect=1)
        assert (approve.command, approve.token) == (CommandName.APPROVE_ENGAGE, token)
        assert approve.params == {"track_id": 7}

        t_commit = 130_000
        publish(t_commit, S.TOUCH, "commit:7:129950", "transition:ENGAGED->TOUCH")
        assert step_at(t_commit + S5_ABORT_AFTER_COMMIT_MS - 1) == []
        (abort,) = step_at(t_commit + S5_ABORT_AFTER_COMMIT_MS, expect=1)
        assert (abort.command, abort.token) == (CommandName.ABORT, token)
        step_at(t_commit + 1_000)

        assert operator.send_errors == 0 and len(operator.states) == 2
        assert [ack.cmd_id for _, ack in operator.acks] == [
            prime.cmd_id,
            approve.cmd_id,
            abort.cmd_id,
        ]
        assert [row["command"] for row in operator.sent] == ["prime", "approve_engage", "abort"]
        assert token not in json.dumps([operator.sent, operator.switches])  # [P5c]
    finally:
        for sock in (companion, states_rx, health_rx, acks_rx, publish_state, publish_health):
            sock.close()


def test_x17_one_painted_frame_is_one_p1_packet_on_the_loopback() -> None:
    """[X17], [P1], [C1], [C8]: one frame of the true pose goes through the painter,
    percepd's pipeline and percepd's UDP sender, and arrives as one detection packet
    whose ``t_cap`` is the injected board clock's reading and whose box is the balloon."""
    seed = probe_seeds("S2", 1)[0]
    world = build_world("S2", seed)
    north, east, down = (float(x) for x in world.scene[0].position(0))
    pose = Pose(pos_ned=(0.0, 0.0, down), yaw=math.atan2(east, north))  # level, facing it
    detections = UdpReceiver(PacketKind.DETECTION, LOOPBACK, 0)
    sender = UdpSender(*detections.address)
    try:
        camera = CameraSender(world, sender, clock=lambda: 777_000, seed=seed, sensor_step=False)
        sent = camera.frame(pose, truth_board_ms=776_990)
        _readable(detections)
        (received,) = detections.poll()
    finally:
        detections.close()
        sender.close()
    packet = received.packet
    assert packet == sent and (packet.t_cap, packet.frame_seq) == (777_000, 0)
    assert len(packet.boxes) == 1
    report = camera.report()
    assert (report["frames_painted"], report["packets_sent"], report["send_errors"]) == (1, 1, 0)
    assert (report["target_wholly_in_view"], report["target_found"]) == (1, 1)
    assert report["truth_age_ms"] == {"mean": 10, "max": 10.0}
    assert report["capture_to_send_ms"]["max"] > 0.0


def _fc_messages(*messages: Any) -> list[Any]:
    """Made-up FC frames, packed and parsed so each carries the FC's ids."""
    fc = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
    parser = mavlink2.MAVLink(None)
    return list(parser.parse_buffer(b"".join(bytes(msg.pack(fc)) for msg in messages)) or [])


class _FakePilotLink:
    """The physical boundary of the pilot's side: what SERIAL0 said, what was sent."""

    def __init__(self) -> None:
        self.inbox: list[Any] = []
        self.sent: list[Any] = []
        self.requests: list[tuple[int, float]] = []
        self.heartbeats = 0

    def poll(self) -> list[Any]:
        got, self.inbox = self.inbox, []
        return got

    def send(self, msg: Any) -> None:
        self.sent.append(msg)

    def heartbeat(self) -> None:
        self.heartbeats += 1

    def request_interval(self, msg_id: int, hz: float) -> None:
        self.requests.append((msg_id, hz))


def test_x17_the_pilots_side_keeps_truth_on_both_clocks_and_sees_the_landing() -> None:
    """[X17], [S0], [C1]: a truth sample keeps SITL's time and the board time it was
    read at; the mode switch goes out as the harness's RC override; and the run's end
    is the FC's own heartbeat going from armed to disarmed, held for the limit."""
    world = build_world("S2", probe_seeds("S2", 1)[0])
    link = _FakePilotLink()
    now = [50_000]
    seen: list[tuple[int, int, Pose]] = []
    pilot = PilotSide(
        link,  # type: ignore[arg-type]
        clock=lambda: now[0],
        world=world,
        home=Home.parse(DEFAULT_HOME),
        link=LinkConfig(),
        on_truth=lambda board, sim, pose: seen.append((board, sim, pose)),
    )
    sim_state = mavlink2.MAVLink_sim_state_message(
        1, 0, 0, 0, 0.1, -0.2, 0.3, 0, 0, -9.8, 0, 0, 0, 37.0, -122.0, 22.0, 0, 0, 1.5, -0.5, 0.25
    )
    sim_state.lat_int, sim_state.lon_int = 370_000_000, -1_220_000_000

    def heartbeat(armed: bool) -> Any:
        mode = mavlink2.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
        return mavlink2.MAVLink_heartbeat_message(
            mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, mode, 0, 0, 3
        )

    pilot.step()  # nothing heard yet: it asks for the truth streams and holds MANUAL
    assert {msg_id for msg_id, _ in link.requests} >= {
        mavlink2.MAVLINK_MSG_ID_ATTITUDE,
        mavlink2.MAVLINK_MSG_ID_SIM_STATE,
    }
    assert link.sent[-1].chan5_raw == SWITCH_PWM[SwitchPosition.MANUAL] and link.heartbeats == 1
    assert not pilot.ready

    link.inbox = _fc_messages(
        mavlink2.MAVLink_attitude_message(4_200, 0.1, -0.2, 0.3, 0, 0, 0),
        sim_state,
        heartbeat(armed=False),
        mavlink2.MAVLink_statustext_message(6, b"EKF3 IMU0 is using GPS"),
        mavlink2.MAVLink_statustext_message(6, b"EKF3 IMU1 is using GPS"),
        mavlink2.MAVLink_sys_status_message(
            0, 0, mavlink2.MAV_SYS_STATUS_PREARM_CHECK, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        ),
    )
    now[0] = 50_007
    pilot.step()
    (sample,) = pilot.samples
    assert (sample.t_ms, pilot.rx_board_ms) == (4_200, [50_007])
    assert sample.pose.pos_ned == pytest.approx((0.0, 0.0, -12.0))
    assert sample.objects == {world.target: tuple(float(x) for x in world.scene[0].position(0))}
    assert seen == [(50_007, 4_200, sample.pose)]
    assert pilot.ready and not pilot.landed(now[0])

    pilot.switch = SwitchPosition.GUIDED  # the operator moved it: sent at the next step
    now[0] = 50_010
    pilot.step()
    assert link.sent[-1].chan5_raw == SWITCH_PWM[SwitchPosition.GUIDED]

    for t, armed in ((60_000, True), (90_000, False)):
        link.inbox = _fc_messages(heartbeat(armed))
        now[0] = t
        pilot.step()
        assert not pilot.landed(t)
    assert not pilot.landed(90_999) and pilot.landed(91_000)


# ---------------------------------------------------------------------------
# Clocks and pace
# ---------------------------------------------------------------------------


def test_x17_clock_alignment_maps_board_time_onto_the_simulators() -> None:
    """[X17], [C1]: with a known offset between the clocks and a known transport
    delay on each sample, the mapping is exact where a sample came with no delay,
    and the error bound is the spread of the delays. A stall of the simulator
    stays inside the bound, and a time far from every sample widens it."""
    offset, delays = 5_000, (0, 1, 3, 2)
    pairs = [(sim + offset + delays[i % 4], sim) for i, sim in enumerate(range(0, 2_001, 20))]
    align = ClockAlignment(pairs, window_ms=500)
    assert len(align) == 101
    assert align.to_sim(offset + 1_000) == 1_000 and align.error_ms(offset + 1_000) == 3
    assert align.to_sim(offset + 1_007.5) == 1_007.5

    stall = 40  # the simulator stops for 40 ms of board time after its 1000 ms
    stalled = [(board + (stall if sim > 1_000 else 0), sim) for board, sim in pairs]
    late = ClockAlignment(stalled, window_ms=500)
    t_board, t_sim = offset + stall + 1_100, 1_100
    assert late.to_sim(t_board) != t_sim
    assert abs(late.to_sim(t_board) - t_sim) <= late.error_ms(t_board) == stall + 3

    far = offset + 2_000 + 4_000  # 4 s after the last sample
    assert align.error_ms(far) == 4_000 and align.to_sim(far) == 6_000
    with pytest.raises(ValueError, match="no clock pairs"):
        ClockAlignment([]).to_sim(1)


def test_x17_the_pace_meter_finds_a_stall_and_the_slowest_window() -> None:
    """[X17]: a bridge that steps in real time and then stops for half a second
    reports that stall, the pace of the worst 2 s window, and the pace overall."""
    wall = [10.0]
    meter = PaceMeter(timer=lambda: wall[0])
    sim = 0.0
    for step in range(1, 1_001):  # 10 s of simulated time at 100 steps a second
        sim = step / 100.0
        wall[0] = 10.0 + sim + (0.5 if step > 600 else 0.0)
        meter.on_step(sim)
    report = meter.report(10.0, wall[0])
    assert report["longest_stall_ms"] == pytest.approx(510.0)
    assert report["stalls_over_100_ms"] == 1
    assert report["sim_s"] == pytest.approx(9.99) and report["wall_s"] == pytest.approx(10.49)
    assert report["pace"] == pytest.approx(9.99 / 10.49)
    assert 0.74 < report["slowest_window_pace"] < 0.78 < PACE_MIN  # 1.5 s flown in 2 s
    assert 3.5 < report["slowest_window_at_s"] < 6.0
    before = meter.report(10.0, 15.9)  # the part before the stall held real time
    assert before["slowest_window_pace"] == pytest.approx(1.0) and before["longest_stall_ms"] == 0.0
    assert meter.report(0.0, 5.0)["pace"] is None  # no step in the span: unknown


# ---------------------------------------------------------------------------
# The report
# ---------------------------------------------------------------------------

_BOARD0 = 9_000_000  # the board clock when the simulator's clock read 0
_ENGAGED, _COMMIT, _PASS_END = 2_000, 8_000, 11_000  # simulator ms
_TARGET = (25.0, 0.0, -12.0)


def _packet(sim_ms: int, state: MissionState, *names: str) -> tuple[int, MissionStatePacket]:
    t = _BOARD0 + sim_ms
    world = build_world("S2", probe_seeds("S2", 1)[0])
    packet = MissionStatePacket(
        t=t,
        mission_state=state,
        engaged_track_id=None,
        trial=world.prime.echo(),
        events=tuple(Event(t=t, name=name) for name in names),
    )
    return (t + 2, packet)


def _flight_log(offset_east_m: float = 0.0, **changes: Any) -> FlightLog:
    """A made-up S2 flight: north at 2.5 m/s through the balloon, 5 m after the commit
    (or past it, ``offset_east_m`` to the side)."""
    states = [
        _packet(100, S.PRIMED, "cmd:prime:accepted", "transition:UNPRIMED->PRIMED"),
        _packet(400, S.LAUNCH, "transition:PRIMED->LAUNCH"),
        _packet(900, S.SEARCH, "transition:LAUNCH->SEARCH"),
        _packet(1_200, S.ACQUIRING, "candidate:7", "transition:SEARCH->ACQUIRING"),
        _packet(_ENGAGED, S.ENGAGED, "engaged:7", "transition:ACQUIRING->ENGAGED"),
        _packet(_COMMIT, S.TOUCH, "commit:7:7950", "transition:ENGAGED->TOUCH"),
        _packet(_PASS_END, S.MISS, "pass_done", "transition:TOUCH->MISS"),
        _packet(11_050, S.RETURN, "transition:MISS->RETURN"),
        _packet(11_100, S.RETURN),
        _packet(12_000, S.LAND, "transition:RETURN->LAND"),
    ]
    truth = [
        TruthSample(
            t_ms=sim_ms,
            pose=Pose(pos_ned=(2.5 * sim_ms / 1000.0, offset_east_m, -12.0)),
            vel_ned=(2.5, 0.0, 0.0),
            objects={"target": _TARGET},
        )
        for sim_ms in range(0, 12_001, 20)
    ]
    log = FlightLog(
        scenario="S2",
        seed=probe_seeds("S2", 1)[0],
        vehicle="cone_x_tmotor",
        end_reason=END_LANDED,
        states=states,
        truth=truth,
        truth_rx_board_ms=[_BOARD0 + sample.t_ms + (i % 3) for i, sample in enumerate(truth)],
        target="target",
        target_radius_m=0.15,
        camera={"frames_painted": 180, "packets_sent": 180, "send_errors": 0},
        pace={"pace": 1.0, "slowest_window_pace": 0.97, "slowest_window_at_s": 3.0},
        replay_exact=True,
        replay_mismatch=None,
        recording={"complete": True, "mission_state_records": len(states), "error": None},
        companion_exit=0,
        companion_killed=False,
        companion_exited_early=False,
        operator={"send_errors": 0},
        ground_page={"polls": 12, "heartbeats": 12, "errors": 0},
        command_line=["python", "-m", "skyweave2.drone.companiond"],
    )
    return replace(log, **changes)


def test_x17_a_good_flight_passes_and_its_report_holds_what_was_asked() -> None:
    """[X17]: the report of a made-up flight that did everything right: passed, the
    hit judged on the truth samples at the mission's own event times mapped onto
    the simulator's clock, the states in the order published, and nothing in the
    file that is a secret, a machine path or a claim above Provisional."""
    report = rehearsal_report(_flight_log())
    assert report["passed"] is True and report["problems"] == []
    assert (report["status"], report["repeatable"]) == ("Provisional", False)
    assert (report["hit"], report["hit_in_pass"]) == (True, True)
    assert report["closest_run_m"] == pytest.approx(0.0, abs=0.03)
    flown = report["pass"]
    assert flown["sim_ms"] == {"engaged": _ENGAGED, "commit": _COMMIT, "pass_end": _PASS_END}
    assert flown["board_ms"]["commit"] == _BOARD0 + _COMMIT
    assert flown["clock_alignment"]["error_bound_ms"] == 2  # the made-up delays: 0, 1, 2 ms
    assert flown["range_at_commit_m"] == pytest.approx(5.0)
    assert flown["hit_minus_commit_ms"] == pytest.approx(1_940, abs=20)  # 4.85 m at 2.5 m/s
    assert [row["state"] for row in report["mission"]["states"]] == [
        "PRIMED", "LAUNCH", "SEARCH", "ACQUIRING", "ENGAGED", "TOUCH", "MISS", "RETURN", "LAND",
    ]  # fmt: skip
    assert report["mission"]["states"][0]["t_ms"] == _BOARD0 + 100
    assert report["mission"]["packets"] == 10
    assert report["detection"]["packets_sent"] == 180
    assert report["companion"]["exit_status"] == 0
    assert report["companion"]["command_line_cannot_set"][0].startswith("the camera model")
    text = json.dumps(report, allow_nan=False)
    assert str(Path.home()) not in text and sys.executable not in text
    assert "Measured" not in text


def _without(*prefixes: str) -> dict[str, Any]:
    """The made-up flight without the packets that hold the named events."""
    states = [
        row
        for row in _flight_log().states
        if not any(event.name.startswith(prefixes) for event in row[1].events)
    ]
    return {
        "states": states,
        "recording": {"complete": True, "mission_state_records": len(states), "error": None},
    }


@pytest.mark.parametrize(
    ("changes", "problem"),
    [
        (
            _without("transition:RETURN->"),
            "mission state order: RETURN->LAND is missing after the return",
        ),
        ({"end_reason": "timeout"}, "no landing: the run ended with 'timeout'"),
        (
            {"offset_east_m": 1.0},
            "no hit in the pass (S2 is a touch scenario): hit False, hit_in_pass False, "
            "closest 1.00 m",
        ),
        ({"replay_exact": False, "replay_mismatch": "track #3"}, "replay exactly ([R3]): track #3"),
        (
            {"recording": {"complete": False, "error": "the last line is not finished"}},
            "the recording is not complete: the last line is not finished",
        ),
        (
            {"recording": {"complete": True, "mission_state_records": 9, "error": None}},
            "mission state packets: 10 came over UDP, the recording holds 9",
        ),
        ({"companion_exit": 1}, "exit status after SIGTERM is 1, not 0"),
        ({"companion_exit": -9, "companion_killed": True}, "of SIGTERM and was killed"),
        ({"companion_exit": 2, "companion_exited_early": True}, "exited by itself during the run"),
        (
            {"pace": {"pace": 0.93, "slowest_window_pace": 0.62, "slowest_window_at_s": 31.0}},
            "pace: 0.62 of real time over a 2 s window, 31.0 s into the flight (limit 0.9",
        ),
        ({"pace": {"slowest_window_pace": None}}, "the pace of the simulator is unknown"),
        ({"camera": {"send_errors": 3}}, "detection UDP send errors: 3"),
        ({"camera": None}, "the camera process gave no report"),
        ({"operator": {"send_errors": 1}}, "command UDP send errors: 1"),
        ({"ground_page": {"polls": 12, "heartbeats": 0}}, "no state poll of the ground page"),
        ({"token_found_in": ["companiond.log"]}, "companiond.log held the UI token"),
    ],
)
def test_x17_each_problem_fails_the_rehearsal_with_its_own_text(
    changes: dict[str, Any], problem: str
) -> None:
    """[X17]: each thing that makes a rehearsal fail is one problem with its own text,
    and one problem is enough for ``passed`` to be false."""
    report = rehearsal_report(_flight_log(**changes))
    assert report["passed"] is False
    assert len(report["problems"]) == 1 and problem in report["problems"][0]


# ---------------------------------------------------------------------------
# Slow tier: the real companion process on the pinned SITL
# ---------------------------------------------------------------------------


@pytest.mark.slow
@pytest.mark.sitl
def test_x17_the_companion_process_flies_the_touch_pass(
    sitl_paths: SitlPaths, tmp_path: Path
) -> None:
    """[X17], [C10], [C8], [P5], [R3]: the real ``companiond`` process, fed detection
    packets over UDP and commanded over its command port in real time, takes off,
    engages, commits and flies the pass on fullsim physics; the vehicle lands; the
    companion exits with status 0 on SIGTERM; and its recording replays exactly.

    It runs in real time and does not repeat digit for digit. This seed was flown
    three times on 2026-12-29 (the SITL container, 4 cores) and passed each time, once
    after losing its first lock; a machine too loaded to hold real time fails the pace
    check, and that is then a true statement about the run."""
    report = run_rehearsal(
        RehearsalSpec(
            scenario="S2",
            seed=probe_seeds("S2", 2)[1],
            vehicle="cone_x_tmotor",
            out_dir=tmp_path,
            instance=free_instance(30),
            sitl_paths=sitl_paths,
        )
    )
    assert json.loads((tmp_path / "rehearsal.json").read_text(encoding="utf-8")) == report
    assert report["end_reason"] == END_LANDED, report["problems"]
    assert report["companion"]["exit_status"] == 0 and not report["companion"]["killed"]
    assert report["replay"]["exact"] is True, report["replay"]["mismatch"]
    assert report["recording"]["complete"] is True
    assert report["recording"]["mission_state_records"] == report["mission"]["packets"]
    states = [row["state"] for row in report["mission"]["states"]]
    assert states[:6] == ["PRIMED", "LAUNCH", "SEARCH", "ACQUIRING", "ENGAGED", "TOUCH"]
    assert states[-2:] == ["RETURN", "LAND"]
    assert report["detection"]["packets_sent"] > 100 and report["detection"]["send_errors"] == 0
    assert report["ground_page"]["heartbeats"] > 30
    assert report["hit_in_pass"] is True, report["pass"]
    assert report["passed"] is True, report["problems"]
    log_text = (tmp_path / "companiond.log").read_text(encoding="utf-8", errors="replace")
    assert "approve_engage" in log_text and "Traceback" not in log_text
