"""B series: the session steps of the motor bench dashboard, ``deploy/bench/
bench_session.py`` (decision SIM-D7; finding SIM-F18 in DRONE_CONTRACTS_D0.md §11.7).

Fast tier, no FC. This module is the one place in the repository that sends a parameter
value to a real FC, so the tests hold its limits: six names and no other; every
parameter is saved to a file before the first one is set; "Set back" writes the values
from before, not the session's; nothing is set while the FC is armed. The check says
no more than was seen, and each step is a row of the session log.
"""

from __future__ import annotations

import csv
import importlib.util
import json
import sys
import threading
import time
from pathlib import Path
from types import ModuleType

import pytest

BENCH = Path(__file__).resolve().parents[2] / "deploy" / "bench"


def _load(name: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, BENCH / f"{name}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def ses() -> ModuleType:
    sys.path.insert(0, str(BENCH))  # bench_session imports motor_bench by its name
    return _load("bench_session")


BASELINE = {"LOG_DISARMED": 0.0, "LOG_BITMASK": 180223.0, "SERIAL5_PROTOCOL": -1.0,
            "SERVO_BLH_AUTO": 0.0, "SERVO_BLH_POLES": 14.0, "SERVO_BLH_TRATE": 10.0,
            "MOT_SPIN_MIN": 0.15, "ARMING_CHECK": 1.0, "LOG_BACKEND_TYPE": 1.0}


class SessionFc:
    """The physical boundary: an FC with parameters, a log list and a restart. ``calls``
    is what reached it, in order. It is its own connection (``raw``)."""

    error = None
    target_system, target_component = 1, 1

    def __init__(self, mb: ModuleType) -> None:
        self.mb = mb
        self.mav = self
        self.fc_params = dict(BASELINE)
        self.says_it_has = len(BASELINE)
        self.params: dict[str, float] = {}
        self.param_types = {name: 9 for name in BASELINE}
        self.armed = False
        self.calls: list[tuple[object, ...]] = []
        self.restart_ack: int | None = 0
        self.logs = [{3: (3, 3, 20000)}, {3: (3, 3, 24000)}]
        self.t = 100.0
        self.boot: int | None = 600_000  # the FC's own clock, ms since it started
        self.restarts = True  # a restart request that reaches it restarts it
        self._restart_pending = False
        self.after_list = lambda: None
        self.after_set = lambda: None

    def raw(self) -> SessionFc:
        return self

    def snapshot(self):  # noqa: ANN201
        self.t += 0.1
        return self.mb.Snapshot(self.t, 23.9, 0.4, (0, 0, 0, 0), (30, 30, 30, 30),
                                (1000, 1000, 1000, 1000))

    def sensors(self) -> dict[str, object]:
        return {"gps_fix": 3, "gps_sats": 11, "baro_hpa": 1013.2, "baro_c": 31.5, "imu_c": 38.4}

    def cal_state(self) -> dict[str, object]:
        return {"accel_step": None, "accel_text": None, "compasses": []}

    def forget_params(self, names: tuple[str, ...]) -> None:
        for name in names:
            self.params.pop(name, None)

    def read_params(self, names: tuple[str, ...]) -> dict[str, float]:
        return {name: self.fc_params[name] for name in names if name in self.fc_params}

    def read_all_params(self) -> tuple[dict[str, float], int]:
        self.calls.append(("list",))
        self.after_list()
        return dict(self.fc_params), self.says_it_has

    def param_set_send(self, _s: int, _c: int, name: bytes, value: float, kind: int) -> None:
        self.calls.append(("set", name.decode(), value))
        if name.decode() in self.fc_params:  # the FC answers with the value it now holds
            self.fc_params[name.decode()] = value
            self.params[name.decode()] = value
        self.after_set()

    def command_long_send(self, _s: int, _c: int, command: int, _conf: int,
                          *fields: float) -> None:
        self.calls.append(("command", command, fields))
        self._restart_pending = self.restarts

    def forget_ack(self, command: int) -> None: ...

    def wait_command_ack(self, command: int, timeout_s: float) -> int | None:
        return self.restart_ack

    def reconnect(self) -> float:
        self.calls.append(("reconnect",))
        if self.boot is not None:  # 6 s later on a FC that ran on; 4 s after a new start
            self.boot = 4000 if self._restart_pending else self.boot + 6000
        self._restart_pending = False
        return 6.0

    def boot_ms(self) -> int | None:
        return self.boot

    def read_logs(self) -> dict[int, tuple[int, int, int]]:
        return self.logs.pop(0) if self.logs else {}


class Made:
    def __init__(self, ses: ModuleType, folder: Path) -> None:
        self.fc = SessionFc(ses.mb)
        self.now = 0.0
        self.folder = folder
        self.session = ses.Session(self.fc, folder, clock=lambda: self.now, sleep=self._sleep)

    def _sleep(self, seconds: float) -> None:
        self.now += seconds

    def sets(self) -> list[tuple[str, float]]:
        return [(c[1], c[2]) for c in self.fc.calls if c[0] == "set"]  # type: ignore[misc]

    def log(self) -> list[tuple[str, str, str]]:
        with (self.folder / "session-log.csv").open(encoding="utf-8", newline="") as fh:
            return [(r["action"], r["result"], r["detail"]) for r in csv.DictReader(fh)]


def test_b_sim_d7_the_parameter_write_is_a_closed_list(ses: ModuleType, tmp_path: Path) -> None:
    # The six session parameters of the runbook's section 4, and their session values.
    assert ses.SESSION_WRITE == {"LOG_DISARMED": 1, "LOG_BITMASK": 442367,
                                 "SERIAL5_PROTOCOL": 16, "SERVO_BLH_AUTO": 1,
                                 "SERVO_BLH_POLES": 14, "SERVO_BLH_TRATE": 10}
    made = Made(ses, tmp_path)
    for other in ("MOT_SPIN_MIN", "ARMING_CHECK", "FS_THR_ENABLE", "LOG_DISARMED ", ""):
        with pytest.raises(ses.mb.BenchError):
            ses.write_param(made.fc, other, 0.0, made._sleep)
    assert made.fc.calls == []
    # One send of each kind is in the source: a parameter value, and the restart request
    # (MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN with param1 = 1, "restart the autopilot").
    source = (BENCH / "bench_session.py").read_text(encoding="utf-8")
    assert source.count("param_set_send(") == 1 and source.count("command_long_send(") == 1
    for forbidden in ("set_mode", "arducopter_arm", "COMPONENT_ARM_DISARM",
                      "rc_channels_override", "set_position_target", "motor_test"):
        assert forbidden not in source
    assert ses.restart_fc(made.fc) == 0
    assert made.fc.calls == [("command", 246, (1, 0, 0, 0, 0, 0, 0))]


def test_b_sim_d7_setup_saves_first_and_set_back_gives_the_old_values(
        ses: ModuleType, tmp_path: Path) -> None:
    made = Made(ses, tmp_path)
    assert made.session.setup(esc=True) == "logging setup: 4 set; restart the FC"
    # Every parameter went to a file before the first value was sent.
    assert made.fc.calls[0] == ("list",)
    dump = (tmp_path / "fc-params-before-01.param").read_text(encoding="utf-8").splitlines()
    assert dump[0].startswith("# 9 of 9 parameters") and "MOT_SPIN_MIN,0.15" in dump
    assert "LOG_DISARMED,0" in dump  # the value from before, not the session's
    # Only the four that differed were sent, each with its session value.
    assert made.sets() == [("LOG_DISARMED", 1.0), ("LOG_BITMASK", 442367.0),
                           ("SERIAL5_PROTOCOL", 16.0), ("SERVO_BLH_AUTO", 1.0)]
    assert made.fc.fc_params["MOT_SPIN_MIN"] == 0.15 and made.fc.fc_params["ARMING_CHECK"] == 1.0
    status = made.session.status()
    assert status["saved"] and status["restart_needed"]
    assert all(p["ok"] for p in status["params"])
    # A second setup (a second click, or `spin` started again in the same folder) keeps
    # the values from before: it must not take the session's values as "before".
    again = Made(ses, tmp_path)
    again.fc.fc_params = dict(made.fc.fc_params)
    assert again.session.setup(esc=True) == "logging setup: 0 set"
    assert again.fc.calls == []
    saved = json.loads((tmp_path / "session-params.json").read_text(encoding="utf-8"))
    assert saved["before"]["LOG_DISARMED"] == 0.0 and saved["before"]["LOG_BITMASK"] == 180223.0
    # Set back: the four go to the values from before, and nothing else is sent.
    assert again.session.restore() == "set back: 4 parameters; restart the FC"
    assert again.sets() == [("LOG_BITMASK", 180223.0), ("LOG_DISARMED", 0.0),
                            ("SERIAL5_PROTOCOL", -1.0), ("SERVO_BLH_AUTO", 0.0)]
    assert again.fc.fc_params == BASELINE
    assert not again.session.status()["saved"]
    with pytest.raises(ses.mb.BenchError, match="nothing to set back"):
        again.session.restore()
    assert ("set LOG_DISARMED", "set", "0 -> 1") in made.log()
    assert ("set LOG_DISARMED", "set", "1 -> 0") in again.log()


def test_b_sim_d7_nothing_is_set_when_it_should_not_be(ses: ModuleType, tmp_path: Path) -> None:
    def made_in(name: str) -> Made:
        folder = tmp_path / name
        folder.mkdir()
        return Made(ses, folder)

    # Armed: no parameter, no restart.
    armed = made_in("armed")
    armed.fc.armed = True
    for step in (lambda: armed.session.setup(True), armed.session.restore, armed.session.restart):
        with pytest.raises(ses.mb.BenchError, match="armed"):
            step()
    assert armed.fc.calls == []
    # The list of every parameter came in short: the file says so, and nothing is set.
    short = made_in("short")
    short.fc.says_it_has = 30
    with pytest.raises(ses.mb.BenchError, match="ONLY 9 of 30"):
        short.session.setup(True)
    assert short.sets() == [] and not (short.folder / "session-params.json").exists()
    # Logging only: two parameters, no restart needed.
    two = made_in("two")
    assert two.session.setup(esc=False) == "logging setup: 2 set"
    assert two.sets() == [("LOG_DISARMED", 1.0), ("LOG_BITMASK", 442367.0)]
    assert not two.session.status()["restart_needed"]
    # A parameter that this FC does not have is left alone and named.
    lacks = made_in("lacks")
    del lacks.fc.fc_params["SERVO_BLH_AUTO"]
    lacks.fc.says_it_has -= 1
    # The others are set, and the step fails by name: it is not a setup that worked.
    with pytest.raises(ses.mb.BenchError, match=r"logging setup failed: no value from the FC"
                                                r" for SERVO_BLH_AUTO\. 3 set; restart the FC"):
        lacks.session.setup(True)
    assert lacks.session.status()["restart_needed"]
    assert "SERVO_BLH_AUTO" not in [name for name, _ in lacks.sets()]
    assert ("set SERVO_BLH_AUTO", "not set", "the FC gave no value for it; left alone") \
        in lacks.log()
    # The FC keeps its own value: the row says what it answered, and it does not count.
    stubborn = made_in("stubborn")
    stubborn.fc.param_set_send = lambda _s, _c, name, value, kind: stubborn.fc.params.update(  # type: ignore[method-assign]
        {name.decode(): stubborn.fc.fc_params[name.decode()]})
    with pytest.raises(ses.mb.BenchError, match=r"logging setup failed: LOG_DISARMED not set"
                                                r" \(the FC answered 0\); LOG_BITMASK not set"
                                                r" \(the FC answered 180223\)\. 0 set"):
        stubborn.session.setup(esc=False)
    assert ("set LOG_DISARMED", "the FC answered 0", "0 -> 1") in stubborn.log()
    # The FC does not answer one write (SIM-F22): the step fails and names it; the
    # parameter that was set still counts.
    deaf = made_in("deaf")
    answers = deaf.fc.param_set_send
    deaf.fc.param_set_send = lambda s, c, name, value, kind: (  # type: ignore[method-assign]
        None if name == b"LOG_BITMASK" else answers(s, c, name, value, kind))
    with pytest.raises(ses.mb.BenchError, match=r"logging setup failed: LOG_BITMASK not set"
                                                r" \(no answer\)\. 1 set"):
        deaf.session.setup(esc=False)
    assert ("set LOG_BITMASK", "no answer", "180223 -> 442367") in deaf.log()
    assert deaf.fc.fc_params["LOG_DISARMED"] == 1.0


def test_b_sim_d7_check_restart_static_and_notes_are_rows(ses: ModuleType, tmp_path: Path) -> None:
    made = Made(ses, tmp_path)
    s = made.session
    # The check, before any setup: three answers, none better than what was seen. This
    # FC's telemetry has zero RPM values, which is ESC telemetry that arrives.
    assert s.run_check() == ("check: parameters no, ESC telemetry yes,"
                             " the FC writes a log yes")
    assert s.status()["check"]["log"] == "yes"
    made.fc.logs = [{3: (3, 3, 20000)}, {3: (3, 3, 20000)}]
    assert s.run_check().endswith("the FC writes a log unverified")
    # A restart: the request, then the link is opened again.
    assert s.restart() == ("FC restarted (accepted); the link came back after 6 s", True)
    assert made.fc.calls[-2:] == [("command", 246, (1, 0, 0, 0, 0, 0, 0)), ("reconnect",)]
    assert s.status()["check"] is None  # what the check saw was before the restart
    made.fc.restart_ack = 4
    assert s.restart() == ("restart of the FC: refused: failed (4)", False)
    assert made.fc.calls[-1][0] == "command"  # refused: the link is left as it is
    # The static capture waits and writes down the sensors at its start and its end.
    began = made.now
    assert s.static(2.0, threading.Event()) == "static capture: 2 min done"
    assert made.now - began == pytest.approx(120.0)
    stop = threading.Event()
    stop.set()
    assert s.static(30.0, stop) == "static capture: stopped after 0.0 min"
    for bad in (0.5, 121.0):
        with pytest.raises(ses.mb.BenchError):
            s.static(bad, threading.Event())
    # What a person saw: where a motor sits and how it turns; a note.
    assert s.motor_order("B", "rear right", "clockwise") == "motor B: rear right, clockwise"
    for bad in (("E", "rear right", "clockwise"), ("A", "middle", "clockwise"),
                ("A", "rear right", "fast")):
        with pytest.raises(ses.mb.BenchError):
            s.motor_order(*bad)
    assert s.note("  room at\n21 C  ") == "note written"
    with pytest.raises(ses.mb.BenchError):
        s.note("   ")
    sensors = "GPS 3D fix, 11 satellites; barometer 1013.2 hPa at 31.5 C; IMU 38.4 C"
    actions = made.log()
    assert [a for a, _, _ in actions] == [
        "check", "check", "restart FC", "restart FC", "static capture start",
        "static capture end", "static capture start", "static capture end", "motor B", "note"]
    assert actions[4] == ("static capture start", "2 min", sensors)
    assert actions[5] == ("static capture end", "2 min done", sensors)
    assert actions[8] == ("motor B", "seen", "rear right; clockwise from above")
    assert actions[9] == ("note", "", "room at 21 C")


def test_b_sim_d7_the_controller_runs_the_steps_one_at_a_time(ses: ModuleType,
                                                             tmp_path: Path) -> None:
    ctl = _load("bench_control")
    fc = SessionFc(ctl.mb)
    control = ctl.Controller(fc, tmp_path, 2.0, sleep=lambda _s: None, watch=False)

    def do(**payload: object) -> tuple[bool, str]:
        taken = control.handle(payload)
        end = time.monotonic() + 5
        while control.busy() and time.monotonic() < end:
            time.sleep(0.002)
        assert not control.busy()
        return taken

    assert do(action="session", name="setup", esc=False) == (True, "logging setup")
    assert control.status()["last"] == "logging setup: 2 set"
    assert control.status()["session"]["saved"] is True
    # A step that is not on the list, and a value in the request, start nothing: the
    # request names a step, never a parameter or a value.
    before = list(fc.calls)
    assert not do(action="session", name="set", param="MOT_SPIN_MIN", value=0)[0]
    assert not do(action="session", name="static", minutes="30")[0]
    assert fc.calls == before
    # After a step the motors are free again; in a step they are not.
    assert control.arbiter.calibration is None
    gate = threading.Event()
    fc.read_all_params = lambda: (gate.wait(5), (dict(fc.fc_params), fc.says_it_has))[1]  # type: ignore[method-assign]
    assert control.handle({"action": "session", "name": "save_params"})[0]
    assert control.handle({"action": "run", "motor": "A", "percent": 10, "seconds": 1})[0] is False
    with pytest.raises(ctl.mb.BenchError, match="no motor"):
        control.arbiter.begin_motor()
    gate.set()
    assert do(action="session", name="note", text="props off") == (True, "note written")
    assert control.arbiter.calibration is None
    control.close()


def test_b_sim_f22_the_check_holds_all_six_session_parameters(ses: ModuleType,
                                                              tmp_path: Path) -> None:
    made = Made(ses, tmp_path)
    assert made.session.setup(esc=True) == "logging setup: 4 set; restart the FC"
    assert made.session.run_check().startswith("check: parameters yes")
    # Setup manages SERVO_BLH_TRATE too, so a wrong value there is not "as the session needs".
    made.fc.fc_params["SERVO_BLH_TRATE"] = 0.0
    made.fc.logs = [{3: (3, 3, 20000)}, {3: (3, 3, 24000)}]
    assert made.session.run_check().startswith("check: parameters no")
    assert made.session.status()["check"]["params"] == "no"


def test_b_sim_f28_a_restart_is_known_by_the_answer_or_the_fcs_clock(ses: ModuleType,
                                                                    tmp_path: Path) -> None:
    def made_in(name: str) -> Made:
        folder = tmp_path / name
        folder.mkdir()
        made = Made(ses, folder)
        assert made.session.setup(esc=True) == "logging setup: 4 set; restart the FC"
        return made

    # No answer, and the request did not restart the FC: its clock went on (600 s, then
    # 606 s after the link was opened again). "Restart needed" stays.
    quiet = made_in("quiet")
    quiet.fc.restart_ack, quiet.fc.restarts = None, False
    note, restarted = quiet.session.restart()
    assert restarted is False
    assert note.startswith("restart of the FC not verified: no answer, and the FC's clock"
                           " went on (600 s, then 606 s)")
    assert quiet.session.status()["restart_needed"] is True
    assert quiet.log()[-1][:2] == ("restart FC", "not verified")
    # The link failed in the wait for the answer (a cable does that), and the FC ran on,
    # on its battery. A port that went away is no restart.
    cable = made_in("cable")
    cable.fc.restarts = False

    def gone(command: int, timeout_s: float) -> int | None:
        raise ses.mb.BenchError("the FC link stopped: the port went away")

    cable.fc.wait_command_ack = gone
    note, restarted = cable.session.restart()
    assert restarted is False and "no answer; the link dropped" in note
    assert cable.session.status()["restart_needed"] is True
    # No answer, but the FC's clock started again: it did restart.
    booted = made_in("booted")
    booted.fc.restart_ack = None
    assert booted.session.restart() == (
        "FC restarted (no answer; its clock started again); the link came back after 6 s", True)
    assert booted.session.status()["restart_needed"] is False
    # No answer and no clock to read: nothing is known.
    blind = made_in("blind")
    blind.fc.restart_ack, blind.fc.boot = None, None
    note, restarted = blind.session.restart()
    assert restarted is False and "the FC's clock was not read" in note
    assert blind.session.status()["restart_needed"] is True


def test_b_sim_f28_armed_is_asked_before_each_send(ses: ModuleType, tmp_path: Path) -> None:
    def made_in(name: str) -> Made:
        folder = tmp_path / name
        folder.mkdir()
        return Made(ses, folder)

    def arm(made: Made) -> None:
        made.fc.armed = True

    # The FC becomes armed while every parameter is read (that read can take 40 s): no
    # parameter is sent after it.
    early = made_in("early")
    early.fc.after_list = lambda: arm(early)
    with pytest.raises(ses.mb.BenchError, match="the FC became armed: nothing more was set. 0 set"):
        early.session.setup(esc=True)
    assert early.sets() == []
    assert ("set LOG_DISARMED", "not set", "the FC is armed") in early.log()
    # Armed after the first parameter: that one is set, none after it.
    late = made_in("late")
    late.fc.after_set = lambda: arm(late)
    with pytest.raises(ses.mb.BenchError, match="nothing more was set. 1 set"):
        late.session.setup(esc=True)
    assert late.sets() == [("LOG_DISARMED", 1.0)]
    # The same on the way back, and for the restart request itself.
    back = made_in("back")
    back.session.setup(esc=True)
    sets = len(back.sets())
    back.fc.after_set = lambda: arm(back)
    with pytest.raises(ses.mb.BenchError, match="the FC became armed"):
        back.session.restore()
    assert len(back.sets()) == sets + 1
    commands = [c for c in back.fc.calls if c[0] == "command"]
    with pytest.raises(ses.ArmedError):
        ses.restart_fc(back.fc)
    assert [c for c in back.fc.calls if c[0] == "command"] == commands


class HeartbeatPort:
    """A serial port with an FC that sends one heartbeat, at the open, and then nothing.
    ``base_mode`` None: a heartbeat that does not say whether the FC is armed."""

    target_system, target_component = 1, 1

    def __init__(self, base_mode: int | None) -> None:
        self.base_mode = base_mode
        self.sent: list[tuple[str, object]] = []
        self.closed = False
        outer = self

        class _Mav:
            def heartbeat_send(self, *a: object) -> None: ...
            def command_long_send(self, *a: object) -> None:
                outer.sent.append(("command", a[2]))

            def param_set_send(self, *a: object) -> None:
                outer.sent.append(("param_set", a[2]))

            def param_request_list_send(self, *a: object) -> None:
                outer.sent.append(("param_list", None))

            def param_request_read_send(self, *a: object) -> None:
                outer.sent.append(("param_read", a[2]))

        self.mav = _Mav()

    def wait_heartbeat(self, timeout: float = 0) -> object:
        if self.base_mode is None:
            return object()
        return type("Heartbeat", (), {"base_mode": self.base_mode})()

    def recv_match(self, **_kw: object) -> object:
        time.sleep(0.01)
        return None

    def close(self) -> None:
        self.closed = True


def _link_on(ses: ModuleType, monkeypatch: pytest.MonkeyPatch, ports: list[HeartbeatPort]):  # noqa: ANN202
    from pymavlink import mavutil

    opened = iter(ports)
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *_a, **_k: next(opened))
    return ses.mb.FcLink("made-up-port", 115200)


def test_b_sim_f37_an_fc_that_comes_back_armed_is_armed_from_its_first_heartbeat(
        ses: ModuleType, monkeypatch: pytest.MonkeyPatch) -> None:
    """Finding SIM-F37: the heartbeat that the open waits for is the only one this FC
    sends. Its armed bit is the link's armed state at once, at the first open and after a
    reconnect, so no parameter and no restart goes to an armed FC in the time before the
    next heartbeat. A heartbeat that does not say is "not known", and that is refused too."""
    from pymavlink import mavutil

    armed_bit = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    ports = [HeartbeatPort(81), HeartbeatPort(81 | armed_bit), HeartbeatPort(None)]
    link = _link_on(ses, monkeypatch, ports)
    try:
        assert link.armed is False and ses.armed_reason(link) is None
        link.reconnect(wait_s=5.0)
        assert ports[0].closed and link.armed is True
        with pytest.raises(ses.ArmedError, match="the FC is armed: LOG_DISARMED is not set"):
            ses.write_param(link, "LOG_DISARMED", 1.0, sleep=lambda _s: None)
        with pytest.raises(ses.ArmedError, match="the FC is armed: a restart is not done"):
            ses.restart_fc(link)
        assert "YES" in ses.mb.telemetry_lines(link)[0][1]
        link.reconnect(wait_s=5.0)
        assert link.armed is None
        assert ses.armed_reason(link) == "the FC has not said whether it is armed"
        with pytest.raises(ses.ArmedError, match="has not said whether it is armed"):
            ses.write_param(link, "LOG_DISARMED", 1.0, sleep=lambda _s: None)
        with pytest.raises(ses.ArmedError, match="has not said whether it is armed"):
            ses.restart_fc(link)
        assert "not known" in ses.mb.telemetry_lines(link)[0][1]
        # Only the stream requests reached the two ports: no parameter value, no restart.
        for port in ports[1:]:
            assert {kind for kind, _ in port.sent} == {"command"}
            assert {what for _, what in port.sent} == {ses.mb.MAV_CMD_SET_MESSAGE_INTERVAL}
    finally:
        link.close()
    # The first open reads the same bit.
    first = _link_on(ses, monkeypatch, [HeartbeatPort(81 | armed_bit)])
    try:
        assert first.armed is True
    finally:
        first.close()


def test_b_sim_f37_the_links_waits_end_when_the_console_closes(
        ses: ModuleType, monkeypatch: pytest.MonkeyPatch) -> None:
    """Finding SIM-F37: ``end_waits`` ends each long wait for the FC at its next look: a
    calibration's answer (35 s), the parameter list (40 s) and the port after a restart
    (40 s). The wait for a motor test's answer is not ended (that job stops its motor)."""
    mb = ses.mb
    link = _link_on(ses, monkeypatch, [HeartbeatPort(81)])
    try:
        assert link.wait_command_ack(241, 0.05) is None  # a normal wait, before the end
        threading.Timer(0.1, link.end_waits).start()
        start = time.monotonic()
        with pytest.raises(mb.BenchError, match="the console is closing"):
            link.wait_command_ack(241, 35.0)
        with pytest.raises(mb.BenchError, match="the console is closing"):
            link.read_all_params()
        with pytest.raises(mb.BenchError, match="the console is closing"):
            link.read_params(("LOG_DISARMED",), timeout_s=30.0)
        with pytest.raises(mb.BenchError, match="the console is closing"):
            link.reconnect()
        assert time.monotonic() - start < 3.0
        assert link.wait_command_ack(mb.MAV_CMD_DO_MOTOR_TEST, 0.05) is None
    finally:
        link.close()

