"""B series: control from the motor bench dashboard, ``deploy/bench/bench_control.py``
(decision SIM-D6; findings SIM-F15 and SIM-F16 in DRONE_CONTRACTS_D0.md §11.7).

Fast tier, no FC. The dashboard's buttons can turn a motor and start a calibration, so
the tests hold the limits: a request gets in only with the session's token and from the
session's own page; the calibration requests are a closed list with fixed fields and no
parameter value; a cycle ends at Stop, at a step the FC did not accept and when the page
is silent; one run at a time; every calibration request is a row with the FC's answer.
"""

from __future__ import annotations

import csv
import importlib.util
import json
import sys
import threading
import time
import urllib.error
import urllib.request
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
def ctl() -> ModuleType:
    sys.path.insert(0, str(BENCH))  # bench_control imports motor_bench by its name
    return _load("bench_control")


class BenchFc:
    """The physical boundary: an FC that answers each request as the test says. Its clock
    moves 0.1 s with each snapshot."""

    error = None
    armed = False

    def __init__(self, mb: ModuleType) -> None:
        self.mb = mb
        self.t = 100.0
        self.motor_tests: list[tuple[str, float, float]] = []
        self.motor_acks: list[int | None] = []  # one for each test; then 0 (accepted)
        self.calibrations: list[tuple[str, int | None]] = []
        self.cal_ack: dict[str, int | None] = {}  # default 0 (accepted)
        self.cal = {"accel_step": None, "accel_text": None, "compasses": []}
        self.on_motor_test = lambda: None
        self.gate: threading.Event | None = None

    def snapshot(self):  # noqa: ANN201
        self.t += 0.1
        return self.mb.Snapshot(self.t, 23.9, 12.0, (0, 9000, 0, 0), (30, 41, 30, 30),
                                (1000, 1300, 1000, 1000))

    def motor_test(self, motor: str, percent: float, seconds: float) -> None:
        self.motor_tests.append((motor, percent, seconds))
        self.on_motor_test()

    def wait_ack(self) -> int | None:
        if self.gate is not None:
            self.gate.wait(5)
        done = len(self.motor_tests) - 1
        return self.motor_acks[done] if done < len(self.motor_acks) else 0

    def stop_motor(self, motor: str) -> None:
        self.motor_tests.append((motor, 0.0, 1.0))

    def send_calibration(self, name: str, step: int | None = None) -> int:
        self.calibrations.append((name, step))
        return self.mb.calibration_fields(name, step)[0]

    def wait_command_ack(self, command: int, timeout_s: float) -> int | None:
        return self.cal_ack.get(self.calibrations[-1][0], 0)

    def cal_state(self) -> dict[str, object]:
        return dict(self.cal)

    def silent_s(self) -> float:
        return 0.1

    def sensors(self) -> dict[str, object]:
        return {"gps_fix": None, "gps_sats": None, "baro_hpa": None, "baro_c": None,
                "imu_c": None}

    def read_params(self, names: tuple[str, ...]) -> dict[str, float]:
        return {name: 0.25 for name in names if not name.endswith("_Z")}


class Bench:
    """A controller on a made-up FC, with a clock that only the tool's own waits move.
    While ``page_alive``, the page asks for the state in each wait, as the real one does."""

    def __init__(self, ctl: ModuleType, folder: Path) -> None:
        self.fc = BenchFc(ctl.mb)
        self.now = 0.0
        self.page_alive = True
        self.folder = folder
        self.control = ctl.Controller(self.fc, folder, 2.0, clock=lambda: self.now,
                                      sleep=self._sleep, watch=False)

    def _sleep(self, seconds: float) -> None:
        self.now += seconds
        if self.page_alive:
            self.control.touch()

    def do(self, **payload: object) -> tuple[bool, str]:
        taken = self.control.handle(payload)
        end = time.monotonic() + 5
        while self.control.busy() and time.monotonic() < end:
            time.sleep(0.002)
        assert not self.control.busy()
        return taken

    def rows(self, name: str) -> list[dict[str, str]]:
        with (self.folder / name).open(encoding="utf-8", newline="") as fh:
            return list(csv.DictReader(fh))


def test_b_sim_d6_calibration_requests_are_a_closed_list(ctl: ModuleType) -> None:
    mb = ctl.mb
    # MAV_CMD_PREFLIGHT_CALIBRATION (241): param1 gyro, param3 barometer, param5 the
    # accelerometer (1) or level (2). The FC tests param1 and param3 before param5, so an
    # accelerometer or level request that left one of them at 1 would be another request.
    assert mb.calibration_fields("gyro") == (241, (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert mb.calibration_fields("baro") == (241, (0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0))
    assert mb.calibration_fields("accel") == (241, (0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0))
    assert mb.calibration_fields("level") == (241, (0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0))
    # The compass: every compass, retry on, autosave OFF (param3) so that a person saves
    # the result, and no restart of the FC (param5).
    assert mb.calibration_fields("compass_start") == (42424, (0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert mb.calibration_fields("compass_accept")[0] == 42425
    assert mb.calibration_fields("compass_cancel")[0] == 42426
    # The answer to "place the vehicle ..." names the position that the FC asked for.
    assert mb.calibration_fields("accel_position", 4) == (42429, (4.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                                                  0.0))
    for bad in (("accel_position", 0), ("accel_position", 7), ("accel_position", None),
                ("force_save", None), ("esc", None)):
        with pytest.raises(mb.BenchError):
            mb.calibration_fields(*bad)
    assert set(mb.CALIBRATIONS) == {"gyro", "baro", "accel", "level", "compass_start",
                                    "compass_accept", "compass_cancel"}
    # 76 is the FC's "save the calibration by force" value: no request of this tool has it.
    assert all(76 not in fields for _, fields in mb.CALIBRATIONS.values())
    # No parameter value, arm or mode request is in the control module's source.
    source = (BENCH / "bench_control.py").read_text(encoding="utf-8")
    for forbidden in ("param_set", "set_mode", "arducopter_arm", "COMPONENT_ARM_DISARM",
                      "rc_channels_override", "command_long_send"):
        assert forbidden not in source


def test_b_sim_d6_control_takes_only_this_sessions_page(ctl: ModuleType, tmp_path: Path) -> None:
    dash = _load("bench_dashboard")
    bench = Bench(ctl, tmp_path)
    ui = dash.serve(bench.fc, tmp_path, 18775, bench.control)
    token = bench.control.token
    body = json.dumps({"action": "run", "motor": "B", "percent": 20, "seconds": 1}).encode()

    def post(headers: dict[str, str], data: bytes = body) -> tuple[int, dict[str, object]]:
        request = urllib.request.Request(ui.url + "control", data=data, method="POST",
                                         headers={"Content-Type": "application/json", **headers})
        try:
            with urllib.request.urlopen(request, timeout=5) as res:
                return res.status, json.load(res)
        except urllib.error.HTTPError as err:
            return err.code, {}

    try:
        # Any page in a browser on this computer can send a POST to 127.0.0.1. Without
        # the token, with a wrong one, from another origin or under another host name
        # (an outside name that was pointed at 127.0.0.1), nothing reaches the FC.
        assert post({})[0] == 403
        assert post({"X-Bench-Token": token[:-1] + ("a" if token[-1] != "a" else "b")})[0] == 403
        assert post({"X-Bench-Token": token, "Origin": "https://example.com"})[0] == 403
        assert post({"X-Bench-Token": token, "Host": "bench.example.com:18775"})[0] == 403
        assert post({"X-Bench-Token": token}, b"not json")[0] == 400
        assert post({"X-Bench-Token": token}, b" " * 5000)[0] == 400
        assert bench.fc.motor_tests == []
        # The session's own page: the token, its own origin.
        code, answer = post({"X-Bench-Token": token, "Origin": ui.url.rstrip("/")})
        assert (code, answer["ok"]) == (200, True)
        end = time.monotonic() + 5
        while bench.control.busy() and time.monotonic() < end:
            time.sleep(0.002)
        assert bench.fc.motor_tests == [("B", 20.0, 1.0)]
        # The token is in the window's address and nowhere in what the server gives out.
        assert ui.window_url == f"{ui.url}#k={token}"
        with urllib.request.urlopen(ui.url + "state.json?since=-1", timeout=5) as res:
            text = res.read().decode()
        assert token not in text and json.loads(text)["control"]["enabled"] is True
        # A window from an earlier console shows this one's numbers but holds an old key.
        # The state tells each page whether its key is this session's (SIM-F22).
        assert json.loads(text)["control"]["key_ok"] is False
        for key, ok in ((token, True), ("an-older-sessions-key", False)):
            request = urllib.request.Request(ui.url + "state.json?since=-1",
                                             headers={"X-Bench-Token": key})
            with urllib.request.urlopen(request, timeout=5) as res:
                assert json.load(res)["control"]["key_ok"] is ok
        with urllib.request.urlopen(ui.url, timeout=5) as res:
            assert token not in res.read().decode()
    finally:
        ui.close()
        bench.control.close()


def test_b_sim_d6_a_request_outside_the_limits_starts_nothing(ctl: ModuleType,
                                                             tmp_path: Path) -> None:
    bench = Bench(ctl, tmp_path)
    for payload in (
        {"action": "run", "motor": "E", "percent": 20, "seconds": 1},
        {"action": "run", "motor": "A", "percent": 101, "seconds": 1},
        {"action": "run", "motor": "A", "percent": 20, "seconds": 5.5},
        {"action": "run", "motor": "A", "percent": "20", "seconds": 1},
        {"action": "cycle", "motor": "A", "start": 50, "stop": 10, "step": 10},
        {"action": "cycle", "motor": "A", "start": 10, "stop": 100, "step": 1},
        {"action": "cycle", "motor": "A", "start": 10, "stop": 50, "step": 10, "rest": 0},
        {"action": "calibrate", "name": "force_save"},
        {"action": "calibrate", "name": "accel_position", "step": 9},
        {"action": "arm"},
    ):
        taken, _ = bench.do(**payload)
        assert not taken, payload
    assert bench.fc.motor_tests == [] and bench.fc.calibrations == []
    assert ctl.cycle_steps(10, 50, 20) == [10, 30, 50]
    assert len(ctl.cycle_steps(5, 100, 5)) == ctl.MAX_CYCLE_STEPS
    bench.control.close()


def test_b_sim_d6_a_cycle_ends_when_it_should(ctl: ModuleType, tmp_path: Path) -> None:
    def bench_in(name: str) -> Bench:
        folder = tmp_path / name
        folder.mkdir()
        return Bench(ctl, folder)

    cycle = {"action": "cycle", "motor": "C", "start": 10, "stop": 30, "step": 10,
             "seconds": 1, "rest": 1}
    # To its end: three motor tests, three rows.
    full = bench_in("full")
    assert full.do(**cycle)[0]
    assert full.fc.motor_tests == [("C", 10.0, 1.0), ("C", 20.0, 1.0), ("C", 30.0, 1.0)]
    assert [r["status"] for r in full.rows("motor-runs.csv")] == ["accepted"] * 3
    assert full.control.status()["last"] == "cycle on motor C: 3 steps done"
    # The FC refuses the second step: no third.
    refused = bench_in("refused")
    refused.fc.motor_acks = [0, 4]
    refused.do(**cycle)
    assert len(refused.fc.motor_tests) == 2
    assert [r["status"] for r in refused.rows("motor-runs.csv")] == ["accepted",
                                                                     "refused: failed (4)"]
    assert "Cycle ended at step 2 of 3" in refused.control.status()["last"]
    # Stop on the dashboard in the second step: 0 % for that motor, no third step.
    stopped = bench_in("stopped")
    stopped.fc.on_motor_test = lambda: (len(stopped.fc.motor_tests) == 2
                                        and stopped.control.stop())
    stopped.do(**cycle)
    assert stopped.fc.motor_tests[:2] == [("C", 10.0, 1.0), ("C", 20.0, 1.0)]
    assert set(stopped.fc.motor_tests[2:]) == {("C", 0.0, 1.0)}
    # (Stopped at its first sample, so the row also says that it has no settled reading.)
    assert stopped.rows("motor-runs.csv")[1]["status"].startswith("accepted; stopped")
    assert "stopped from the dashboard" in stopped.control.status()["last"]
    # The page goes silent (its window was closed): nobody could press Stop, so the
    # cycle ends by itself and asks for 0 %.
    # (A 4 s step here, so that the silence passes its limit while the motor runs.)
    silent = bench_in("silent")
    silent.page_alive = False
    silent.do(**{**cycle, "seconds": 4})
    assert silent.fc.motor_tests == [("C", 10.0, 4.0), ("C", 0.0, 1.0)]
    assert f"silent for {ctl.DEADMAN_S:g} s" in silent.control.status()["last"]
    for bench in (full, refused, stopped, silent):
        bench.control.close()


def test_b_sim_d6_one_run_at_a_time(ctl: ModuleType, tmp_path: Path) -> None:
    bench = Bench(ctl, tmp_path)
    bench.fc.gate = threading.Event()  # the FC's answer to the first run waits for this
    assert bench.control.handle({"action": "run", "motor": "A", "percent": 20, "seconds": 1})[0]
    for _ in range(500):
        if bench.fc.motor_tests:
            break
        time.sleep(0.002)
    # The dashboard takes no second run, the keyboard prompt's run is refused, and no
    # calibration starts while a motor runs.
    assert bench.control.handle({"action": "run", "motor": "B", "percent": 20, "seconds": 1}) \
        == (False, "busy: motor A at 20 %")
    assert not bench.control.handle({"action": "calibrate", "name": "gyro"})[0]
    with pytest.raises(ctl.mb.BenchError, match="another run is in progress"):
        ctl.mb.one_run(bench.fc, tmp_path, "B", 20.0, 1.0, arbiter=bench.control.arbiter)
    bench.fc.gate.set()
    bench.do(action="stop")
    assert bench.fc.motor_tests[0] == ("A", 20.0, 1.0)
    assert all(test[0] == "A" for test in bench.fc.motor_tests)
    assert bench.fc.calibrations == []
    bench.control.close()


def test_b_sim_d6_each_calibration_request_is_a_row(ctl: ModuleType, tmp_path: Path) -> None:
    mb = ctl.mb
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control
    # Gyro: the FC's answer comes at the calibration's end; the result's parameters are
    # read back (this made-up FC has no _Z ones: a name without an answer is left out).
    bench.do(action="calibrate", name="gyro")
    # Barometer: this FC refuses it. The row and the page hold the refusal.
    fc.cal_ack["baro"] = 4
    bench.do(action="calibrate", name="baro")
    assert control.status()["results"] == {"gyro": "accepted", "baro": "refused: failed (4)"}
    # The accelerometer: while it runs, no motor and no other calibration.
    bench.do(action="calibrate", name="accel")
    assert control.status()["accel"] == {"active": True, "abandoned": False, "step": None,
                                         "text": None}
    assert bench.do(action="run", motor="A", percent=20, seconds=1) \
        == (False, "a calibration is open (accelerometer): no motor runs until it has ended")
    assert not bench.do(action="calibrate", name="compass_start")[0]
    fc.cal = {"accel_step": 2, "accel_text": "on its LEFT side", "compasses": []}
    assert control.status()["accel"] == {"active": True, "abandoned": False, "step": 2,
                                         "text": "on its LEFT side"}
    bench.do(action="calibrate", name="accel_position", step=2)
    # The FC reports the end later, and repeats it each second: one row.
    fc.cal = {"accel_step": mb.ACCEL_SUCCESS, "accel_text": "done", "compasses": []}
    control.watch_once()
    control.watch_once()
    assert control.status()["results"]["accel"] == "done"
    assert control.status()["accel"]["active"] is False
    # The compass: the FC's report is logged; a person saves it.
    bench.do(action="calibrate", name="compass_start")
    fc.cal = {"accel_step": None, "accel_text": None, "compasses": [
        {"id": 0, "status": "success", "done": True, "pct": 100, "fitness": 6.4,
         "offsets": [31.5, -112.0, 58.2]}]}
    control.watch_once()
    control.watch_once()
    assert control.status()["compass"]["phase"] == "report"
    assert control.status()["results"]["compass"] == "ready to save"
    # SIM-F17: with the report in and not yet saved or cancelled, the calibration is
    # still open on the FC. No motor from the dashboard, none from the prompt.
    assert bench.do(action="run", motor="A", percent=20, seconds=1) \
        == (False, "a calibration is open (compass): no motor runs until it has ended")
    with pytest.raises(mb.BenchError, match="a calibration is open \\(compass\\)"):
        mb.one_run(fc, tmp_path, "A", 20.0, 1.0, arbiter=control.arbiter)
    bench.do(action="calibrate", name="compass_accept")
    assert control.status()["compass"] == {"phase": "idle", "compasses": []}
    assert control.status()["results"]["compass"] == "saved"
    assert fc.calibrations == [("gyro", None), ("baro", None), ("accel", None),
                               ("accel_position", 2), ("compass_start", None),
                               ("compass_accept", None)]
    assert fc.motor_tests == []
    log = [(r["action"], r["fc_answer"], r["detail"]) for r in bench.rows("calibration-log.csv")]
    assert log == [
        ("gyro", "accepted", "INS_GYROFFS_X 0.25; INS_GYROFFS_Y 0.25"),
        ("baro", "refused: failed (4)", ""),
        ("accel", "accepted", ""),
        ("accel_position 2", "accepted", ""),
        ("accel result", "done", "INS_ACCOFFS_X 0.25; INS_ACCOFFS_Y 0.25; INS_ACCSCAL_X 0.25;"
                                 " INS_ACCSCAL_Y 0.25"),
        ("compass_start", "accepted", ""),
        ("compass 0 result", "success", "fitness 6.4; offsets [31.5, -112.0, 58.2]"),
        ("compass_accept", "accepted", ""),
    ]
    # After the save nothing is open: a run from the prompt goes through.
    assert mb.one_run(fc, tmp_path, "A", 20.0, 1.0, sleep=lambda _s: None,
                      arbiter=control.arbiter) == "accepted"
    control.close()


def test_b_sim_f17_abandon_ends_the_waiting_not_the_lock(ctl: ModuleType, tmp_path: Path) -> None:
    mb = ctl.mb
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control
    bench.do(action="calibrate", name="accel")
    fc.cal = {"accel_step": 3, "accel_text": "on its RIGHT side", "compasses": []}
    # MAVLink has no request that cancels the FC's accelerometer calibration, so
    # "Abandon" cannot end it there. This side stops asking for positions; the FC may
    # still be in the calibration, so motors and calibrations stay locked.
    assert bench.do(action="calibrate", name="accel_abandon")[0]
    assert control.status()["accel"] == {"active": True, "abandoned": True, "step": None,
                                         "text": None}
    assert not bench.do(action="run", motor="A", percent=20, seconds=1)[0]
    assert not bench.do(action="calibrate", name="gyro")[0]
    assert not bench.do(action="calibrate", name="accel_position", step=3)[0]
    with pytest.raises(mb.BenchError, match="a calibration is open \\(accelerometer\\)"):
        mb.one_run(fc, tmp_path, "A", 20.0, 1.0, arbiter=control.arbiter)
    assert fc.motor_tests == [] and fc.calibrations == [("accel", None)]
    # The FC's own report of the end (here: failed) is what opens the lock.
    fc.cal = {"accel_step": mb.ACCEL_FAILED, "accel_text": "failed", "compasses": []}
    control.watch_once()
    assert control.status()["accel"]["active"] is False
    assert bench.do(action="run", motor="A", percent=20, seconds=1)[0]
    assert [r["action"] for r in bench.rows("calibration-log.csv")] == [
        "accel", "accel abandoned", "accel result"]
    control.close()


def test_b_sim_f17_the_prompt_and_the_dashboard_share_the_lock(ctl: ModuleType,
                                                             tmp_path: Path) -> None:
    mb = ctl.mb
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control
    # A run typed at the prompt is in progress (its motor test waits for the FC's
    # answer): the dashboard starts no calibration and no run.
    fc.gate = threading.Event()
    typed = threading.Thread(target=mb.one_run, args=(fc, tmp_path, "D", 30.0, 1.0),
                             kwargs={"sleep": lambda _s: None, "arbiter": control.arbiter})
    typed.start()
    for _ in range(500):
        if fc.motor_tests:
            break
        time.sleep(0.002)
    assert control.handle({"action": "calibrate", "name": "gyro"}) \
        == (False, "a motor run is in progress: no calibration until it ends")
    assert control.handle({"action": "run", "motor": "A", "percent": 20, "seconds": 1}) \
        == (False, "another run is in progress")
    fc.gate.set()
    typed.join(5)
    fc.gate = None
    assert fc.calibrations == [] and fc.motor_tests == [("D", 30.0, 1.0)]
    # A calibration whose answer has not come yet (the gyro's comes at its end): no run
    # from the prompt.
    answer = threading.Event()
    wait = fc.wait_command_ack
    fc.wait_command_ack = lambda command, timeout_s: (answer.wait(5), wait(command, timeout_s))[1]
    assert control.handle({"action": "calibrate", "name": "gyro"})[0]
    with pytest.raises(mb.BenchError, match="a calibration is open \\(calibration: gyro\\)"):
        mb.one_run(fc, tmp_path, "A", 20.0, 1.0, arbiter=control.arbiter)
    answer.set()
    bench.do(action="stop")
    assert mb.one_run(fc, tmp_path, "A", 20.0, 1.0, sleep=lambda _s: None,
                      arbiter=control.arbiter) == "accepted"
    control.close()


def test_b_sim_f22_stop_between_two_steps_starts_no_motor(ctl: ModuleType, tmp_path: Path) -> None:
    # Stop arrives after the rest's last look and before the next step. The clock is the
    # boundary: the press happens inside the first clock read at or past the rest's end.
    fc = BenchFc(ctl.mb)
    now, rest_end, pressed = [0.0], [], []

    def sleep(seconds: float) -> None:
        if seconds == 0.05 and not rest_end:  # the rest's first wait
            rest_end.append(now[0] + 1.0)
        control.touch()  # the page asks for the state; this reads the clock before it moves
        now[0] += seconds

    def clock() -> float:
        if rest_end and now[0] >= rest_end[0] and not pressed:
            pressed.append(True)
            control.stop()
        return now[0]

    control = ctl.Controller(fc, tmp_path, 2.0, clock=clock, sleep=sleep, watch=False)
    try:
        assert control.handle({"action": "cycle", "motor": "C", "start": 10, "stop": 30,
                               "step": 10, "seconds": 1, "rest": 1})[0]
        end = time.monotonic() + 5
        while control.busy() and time.monotonic() < end:
            time.sleep(0.002)
        assert not control.busy() and pressed
        # The first step ran to its end; the second was never asked for.
        assert [t for t in fc.motor_tests if t[1] > 0] == [("C", 10.0, 1.0)]
        assert control.status()["last"] == ("motor C at 10 %: accepted. Cycle ended before step"
                                            " 2 of 3 (stopped from the dashboard)")
        # One run, stopped before its job began: nothing is sent.
        sent = len(fc.motor_tests)
        control._abort.set()
        control._run_job("A", [20.0], 1.0, 0.0, False)
        assert len(fc.motor_tests) == sent
        assert control.status()["last"] == ("motor A at 20 %: not started"
                                            " (stopped from the dashboard)")
    finally:
        control.close()


def test_b_sim_f27_a_start_with_no_answer_keeps_the_lock(ctl: ModuleType, tmp_path: Path) -> None:
    mb = ctl.mb
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control
    # The accelerometer's start got no answer. The FC may have taken it and be in the
    # calibration, so the lock is held as for a start that it accepted.
    fc.cal_ack["accel"] = None
    assert bench.do(action="calibrate", name="accel")[0]
    assert control.status()["accel"]["active"] is True
    assert control.status()["results"]["accel"] == ctl.UNSURE
    assert control.status()["last"] == f"calibration accel: {ctl.UNSURE}"
    assert control.arbiter.calibration == "accelerometer"
    assert not bench.do(action="run", motor="A", percent=20, seconds=1)[0]
    assert not bench.do(action="calibrate", name="gyro")[0]
    with pytest.raises(mb.BenchError, match="a calibration is open \\(accelerometer\\)"):
        mb.one_run(fc, tmp_path, "A", 20.0, 1.0, arbiter=control.arbiter)
    assert fc.motor_tests == []
    # The FC's own report of the end opens it.
    fc.cal = {"accel_step": mb.ACCEL_FAILED, "accel_text": "failed", "compasses": []}
    control.watch_once()
    assert control.arbiter.calibration is None
    # The compass start with no answer: locked, and its cancel (accepted) opens it.
    fc.cal = {"accel_step": None, "accel_text": None, "compasses": []}
    fc.cal_ack["compass_start"] = None
    assert bench.do(action="calibrate", name="compass_start")[0]
    assert control.status()["compass"]["phase"] == "running"
    assert control.arbiter.calibration == "compass"
    assert not bench.do(action="run", motor="A", percent=20, seconds=1)[0]
    assert fc.motor_tests == []
    assert bench.do(action="calibrate", name="compass_cancel")[0]
    assert control.arbiter.calibration is None
    # A request that opens nothing on the FC (gyro) holds nothing when it is not answered.
    fc.cal_ack["gyro"] = None
    assert bench.do(action="calibrate", name="gyro")[0]
    assert control.status()["results"]["gyro"] == "no answer"
    assert control.arbiter.calibration is None
    assert bench.do(action="run", motor="A", percent=20, seconds=1)[0]
    rows = bench.rows("calibration-log.csv")
    assert [(r["action"], r["fc_answer"], r["detail"]) for r in rows[:1]] == [
        ("accel", "no answer", "the lock stays")]
    control.close()


def test_b_sim_f27_the_link_that_fails_after_a_start_keeps_the_lock(ctl: ModuleType,
                                                                    tmp_path: Path) -> None:
    mb = ctl.mb
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control

    def dead(command: int, timeout_s: float) -> int | None:
        raise mb.BenchError("the link to the FC stopped")

    fc.wait_command_ack = dead  # the request went out, then the link failed
    assert bench.do(action="calibrate", name="accel")[0]
    assert fc.calibrations == [("accel", None)]
    assert control.arbiter.calibration == "accelerometer"
    assert control.status()["last"] == f"the link to the FC stopped; {ctl.UNSURE}"
    control.close()


def test_b_sim_f27_the_console_end_stops_the_motor_and_waits_for_the_job(
        ctl: ModuleType, tmp_path: Path) -> None:
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control
    # The FC's answer to the motor test is late: the job is in its wait when "q" comes.
    fc.gate = threading.Event()
    assert control.handle({"action": "run", "motor": "A", "percent": 20, "seconds": 2})[0]
    end = time.monotonic() + 5
    while not fc.motor_tests and time.monotonic() < end:
        time.sleep(0.002)
    assert fc.motor_tests == [("A", 20.0, 2.0)] and control.busy()
    threading.Timer(0.2, fc.gate.set).start()  # the answer comes 0.2 s after the close began
    note = control.close()
    # close asked for 0 % at once and came back only when the job had ended; the job
    # asked for 0 % again at its first look, so nothing of it is left on the link.
    assert note == "asked for 0 % on motor A"
    assert not control.busy()
    assert fc.motor_tests == [("A", 20.0, 2.0), ("A", 0.0, 1.0), ("A", 0.0, 1.0)]
    # Stopped at its first sample, so the row holds no settled reading.
    assert bench.rows("motor-runs.csv")[0]["status"] == "accepted; stopped; no fresh telemetry"
    # With nothing running, the end sends nothing.
    assert control.close() == "" and len(fc.motor_tests) == 3


def test_b_sim_f28_a_cycle_of_one_step_stops_at_a_silent_page(ctl: ModuleType,
                                                             tmp_path: Path) -> None:
    # "From" equal to "to" is a valid cycle with one step. It is a cycle: with the page
    # silent, nobody can press Stop, so it ends by itself and asks for 0 %.
    bench = Bench(ctl, tmp_path)
    bench.page_alive = False
    assert bench.do(action="cycle", motor="C", start=20, stop=20, step=10, seconds=4, rest=1)[0]
    assert bench.fc.motor_tests == [("C", 20.0, 4.0), ("C", 0.0, 1.0)]
    assert bench.rows("motor-runs.csv")[0]["status"].startswith("accepted; stopped")
    assert f"silent for {ctl.DEADMAN_S:g} s" in bench.control.status()["last"]
    bench.control.close()


def test_b_sim_f28_the_fcs_report_does_not_open_the_lock_in_a_job(ctl: ModuleType,
                                                                 tmp_path: Path) -> None:
    mb = ctl.mb
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control
    bench.do(action="calibrate", name="accel")
    fc.cal = {"accel_step": 1, "accel_text": "level", "compasses": []}
    gate = threading.Event()

    def slow(command: int, timeout_s: float) -> int | None:
        gate.wait(5)  # the FC's answer to "position 1 taken" is late
        return 0

    fc.wait_command_ack = slow
    assert control.handle({"action": "calibrate", "name": "accel_position", "step": 1})[0]
    end = time.monotonic() + 5
    while len(fc.calibrations) < 2 and time.monotonic() < end:
        time.sleep(0.002)
    assert control.busy()
    # The FC's report of the end comes while that job is still on the link. The
    # accelerometer state ends; the job's own mark on the lock stays until the job ends.
    fc.cal = {"accel_step": mb.ACCEL_SUCCESS, "accel_text": "done", "compasses": []}
    control.watch_once()
    assert control.status()["accel"]["active"] is False
    assert control.arbiter.calibration == "calibration: accel position"
    with pytest.raises(mb.BenchError, match="a calibration is open"):
        mb.one_run(fc, tmp_path, "A", 20.0, 1.0, arbiter=control.arbiter)
    assert fc.motor_tests == []
    gate.set()
    while control.busy() and time.monotonic() < end:
        time.sleep(0.002)
    assert control.arbiter.calibration is None
    assert bench.do(action="run", motor="A", percent=20, seconds=1)[0]
    control.close()


def test_b_sim_f28_a_failed_read_back_does_not_lose_the_row(ctl: ModuleType,
                                                           tmp_path: Path) -> None:
    mb = ctl.mb
    bench = Bench(ctl, tmp_path)
    fc, control = bench.fc, bench.control

    def no_read(names: tuple[str, ...]) -> dict[str, float]:
        raise mb.BenchError("the FC link stopped: no parameter came")

    fc.read_params = no_read
    # The FC accepted the gyro calibration; the read-back of its result failed.
    assert bench.do(action="calibrate", name="gyro")[0]
    assert control.status()["results"]["gyro"] == "accepted"
    # The same for the accelerometer's end, which the FC reports by itself.
    bench.do(action="calibrate", name="accel")
    fc.cal = {"accel_step": mb.ACCEL_SUCCESS, "accel_text": "done", "compasses": []}
    control.watch_once()
    assert control.status()["results"]["accel"] == "done"
    rows = bench.rows("calibration-log.csv")
    assert [(r["action"], r["fc_answer"], r["detail"]) for r in rows] == [
        ("gyro", "accepted", "read-back failed: the FC link stopped: no parameter came"),
        ("accel", "accepted", ""),
        ("accel result", "done", "read-back failed: the FC link stopped: no parameter came"),
    ]
    control.close()


class SlowFc(BenchFc):
    """An FC that does not answer: each wait lasts until ``end_waits`` (as the real link's
    do), or, when ``stubborn``, until the test opens ``gate``. ``after_close`` is every
    call that reached the link after its ``close``."""

    def __init__(self, mb: ModuleType, stubborn: bool = False) -> None:
        super().__init__(mb)
        self.stubborn = stubborn
        self.ended = threading.Event()
        self.gate = threading.Event()
        self.waiting = threading.Event()
        self.closed = False
        self.closed_while_busy: list[bool] = []
        self.after_close: list[str] = []
        self.busy = lambda: False

    def end_waits(self) -> None:
        self.ended.set()

    def _wait(self, what: str) -> None:
        if self.closed:
            self.after_close.append(what)
        self.waiting.set()
        if self.stubborn:
            self.gate.wait(20)
        elif self.ended.wait(20):
            raise self.mb.BenchError("ended: the console is closing")
        if self.closed:
            self.after_close.append(f"{what}, after its wait")

    def wait_command_ack(self, command: int, timeout_s: float) -> int | None:
        self._wait("answer")
        return None

    def read_all_params(self) -> tuple[dict[str, float], int]:
        self._wait("parameter list")
        return {}, 0

    def reconnect(self) -> float:
        self._wait("reconnect")
        return 0.0

    def close(self) -> None:
        self.closed_while_busy.append(self.busy())
        self.closed = True


def _slow_bench(ctl: ModuleType, folder: Path, stubborn: bool = False):  # noqa: ANN202
    fc = SlowFc(ctl.mb, stubborn)
    control = ctl.Controller(fc, folder, 2.0, watch=False)
    fc.busy = control.busy
    return fc, control


@pytest.mark.parametrize("payload", [
    {"action": "calibrate", "name": "gyro"},       # waits 35 s for its answer
    {"action": "session", "name": "setup"},        # reads every parameter: 40 s
    {"action": "session", "name": "reconnect"},    # waits 40 s for the port
])
def test_b_sim_f37_the_console_end_ends_a_long_job_before_the_link_closes(
        ctl: ModuleType, tmp_path: Path, payload: dict[str, object]) -> None:
    """Finding SIM-F37: at the console's end a job that waits for the FC is ended, its end
    is waited for, and only then the link closes. Nothing of the job reaches the link
    after the close."""
    fc, control = _slow_bench(ctl, tmp_path)
    assert control.handle(payload)[0]
    assert fc.waiting.wait(5) and control.busy()
    start = time.monotonic()
    assert ctl.mb.end_console(control, None, fc) is True
    assert time.monotonic() - start < 3.0
    assert fc.closed_while_busy == [False] and not control.busy()
    assert fc.after_close == []


def test_b_sim_f37_a_job_that_does_not_end_keeps_the_link_open(
        ctl: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
        capsys: pytest.CaptureFixture[str]) -> None:
    """Finding SIM-F37: a job that is still in a call when the wait for it runs out keeps
    the link: the console does not close a port that a job is on."""
    monkeypatch.setattr(ctl, "CLOSE_WAIT_S", 0.2)
    fc, control = _slow_bench(ctl, tmp_path, stubborn=True)
    assert control.handle({"action": "session", "name": "save_params"})[0]
    assert fc.waiting.wait(5)
    try:
        assert ctl.mb.end_console(control, None, fc) is False
        assert not fc.closed and control.busy()
        said = capsys.readouterr().out
        assert "its job did not end in time" in said
        assert "the FC link is left open: the dashboard's job is still on it" in said
    finally:
        fc.gate.set()
    end = time.monotonic() + 5
    while control.busy() and time.monotonic() < end:
        time.sleep(0.002)
    assert not control.busy() and fc.after_close == []

