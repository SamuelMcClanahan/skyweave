"""B series: the motor bench console, ``deploy/bench/motor_bench.py`` (decision SIM-D4;
findings SIM-F10, SIM-F12 and SIM-F13 in DRONE_CONTRACTS_D0.md §11.7).

Fast tier, no FC. The console is the one place in the repository that can turn a motor
on a real FC, so the tests hold its limits: the only motor command is a motor test in
percent, for one motor, with a time limit of at most 5 s; a typed line outside those
limits starts nothing; the session parameters are compared, never set. The calibration
requests of SIM-D6 and the dashboard's control are held in ``test_b_bench_control.py``.

SIM-F13 (the review of 2026-12-18): a record must not say more than was seen. A value
that is not fresh is missing; a run counts only with the FC's answer; "the FC writes a
log" needs a log that grew; a session file is never written over.
"""

from __future__ import annotations

import csv
import importlib.util
import inspect
import sys
import threading
import time
from pathlib import Path
from types import ModuleType

import pytest

TOOL = Path(__file__).resolve().parents[2] / "deploy" / "bench" / "motor_bench.py"


@pytest.fixture(scope="module")
def tool() -> ModuleType:
    spec = importlib.util.spec_from_file_location("motor_bench", TOOL)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class ScriptedLink:
    """The physical boundary: an FC that answers a motor test as the test says, and whose
    telemetry is fresh or not. Its clock moves 0.1 s with each snapshot."""

    def __init__(self, tool: ModuleType, ack: int | None, telemetry: bool) -> None:
        self.tool, self.ack, self.telemetry = tool, ack, telemetry
        self.t = 100.0
        self.sent: list[tuple[str, float, float]] = []

    def snapshot(self):  # noqa: ANN201
        self.t += 0.1
        if not self.telemetry:
            return self.tool.Snapshot(self.t)
        return self.tool.Snapshot(self.t, 23.9, 12.0, (0, 9000, 0, 0), (30, 41, 30, 30),
                                  (1000, 1300, 1000, 1000))

    def motor_test(self, motor: str, percent: float, seconds: float) -> None:
        self.sent.append((motor, percent, seconds))

    def wait_ack(self) -> int | None:
        return self.ack

    def stop_motor(self, motor: str) -> None:
        self.sent.append((motor, 0.0, 1.0))


def rows(folder: Path) -> list[dict[str, str]]:
    with (folder / "motor-runs.csv").open(encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def test_b_the_only_motor_command_is_a_limited_motor_test(tool: ModuleType) -> None:
    # MAV_CMD_DO_MOTOR_TEST: motor 3 of the test order, throttle type 0 (percent), 40 %,
    # 4 s, one motor. The FC ends the run at the time limit by itself.
    assert tool.MAV_CMD_DO_MOTOR_TEST == 209
    assert tool.motor_test_fields("C", 40.0, 4.0) == (3.0, 0.0, 40.0, 4.0, 1.0, 0.0, 0.0)
    for bad in (("E", 40.0, 4.0), ("A", 101.0, 4.0), ("A", -1.0, 4.0),
                ("A", 40.0, tool.MAX_RUN_S + 0.1), ("A", 40.0, 0.0)):
        with pytest.raises(tool.BenchError):
            tool.motor_test_fields(*bad)
    # The limit is a load-bearing constant: at 5 s it holds, above it nothing is built.
    assert tool.MAX_RUN_S == 5.0
    assert tool.motor_test_fields("A", 40.0, 5.0)[3] == 5.0


def test_b_a_typed_line_is_checked_before_anything_is_sent(tool: ModuleType) -> None:
    assert tool.parse_run("a 20", 4.0) == ("A", 20.0, 4.0)
    assert tool.parse_run("D 55.5 2", 4.0) == ("D", 55.5, 2.0)
    for bad in ("A", "A x", "A 20 9", "E 20", "A 150", "A 20 1 1"):
        with pytest.raises(tool.BenchError):
            tool.parse_run(bad, 4.0)


def test_b_no_parameter_write_and_no_arm_in_the_source(tool: ModuleType) -> None:
    # The link sends what its docstring lists. A parameter write, an arm or a mode change
    # would be one of these calls; none is in the file.
    source = inspect.getsource(tool)
    for forbidden in ("param_set", "set_mode", "arducopter_arm", "COMPONENT_ARM_DISARM",
                      "rc_channels_override", "set_position_target"):
        assert forbidden not in source


def test_b_run_row_is_the_settled_half_of_the_run(tool: ModuleType) -> None:
    # A 4 s run from t = 10: speed-up in the first second, then 12000 rpm; the row holds
    # the settled speed, the lowest voltage and the highest current of the run.
    samples = []
    for i in range(60):
        t = 10.0 + i * 0.1
        running = t < 14.0
        rpm = min(12000, int(12000 * (t - 10.0))) if running else 0
        samples.append(tool.Snapshot(t, 24.6 - (1.2 if running else 0.0),
                                     14.0 if running else 0.4, (0, 0, rpm, 0), (31, 30, 44, 30),
                                     (1000, 1000, 1400 if running else 1000, 1000)))
    row = tool.run_summary(samples, 10.0, 4.0)
    assert row["rpm"] == 12000
    assert row["volts_min"] == pytest.approx(23.4)
    assert row["amps_max"] == 14.0
    assert row["esc_temp_max"] == 44
    assert row["pwm"] == 1400
    # No ESC telemetry: the row says so with an empty cell, not a zero.
    blind = [tool.Snapshot(s.t, s.volts, s.amps, (), (), s.pwm) for s in samples]
    assert tool.run_summary(blind, 10.0, 4.0)["rpm"] == ""


def test_b_session_parameters_are_compared_not_assumed(tool: ModuleType) -> None:
    want = dict(tool.SESSION_PARAMS)
    lines, ok = tool.param_report({k: float(v) for k, v in want.items()})
    assert ok and all(line.rstrip().endswith("ok") for line in lines)
    off = {k: float(v) for k, v in want.items()}
    off["LOG_DISARMED"] = 0.0
    del off["SERIAL5_PROTOCOL"]
    lines, ok = tool.param_report(off)
    assert not ok
    assert any("LOG_DISARMED" in ln and "NOT the runbook's 1" in ln for ln in lines)
    assert any("SERIAL5_PROTOCOL" in ln and "no answer" in ln for ln in lines)


def test_b_sim_f13_a_value_that_is_not_fresh_is_missing(tool: ModuleType) -> None:
    values = {"volts": 24.1, "amps": 9.0, "rpm": (0, 9000, 0, 0), "esc_temp": (30, 41, 30, 30),
              "pwm": (1000, 1300, 1000, 1000), "attitude": (1.0, -2.0, 90.0)}
    rx = {"SYS_STATUS": 50.0, "ESC_TELEMETRY_1_TO_4": 50.0, "SERVO_OUTPUT_RAW": 50.0,
          "ATTITUDE": 50.0}
    live = tool.fresh_snapshot(50.0 + tool.STALE_S, 40.0, values, rx)
    assert (live.volts, live.rpm, live.pwm) == (24.1, (0, 9000, 0, 0), (1000, 1300, 1000, 1000))
    assert live.fresh
    # Just past the limit the last run's numbers are gone: the limit discriminates.
    stale = tool.fresh_snapshot(50.0 + tool.STALE_S + 0.01, 40.0, values, rx)
    assert (stale.volts, stale.amps, stale.rpm, stale.esc_temp, stale.pwm, stale.attitude) == (
        None, None, (), (), (), None)
    assert not stale.fresh
    # Each kind has its own clock: the battery goes on, the ESC telemetry stopped.
    rx["SYS_STATUS"] = 60.0
    mixed = tool.fresh_snapshot(60.1, 40.0, values, rx)
    assert mixed.volts == 24.1 and mixed.rpm == ()


def test_b_sim_f13_no_new_telemetry_gives_no_readings_in_the_row(
    tool: ModuleType, tmp_path: Path
) -> None:
    link = ScriptedLink(tool, ack=0, telemetry=False)
    status = tool.one_run(link, tmp_path, "B", 30.0, 1.0, sleep=lambda _s: None)
    assert status == "accepted; no fresh telemetry"
    (row,) = rows(tmp_path)
    assert row["status"] == status
    assert (row["rpm"], row["volts_min"], row["amps_max"], row["pwm"], row["samples"]) == (
        "", "", "", "", "0")


def test_b_sim_f13_a_refused_motor_test_is_not_a_run(tool: ModuleType, tmp_path: Path) -> None:
    link = ScriptedLink(tool, ack=4, telemetry=True)  # MAV_RESULT_FAILED
    status = tool.one_run(link, tmp_path, "B", 30.0, 1.0, sleep=lambda _s: None)
    assert status == "refused: failed (4)"
    (row,) = rows(tmp_path)
    # The fresh telemetry of a motor at rest does not enter the row of a refused run.
    assert (row["status"], row["rpm"], row["volts_min"], row["samples"]) == (status, "", "", "0")
    assert not (tmp_path / "motor-raw.csv").exists()
    assert link.sent == [("B", 30.0, 1.0)]


def test_b_sim_f13_an_unanswered_motor_test_says_so(tool: ModuleType, tmp_path: Path) -> None:
    link = ScriptedLink(tool, ack=None, telemetry=True)
    status = tool.one_run(link, tmp_path, "B", 30.0, 1.0, sleep=lambda _s: None)
    assert status == "no answer"
    (row,) = rows(tmp_path)
    # The motor may have turned, so the samples are kept, under that status.
    assert (row["status"], row["rpm"]) == ("no answer", "9000")
    accepted = ScriptedLink(tool, ack=0, telemetry=True)
    assert tool.one_run(accepted, tmp_path, "B", 30.0, 1.0, sleep=lambda _s: None) == "accepted"


def test_b_sim_f13_logging_is_yes_only_with_a_log_that_grew(tool: ModuleType) -> None:
    old = {7: (7, 7, 40000)}
    assert tool.log_verdict(old, {7: (7, 7, 40000)})[0] == "unverified"
    assert tool.log_verdict({}, {7: (7, 7, 40000)})[0] == "unverified"
    assert tool.log_verdict(old, {7: (7, 7, 40001)})[0] == "yes"
    assert tool.log_verdict(old, {8: (8, 8, 100)})[0] == "yes"
    assert tool.log_verdict(old, {})[0] == "no"


def test_b_sim_f13_a_session_file_is_never_written_over(tool: ModuleType, tmp_path: Path) -> None:
    assert tool.next_session_path(tmp_path).name == "motor-session-01.tlog"
    for name in ("motor-session-01.tlog", "motor-session-03.tlog", "motor-session-x.tlog"):
        (tmp_path / name).write_bytes(b"kept")
    path = tool.next_session_path(tmp_path)
    assert path.name == "motor-session-04.tlog"
    # The link creates the file exclusively: a name that exists is an error, not a loss.
    assert '.open("xb")' in inspect.getsource(tool.FcLink)
    with pytest.raises(FileExistsError):
        (tmp_path / "motor-session-03.tlog").open("xb")
    assert (tmp_path / "motor-session-03.tlog").read_bytes() == b"kept"


class DeadConnection:
    """A serial port whose cable was pulled after the first heartbeat."""

    target_system, target_component = 1, 1

    class _Mav:
        def command_long_send(self, *a: object) -> None: ...
        def heartbeat_send(self, *a: object) -> None: ...

    mav = _Mav()

    def wait_heartbeat(self, timeout: float = 0) -> object:
        return object()

    def recv_match(self, **_kw: object) -> object:
        raise OSError("device not configured")

    def close(self) -> None: ...


class ParamConnection(DeadConnection):
    """An FC that answers each parameter read with the value it holds at that moment."""

    def __init__(self) -> None:
        import queue

        self.value = 0.0
        self.answers: queue.Queue[object] = queue.Queue()
        outer = self

        class _Mav(DeadConnection._Mav):
            def param_request_read_send(self, _s: int, _c: int, name: bytes, _i: int) -> None:
                outer.answers.put(_ParamValue(name.decode(), outer.value))

        self.mav = _Mav()

    def recv_match(self, **_kw: object) -> object:
        import queue

        try:
            return self.answers.get(timeout=0.02)
        except queue.Empty:
            return None


class _ParamValue:
    def __init__(self, name: str, value: float) -> None:
        self.param_id, self.param_value = name, value

    def get_type(self) -> str:
        return "PARAM_VALUE"

    def get_msgbuf(self) -> bytes:
        return b""


def test_b_sim_f17_a_parameter_read_gives_the_answer_to_this_request(tool: ModuleType) -> None:
    # Two calibrations, one after the other: the read-back after the second must hold
    # the second's value, not the first's from the link's memory. And a name that gets
    # no answer now is missing, though an earlier read had one.
    conn = ParamConnection()
    link = tool.FcLink("made-up", 115200, conn=conn)
    try:
        conn.value = 0.011
        assert link.read_params(("INS_GYROFFS_X",)) == {"INS_GYROFFS_X": pytest.approx(0.011)}
        conn.value = -0.004
        assert link.read_params(("INS_GYROFFS_X",)) == {"INS_GYROFFS_X": pytest.approx(-0.004)}
        conn.mav.param_request_read_send = lambda *a: None  # the FC stops answering
        assert link.read_params(("INS_GYROFFS_X",), timeout_s=0.2) == {}
    finally:
        link.close()


def test_b_sim_f13_a_dead_link_is_an_error_not_old_numbers(tool: ModuleType) -> None:
    link = tool.FcLink("pulled", 115200, conn=DeadConnection())
    try:
        end = time.monotonic() + 2.0
        while link.error is None and time.monotonic() < end:
            time.sleep(0.01)
        with pytest.raises(tool.BenchError, match="the FC link stopped: OSError"):
            link.snapshot()
        with pytest.raises(tool.BenchError):
            link.motor_test("A", 10.0, 1.0)
    finally:
        link.close()


def test_b_sim_f22_outputs_are_named_from_the_fcs_own_functions(tool: ModuleType) -> None:
    frame = {"FRAME_CLASS": 1.0, "FRAME_TYPE": 1.0}

    def letters(functions: tuple[float, ...]) -> list[object] | None:
        named = tool.output_motors(
            {**frame, **dict(zip(tool.OUTPUT_FUNCTIONS, functions, strict=True))})
        return named and [o and (o["letter"], o["place"]) for o in named]

    # The default outputs. Test letters go clockwise from the front right, so they are not
    # the motor numbers: on Samuel's FC letters A, B, C, D turned outputs 1, 4, 2, 3.
    assert letters((33.0, 34.0, 35.0, 36.0)) == [("A", "front right"), ("C", "rear left"),
                                                 ("D", "front left"), ("B", "rear right")]
    # The remap of SIM-D9: the names move with the functions.
    assert letters((36.0, 34.0, 33.0, 35.0)) == [("B", "rear right"), ("C", "rear left"),
                                                 ("A", "front right"), ("D", "front left")]
    # An output with no motor of the four has no name; the others keep theirs.
    assert letters((33.0, 0.0, 35.0, 37.0)) == [("A", "front right"), None,
                                                ("D", "front left"), None]
    # A value that is missing, or another frame: no motor is named at all.
    assert tool.output_motors({**frame, "SERVO1_FUNCTION": 33.0}) is None
    assert tool.output_motors({"FRAME_CLASS": 1.0, "FRAME_TYPE": 0.0,
                               **dict.fromkeys(tool.OUTPUT_FUNCTIONS, 33.0)}) is None


def test_b_sim_f27_record_rows_from_several_threads_stay_whole(tool: ModuleType,
                                                               tmp_path: Path) -> None:
    # The page's requests come on several threads: a note and a run's row may be written
    # at the same moment. The file gets one header and every row whole.
    path = tmp_path / "session-log.csv"
    header = ["t", "action", "detail"]
    start = threading.Barrier(16)

    def writer(n: int) -> None:
        start.wait()
        for i in range(40):
            tool._append(path, header, [[n, i, "x" * 200]])

    threads = [threading.Thread(target=writer, args=(n,)) for n in range(16)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    with path.open(encoding="utf-8", newline="") as fh:
        rows = list(csv.reader(fh))
    assert rows.count(header) == 1 and rows[0] == header
    assert sorted((int(r[0]), int(r[1])) for r in rows[1:]) == [
        (n, i) for n in range(16) for i in range(40)]
    assert all(r[2] == "x" * 200 for r in rows[1:])
    # A writer waits for the one before it: with the lock held, no file appears.
    late = tmp_path / "late.csv"
    with tool._APPEND_LOCK:
        t = threading.Thread(target=tool._append, args=(late, header, [[1, 2, 3]]))
        t.start()
        time.sleep(0.05)
        assert not late.exists()
    t.join()
    assert late.read_text(encoding="utf-8").splitlines() == ["t,action,detail", "1,2,3"]

