"""F series: the read-only read-back of a real FC, ``check_params.py fc`` (contract [F1],
decision B-D4; finding B-F96 in DRONE_CONTRACTS_D0.md §11.4).

The check connects to a running FC, reads every parameter and compares it with the
baseline file, as the ``sitl`` check does. It is not fc_link. Like fc_link ([F1]) it has
no parameter-write path: its ``ParamReader`` sends a GCS ``HEARTBEAT``,
``PARAM_REQUEST_LIST`` and ``PARAM_REQUEST_READ``, and refuses every other message.

Fast tier: the reader refuses the messages that change a vehicle and writes no byte for
them; the three reads go out, from a system ID that is not the companion's (B-D5).

Slow tier (pinned ArduCopter 4.7.0 SITL): SITL boots with the baseline as a defaults
file, the way the ``sitl`` check boots it. The check runs against SITL's SERIAL2, a
MAVLink2 port like the FC's USB port (SERIAL0 holds the harness's pilot link). A TCP
relay between the two keeps every byte the check sends. The test decodes those bytes,
so the claim "no PARAM_SET" rests on the traffic on the wire, not on the check's own
report. The baseline reads back equal (exit 0 for the lines SITL has, exit 3 for the
whole file), and a scratch copy with one changed line is reported as different (exit 1).
"""

from __future__ import annotations

import importlib.util
import re
import select
import socket
import sys
import threading
from collections import Counter
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.sitl import SitlPaths, free_instance, instance_ports

FC_DIR = Path(__file__).resolve().parents[2] / "deploy" / "fc"
BASELINE = FC_DIR / "skyweave_cone_x.param"

READS = frozenset({"HEARTBEAT", "PARAM_REQUEST_LIST", "PARAM_REQUEST_READ"})
"""What B-F96 lets the read-back send."""

NOT_IN_SITL = ("BRD_ALT_CONFIG", "BRD_SER1_RTSCTS")
"""Baseline names the pinned SITL does not have: hardware-only board options (the
``sitl`` check's own result, fc README section 10; B-F48)."""

CHANGED_LINE = "FS_GCS_TIMEOUT"
"""The line the scratch copy changes. Any line SITL has would do."""


def _check_params() -> ModuleType:
    """``check_params.py`` is a script beside the parameter file, not a package module."""
    spec = importlib.util.spec_from_file_location("fc_check_params", FC_DIR / "check_params.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # its dataclass looks the module up while it loads
    spec.loader.exec_module(module)
    return module


def _decode(data: bytes) -> list[Any]:
    parser = mavlink2.MAVLink(None)
    parser.robust_parsing = True
    return [m for m in parser.parse_buffer(data) or [] if m.get_type() != "BAD_DATA"]


# ---------------------------------------------------------------------------
# Fast tier
# ---------------------------------------------------------------------------


def test_bf96_reader_sends_the_three_reads_and_refuses_every_write() -> None:
    """[F1], B-F96: a message that changes the vehicle raises and writes zero bytes."""
    module = _check_params()
    wire = bytearray()  # the physical boundary: the bytes that would reach the FC
    reader = module.ParamReader(wire.extend, lambda: b"", target=(1, 1))
    enc = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
    writes = (
        enc.param_set_encode(1, 1, b"RC7_OPTION", 0.0, mavlink2.MAV_PARAM_TYPE_REAL32),
        enc.param_ext_set_encode(1, 1, b"RC7_OPTION", b"0", mavlink2.MAV_PARAM_EXT_TYPE_REAL32),
        enc.command_long_encode(
            1, 1, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0
        ),
        enc.command_long_encode(1, 1, mavlink2.MAV_CMD_DO_MOTOR_TEST, 0, 1, 0, 5, 2, 0, 0, 0),
        enc.set_mode_encode(1, mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4),
        enc.rc_channels_override_encode(1, 1, *([1500] * 8)),
    )
    for msg in writes:
        with pytest.raises(module.ReadOnlyError):
            reader.send(msg)
    assert wire == b"", "a refused message wrote bytes"

    reader.heartbeat()
    reader.request_list()
    reader.request_read("RC7_OPTION")
    sent = _decode(bytes(wire))
    assert [m.get_type() for m in sent] == ["HEARTBEAT", "PARAM_REQUEST_LIST", "PARAM_REQUEST_READ"]
    # B-D5: the FC's companion-loss failsafe watches the companion's system ID. A
    # heartbeat from that ID would hide a companion loss (fc README section 11.5).
    assert all(m.get_srcSystem() != module.COMPANION_SYSID for m in sent)


# ---------------------------------------------------------------------------
# Slow tier
# ---------------------------------------------------------------------------


class RecordingRelay:
    """A TCP relay between the check and one SITL serial port. It keeps every byte that
    the check sends. One check run is one connection; the relay takes them one by one."""

    def __init__(self, upstream: tuple[str, int]) -> None:
        self._listen = socket.create_server(("127.0.0.1", 0))
        self._listen.settimeout(0.2)
        self.endpoint = f"tcp:127.0.0.1:{self._listen.getsockname()[1]}"
        self._upstream = upstream
        self.from_check = bytearray()
        self.sessions = 0
        self._done = threading.Condition()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                client, _ = self._listen.accept()
            except TimeoutError:
                continue
            with client, socket.create_connection(self._upstream, timeout=5.0) as up:
                self._pipe(client, up)
            with self._done:
                self.sessions += 1
                self._done.notify_all()

    def _pipe(self, client: socket.socket, up: socket.socket) -> None:
        while not self._stop.is_set():
            ready, _, _ = select.select([client, up], [], [], 0.2)
            for s in ready:
                data = s.recv(65536)
                if not data:
                    return
                if s is client:
                    self.from_check.extend(data)
                    up.sendall(data)
                else:
                    client.sendall(data)

    def wait_sessions(self, n: int, timeout_s: float = 10.0) -> None:
        """Wait until ``n`` check connections have ended, so all their bytes are in."""
        with self._done:
            assert self._done.wait_for(lambda: self.sessions >= n, timeout_s), "relay still open"

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=5.0)
        self._listen.close()


@pytest.fixture(scope="module")
def baseline_sitl(sitl_paths: SitlPaths) -> Any:
    inst = _check_params().make_baseline_sitl(BASELINE, sitl_paths, free_instance())
    inst.start(timeout_s=60.0)
    try:
        yield inst
    finally:
        inst.stop()


@pytest.fixture()
def relay(baseline_sitl: Any) -> Any:
    r = RecordingRelay(("127.0.0.1", instance_ports(baseline_sitl.instance)[2]))
    try:
        yield r
    finally:
        r.close()


def _run_fc(module: ModuleType, relay: RecordingRelay, param_file: Path, dump: Path) -> int:
    return module.main(
        ["fc", "--connect", relay.endpoint, "--file", str(param_file), "--dump", str(dump)]
    )


def _summary(out: str) -> tuple[int, int, int, str]:
    m = re.search(
        r"^fc: (\d+) equal, (\d+) different, (\d+) in the file and not on the FC\n"
        r"(?:      (.*)\n)?",
        out,
        re.M,
    )
    assert m is not None, out
    return int(m[1]), int(m[2]), int(m[3]), m[4] or ""


def _scratch(tmp_path: Path, params: dict[str, float], name: str) -> Path:
    path = tmp_path / name
    path.write_text("".join(f"{k},{v!r}\n" for k, v in params.items()))
    return path


def _assert_only_reads(relay: RecordingRelay) -> Counter[str]:
    sent = _decode(bytes(relay.from_check))
    kinds = Counter(m.get_type() for m in sent)
    assert "PARAM_SET" not in kinds and "PARAM_EXT_SET" not in kinds
    assert set(kinds) <= READS, f"the check sent {sorted(set(kinds) - READS)}"
    assert {m.get_srcSystem() for m in sent} == {255}
    return kinds


@pytest.mark.slow
@pytest.mark.sitl
def test_bf96_fc_check_reads_the_baseline_back_equal(
    baseline_sitl: Any, relay: RecordingRelay, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """B-D4, B-F96: the baseline that SITL booted with reads back equal over MAVLink."""
    module = _check_params()
    params = module.parse_param_file(BASELINE)

    rc = _run_fc(module, relay, BASELINE, tmp_path / "whole.param")
    out = capsys.readouterr().out
    equal, different, missing, names = _summary(out)
    assert (different, missing, names) == (0, len(NOT_IN_SITL), ", ".join(NOT_IN_SITL)), out
    assert equal == len(params) - len(NOT_IN_SITL)
    assert rc == 3, "no line differs, but two are not on this FC"
    firmware = re.search(r"^fc: firmware: (.*)$", out, re.M)
    assert firmware is not None and firmware[1].startswith("ArduCopter V4.7.0"), out
    dump = module.parse_param_file(tmp_path / "whole.param")
    assert len(dump) > 1000 and all(n in dump for n in params if n not in NOT_IN_SITL)

    on_sitl = {k: v for k, v in params.items() if k not in NOT_IN_SITL}
    rc = _run_fc(module, relay, _scratch(tmp_path, on_sitl, "on_sitl.param"), tmp_path / "d2.param")
    out = capsys.readouterr().out
    assert _summary(out) == (len(on_sitl), 0, 0, ""), out
    assert rc == 0

    relay.wait_sessions(2)
    kinds = _assert_only_reads(relay)
    assert kinds["PARAM_REQUEST_LIST"] >= 2, "the relay did not see both runs"


@pytest.mark.slow
@pytest.mark.sitl
def test_bf96_fc_check_reports_a_changed_line(
    baseline_sitl: Any, relay: RecordingRelay, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """B-F96: one line of the file that differs from the FC is a difference, exit 1."""
    module = _check_params()
    params = module.parse_param_file(BASELINE)
    on_fc = params[CHANGED_LINE]
    changed = {k: v for k, v in params.items() if k not in NOT_IN_SITL}
    changed[CHANGED_LINE] = on_fc + 1.0

    rc = _run_fc(module, relay, _scratch(tmp_path, changed, "changed.param"), tmp_path / "d.param")
    out = capsys.readouterr().out
    assert rc == 1
    assert _summary(out) == (len(changed) - 1, 1, 0, ""), out
    diffs = re.findall(r"^  DIFF (.*)$", out, re.M)
    assert diffs == [f"{CHANGED_LINE}: file {on_fc + 1.0:g}, FC reads {on_fc:g}"], out

    relay.wait_sessions(1)
    _assert_only_reads(relay)
