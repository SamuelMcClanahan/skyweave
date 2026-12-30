"""Provisional [X15], [X12], [F1] timed faults on the simulator's pilot link."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.fullsim.faults import Fault, FaultScheduler, parse_fault
from skyweave2.drone.fullsim.loop import FullsimLoop, PlantSpec
from skyweave2.drone.harness.batch import DEFAULT_SPEEDUP
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import SeedSet, seed_for
from skyweave2.drone.harness.sitl_loop import RunSpec, ned_from_global
from skyweave2.drone.packets import MissionState
from skyweave2.drone.recording import Stream, read_records
from skyweave2.drone.sitl import PilotLink, SitlPaths, free_instance

GPS_X = "SIM_GPS1_GLTCH_X"
GLITCH = f"engaged+1000:{GPS_X}=0.000072:5000"


@pytest.fixture()
def probe_spec(tmp_path: Path) -> RunSpec:
    return RunSpec(
        scenario="S2",
        seed=seed_for(SeedSet.PROBE, "S2", 1),
        seed_set=SeedSet.PROBE,
        out_dir=tmp_path,
        sitl_paths=SitlPaths(binary=Path("arducopter"), parm=Path("copter.parm")),
    )


def test_x15_parse_fault_forms() -> None:
    """[X15] The delay and hold are independent optional fields."""
    text = f"engaged+2000:{GPS_X}=0.000072:5000"
    assert parse_fault(text) == Fault("engaged", 2000, GPS_X, 0.000072, 5000)
    assert parse_fault(text).to_text() == text
    assert parse_fault(f"commit:{GPS_X}=0:100") == Fault("commit", 0, GPS_X, 0, 100)
    assert parse_fault("search+10:SIM_GPS1_ENABLE=0") == Fault("search", 10, "SIM_GPS1_ENABLE", 0)
    assert parse_fault("prime:SIM_BARO_RND=1") == Fault("prime", 0, "SIM_BARO_RND", 1)


@pytest.mark.parametrize(
    ("text", "error"),
    [
        ("flying:SIM_BARO_RND=1", "trigger"),
        ("search:SIM_UNKNOWN=1", "SIM_"),
        ("search:SIM_RATE_HZ=1", "bridge"),
        ("search:ATC_RAT_RLL_P=1", "SIM_"),
        ("search:SIM_BARO_RND=bad", "finite"),
        ("search:SIM_BARO_RND=inf", "finite"),
        ("search:SIM_BARO_RND=1e100", "finite"),
        ("search+-1:SIM_BARO_RND=1", "delay"),
        ("search:SIM_BARO_RND=1:0", "hold"),
        ("search:SIM_BARO_RND", "expected"),
    ],
)
def test_x15_parse_fault_refuses_invalid_input(text: str, error: str) -> None:
    """[X15], [F1] Only valid times and known simulator parameters are writable."""
    with pytest.raises(ValueError, match=error):
        parse_fault(text)


def test_x15_scheduler_uses_first_state_and_preserves_order() -> None:
    """[X15] Deadlines use simulated time and the restore uses the launch value."""
    first = Fault("engaged", 2000, GPS_X, 0.000072, 5000)
    second = Fault("engaged", 2000, "SIM_BARO_RND", 1)
    never = Fault("commit", 0, "SIM_GPS1_ENABLE", 0)
    scheduler = FaultScheduler((first, second, never))
    assert scheduler.due(100) == ()
    scheduler.observe(MissionState.ENGAGED, 100)
    scheduler.observe(MissionState.ENGAGED, 200)
    assert scheduler.due(2099) == ()
    writes = scheduler.due(2100)
    assert [(write.name, write.value) for write in writes] == [
        (GPS_X, 0.000072),
        ("SIM_BARO_RND", 1),
    ]
    for write in writes:
        scheduler.sent(write, 2105, launch_value=0.25)
    assert scheduler.due(7104) == ()
    (restore,) = scheduler.due(7105)
    assert (restore.name, restore.value, restore.restore, restore.trigger_ms) == (
        GPS_X,
        0.25,
        True,
        100,
    )
    scheduler.sent(restore, 7105, launch_value=0.25)
    assert scheduler.due(100_000) == ()


class _PilotWire:
    """A byte transport standing in for the SERIAL0 socket."""

    def __init__(self) -> None:
        self.incoming = b""
        self.outgoing = mavlink2.MAVLink(None)
        self.requests = []

    def send(self, raw: bytes) -> None:
        self.requests.extend(self.outgoing.parse_buffer(raw))

    def recv(self) -> bytes:
        incoming, self.incoming = self.incoming, b""
        return incoming

    def reply(self, name: str, value: float, ids: tuple[int, int]) -> None:
        fc = mavlink2.MAVLink(None, srcSystem=ids[0], srcComponent=ids[1])
        self.incoming += mavlink2.MAVLink_param_value_message(
            name.encode("ascii"),
            value,
            mavlink2.MAV_PARAM_TYPE_REAL32,
            1,
            65535,
        ).pack(fc)

    def messages(self, kind: str) -> list:
        return [msg for msg in self.requests if msg.get_type() == kind]


@pytest.mark.parametrize("launch_override", [None, 0.000013])
def test_x15_pilot_reads_retries_and_confirms(
    probe_spec: RunSpec,
    launch_override: float | None,
) -> None:
    """[X15], [X12], [F1] The external route also writes only on the pilot link."""
    text = f"engaged+0:{GPS_X}=7.2e-5:5000"
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(
            external=True,
            faults=(parse_fault(text),),
            sitl_params=None if launch_override is None else {GPS_X: launch_override},
        ),
    )
    loop.fc_ids = (11, 12)
    wire = _PilotWire()
    loop.pilot = PilotLink(wire, *loop.fc_ids)
    loop.relay = SimpleNamespace(newest_boot_ms=None)
    scheduler = loop.fault_scheduler
    assert scheduler is not None
    scheduler.observe(MissionState.ENGAGED, 100)
    loop._pilot_periodic(100)
    if launch_override is None:
        (read,) = wire.messages("PARAM_REQUEST_READ")
        assert (read.target_system, read.target_component, read.param_id, read.param_index) == (
            11,
            12,
            GPS_X,
            -1,
        )
        assert wire.messages("PARAM_SET") == []
        wire.reply(GPS_X, 0, loop.fc_ids)
        loop._poll_pilot()
        loop._pilot_periodic(110)
    else:
        assert wire.messages("PARAM_REQUEST_READ") == []

    (write,) = wire.messages("PARAM_SET")
    assert (write.target_system, write.target_component, write.param_id) == (11, 12, GPS_X)
    assert write.param_value == pytest.approx(0.000072)
    sent_ms = 110 if launch_override is None else 100
    wire.reply(GPS_X, write.param_value, (20, 12))
    wire.reply(GPS_X, 0.001, loop.fc_ids)
    loop._s0_boot = sent_ms + 200
    loop._poll_pilot()
    loop._pilot_periodic(sent_ms + 200)
    assert wire.messages("PARAM_SET") == [write]
    loop._pilot_periodic(sent_ms + 300)
    (retry,) = wire.messages("PARAM_SET")[1:]
    assert retry.param_id == GPS_X
    assert retry.param_value == write.param_value

    wire.reply(GPS_X, retry.param_value, loop.fc_ids)
    wire.reply("SIM_GPS1_GLTCH_Y", 0, loop.fc_ids)
    wire.reply("SIM_GPS1_GLTCH_Z", 0, loop.fc_ids)
    loop._s0_boot = sent_ms + 320
    loop._poll_pilot()
    loop._pilot_periodic(sent_ms + 4999)
    assert wire.messages("PARAM_SET") == [write, retry]
    loop._pilot_periodic(sent_ms + 5000)
    (restore,) = wire.messages("PARAM_SET")[2:]
    assert restore.param_value == pytest.approx(launch_override or 0)
    wire.reply(GPS_X, restore.param_value, loop.fc_ids)
    loop._s0_boot = sent_ms + 5020
    loop._poll_pilot()

    loop._write_plant()
    loop._write_faults()
    assert json.loads((probe_spec.out_dir / "plant.json").read_text())["faults"] == [text]
    report = json.loads((probe_spec.out_dir / "faults.json").read_text())
    assert report["status"] == "Provisional"
    assert report["faults"] == [text]
    assert report["writes"] == [
        {
            "fault_index": 0,
            "name": GPS_X,
            "value": 0.000072,
            "trigger_ms": 100,
            "due_ms": 100,
            "sent_ms": sent_ms,
            "confirmed_ms": sent_ms + 320,
            "restore": False,
            "attempts": 2,
            "error": None,
        },
        {
            "fault_index": 0,
            "name": GPS_X,
            "value": launch_override or 0,
            "trigger_ms": 100,
            "due_ms": sent_ms + 5000,
            "sent_ms": sent_ms + 5000,
            "confirmed_ms": sent_ms + 5020,
            "restore": True,
            "attempts": 1,
            "error": None,
        },
    ]
    report_path = probe_spec.out_dir / "faults.json"
    report_path.unlink()
    report_path.mkdir()
    loop._write_faults()


def test_x15_plain_run_omits_fault_reports(probe_spec: RunSpec) -> None:
    """[X15], [X12] The existing plain plant schema gains no fault fields."""
    loop = FullsimLoop(probe_spec, PlantSpec())
    loop._write_plant()
    loop._write_faults()
    assert "faults" not in json.loads((probe_spec.out_dir / "plant.json").read_text())
    assert not (probe_spec.out_dir / "faults.json").exists()


def test_x15_due_restore_runs_while_other_confirmation_is_missing(probe_spec: RunSpec) -> None:
    """[X15] A short hold ends on time even when neither write was acknowledged."""
    other = "SIM_BARO_RND"
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(
            faults=(Fault("search", 0, GPS_X, 0.001, 100), Fault("search", 0, other, 1)),
            sitl_params={GPS_X: 0, other: 0},
        ),
    )
    wire = _PilotWire()
    loop.pilot = PilotLink(wire, *loop.fc_ids)
    scheduler = loop.fault_scheduler
    assert scheduler is not None
    scheduler.observe(MissionState.SEARCH, 100)
    loop._pilot_periodic(100)
    loop._pilot_periodic(199)
    assert [message.param_id for message in wire.messages("PARAM_SET")] == [GPS_X, other]
    loop._pilot_periodic(200)
    first, second, restore = wire.messages("PARAM_SET")
    assert (first.param_id, second.param_id, restore.param_id, restore.param_value) == (
        GPS_X,
        other,
        GPS_X,
        0,
    )
    assert [write.sent_ms for write in scheduler.writes] == [100, 100, 200]


def test_x15_faults_require_probe_seeds(probe_spec: RunSpec) -> None:
    """[X15] The runner refuses fault injection in a gate run."""
    gate_spec = replace(probe_spec, seed_set=SeedSet.GATE, seed=seed_for(SeedSet.GATE, "S2", 0))
    with pytest.raises(ValueError, match="probe seeds"):
        FullsimLoop(gate_spec, PlantSpec(faults=(parse_fault(GLITCH),)))


def test_x15_cli_forwards_two_faults(probe_spec: RunSpec, monkeypatch: pytest.MonkeyPatch) -> None:
    """[X15], [X12] The CLI keeps the order of repeated fault options."""
    from skyweave2.drone import sitl
    from skyweave2.drone.fullsim import loop as loop_module
    from skyweave2.drone.fullsim.__main__ import main

    received = []

    def fake_run(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
        received.append(plant)
        spec.out_dir.mkdir(parents=True)
        FullsimLoop(spec, plant)._write_plant()
        return SimpleNamespace(
            spec=spec,
            end_reason=END_LANDED,
            replay_ok=True,
            scorecard={"passed": True, "final_state": "LAND", "checks": []},
        )

    monkeypatch.setattr(sitl, "ensure_sitl", lambda: probe_spec.sitl_paths)
    monkeypatch.setattr(loop_module, "run_fullsim", fake_run)
    second = "commit:SIM_BARO_RND=1"
    assert (
        main(
            [
                "loop",
                "--scenario",
                "S2",
                "--seed",
                str(probe_spec.seed),
                "--out",
                str(probe_spec.out_dir),
                "--fault",
                GLITCH,
                "--fault",
                second,
            ]
        )
        == 0
    )
    assert [tuple(fault.to_text() for fault in plant.faults) for plant in received] == [
        (GLITCH, second),
    ]


@pytest.mark.slow
@pytest.mark.sitl
def test_x15_gps_glitch_is_reported_by_the_fc_and_replays(
    probe_spec: RunSpec,
    sitl_paths: SitlPaths,
) -> None:
    """[X15], [X12], [F1] Confirm the live glitch and restore against pinned SITL.

    On 2026-12-29 the EKF rejected the 8 m GPS jump and reported ``GPS Glitch``;
    the FC position estimate stayed within 0.073 m of truth. This is a simulator
    result, Provisional, not an acceptance result.
    """
    spec = replace(
        probe_spec,
        sitl_paths=sitl_paths,
        instance=free_instance(start=20),
        speedup=DEFAULT_SPEEDUP,
    )
    loop = FullsimLoop(spec, PlantSpec(vehicle="cone_x_tmotor", faults=(parse_fault(GLITCH),)))
    result = loop.run()
    print(f"S2 ended {result.end_reason}, final state {result.scorecard['final_state']}")
    assert not result.end_reason.startswith("error:"), result.end_reason
    assert result.replay_ok, result.replay_mismatch
    report = json.loads((spec.out_dir / "faults.json").read_text())
    write, restore = report["writes"]
    assert not write["restore"] and restore["restore"]
    assert write["confirmed_ms"] is not None and restore["confirmed_ms"] is not None

    # GLOBAL_POSITION_INT is the FC estimate recorded by the companion. Compare
    # it to SERIAL0 SIM_STATE truth interpolated at the FC's telemetry stamp.
    decoder = mavlink2.MAVLink(None)
    errors = []
    for record in read_records(result.recording):
        if record.stream is not Stream.MAVLINK or record.direction != "rx":
            continue
        for msg in decoder.parse_buffer(record.raw) or []:
            if msg.get_type() != "GLOBAL_POSITION_INT":
                continue
            stamp = msg.time_boot_ms
            if write["confirmed_ms"] <= stamp < restore["sent_ms"]:
                estimate = ned_from_global(msg.lat, msg.lon, msg.alt / 1000, loop.home)
                truth = loop.truth.pose_at(stamp).pos_ned
                errors.append(math.dist(estimate[:2], truth[:2]))
    peak_error = max(errors, default=0.0)
    print(f"Peak horizontal FC estimate error during the hold {peak_error:.2f} m")
    assert any(
        "gps glitch" in item["text"].casefold()
        and item["t_ms"] > write["confirmed_ms"]
        for item in report["fc_texts"]
    ), (
        "FC confirmed the GPS glitch parameter, but did not report GPS Glitch "
        "afterward"
    )
