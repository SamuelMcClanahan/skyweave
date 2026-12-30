"""Provisional fullsim closed-loop follow-ups."""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
import yaml
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

import skyweave2.drone.fullsim.loop as loop_module
import skyweave2.drone.sitl as sitl_module
from skyweave2.drone.fullsim.__main__ import main
from skyweave2.drone.fullsim.faults import parse_fault
from skyweave2.drone.fullsim.loop import (
    PICTURE_WALL_SCALE,
    FullsimLoop,
    PlantSpec,
)
from skyweave2.drone.fullsim.readiness import plan_from_obj as readiness_plan_from_obj
from skyweave2.drone.fullsim.readiness import run_readiness
from skyweave2.drone.fullsim.sweep import cases
from skyweave2.drone.fullsim.sweep import plan_from_obj as sweep_plan_from_obj
from skyweave2.drone.fullsim.sweep import plan_id as sweep_plan_id
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import ClosedLoop, RunSpec
from skyweave2.drone.packets import MissionState, canonical_json
from skyweave2.drone.sitl import PilotLink, SitlPaths

GPS_X = "SIM_GPS1_GLTCH_X"
GLITCH = f"engaged+1000:{GPS_X}=0.000072:5000"
SUITE_MARKER = ".skyweave-readiness-suite"


@pytest.fixture()
def probe_spec(tmp_path: Path) -> RunSpec:
    return RunSpec(
        scenario="S2",
        seed=probe_seeds("S2", 1)[0],
        seed_set=SeedSet.PROBE,
        out_dir=tmp_path,
        sitl_paths=SitlPaths(binary=Path("arducopter"), parm=Path("copter.parm")),
    )


@pytest.mark.parametrize(
    ("plant", "expected"),
    (
        (PlantSpec(), 12.0),
        (PlantSpec(pictures="painted"), 12.0 * PICTURE_WALL_SCALE),
        (PlantSpec(wall_scale=3.5), 42.0),
        (PlantSpec(pictures="painted", wall_scale=2), 24.0),
    ),
    ids=("plain", "painted", "given", "painted-given"),
)
def test_fullsim_wall_scale_reaches_the_harness_loop(
    probe_spec: RunSpec,
    monkeypatch: pytest.MonkeyPatch,
    plant: PlantSpec,
    expected: float,
) -> None:
    """[X12] Provisional: the effective scale multiplies the harness guard only."""
    seen: list[float] = []

    def capture(_self: ClosedLoop, wall_limit_s: float) -> None:
        seen.append(wall_limit_s)

    monkeypatch.setattr(ClosedLoop, "_loop", capture)
    loop = FullsimLoop(probe_spec, plant)
    loop._loop(12.0)
    assert seen == [expected]


@pytest.mark.parametrize(
    "value",
    (0.5, float("nan"), True, float("inf")),
    ids=("below-one", "nan", "boolean", "infinite"),
)
def test_plant_spec_refuses_invalid_wall_scale(value: Any) -> None:
    """[X12] Provisional: wall scale is finite and at least one."""
    with pytest.raises(ValueError, match="wall_scale.*finite.*>= 1"):
        PlantSpec(wall_scale=value)


@pytest.mark.parametrize(
    ("plant", "expected"),
    (
        (PlantSpec(), None),
        (PlantSpec(wall_scale=1), 1.0),
        (PlantSpec(pictures="painted"), None),
        (PlantSpec(wall_scale=2.5), 2.5),
        (PlantSpec(pictures="painted", wall_scale=1), 1.0),
        (PlantSpec(pictures="painted", wall_scale=3), 3.0),
    ),
    ids=("plain", "given-one", "painted", "given", "picture-override-one", "picture-given"),
)
def test_plant_report_includes_only_a_given_wall_scale(
    probe_spec: RunSpec,
    plant: PlantSpec,
    expected: float | None,
) -> None:
    """[X12] Provisional: plant.json holds a wall_scale only when one was given."""
    loop = FullsimLoop(probe_spec, plant)
    loop._write_plant()
    doc = json.loads((probe_spec.out_dir / "plant.json").read_text(encoding="utf-8"))
    if expected is None:
        assert "wall_scale" not in doc
    else:
        assert doc["wall_scale"] == expected


def test_loop_cli_forwards_wall_scale_and_refuses_bad_values(
    probe_spec: RunSpec,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X12] Provisional: loop --wall-scale validates and reaches PlantSpec."""
    received: list[PlantSpec] = []

    def fake_run(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
        received.append(plant)
        spec.out_dir.mkdir(parents=True, exist_ok=True)
        FullsimLoop(spec, plant)._write_plant()
        return SimpleNamespace(
            spec=spec,
            end_reason=END_LANDED,
            replay_ok=True,
            scorecard={"passed": True, "final_state": "LAND", "checks": []},
        )

    def forbidden_sitl() -> SitlPaths:
        raise AssertionError("invalid wall_scale crossed the SITL boundary")

    monkeypatch.setattr(sitl_module, "ensure_sitl", lambda: probe_spec.sitl_paths)
    monkeypatch.setattr(loop_module, "run_fullsim", fake_run)
    base = [
        "loop",
        "--scenario",
        "S2",
        "--seed",
        str(probe_spec.seed),
        "--out",
        str(probe_spec.out_dir),
    ]
    assert main([*base, "--wall-scale", "3.5"]) == 0
    assert [plant.wall_scale for plant in received] == [3.5]
    printed = json.loads(capsys.readouterr().out)
    assert printed["plant"]["wall_scale"] == 3.5

    monkeypatch.setattr(sitl_module, "ensure_sitl", forbidden_sitl)
    assert main([*base, "--wall-scale", "0.5"]) == 2
    assert "wall_scale" in capsys.readouterr().err


def _sweep_doc() -> dict[str, Any]:
    return {
        "schema": "skyweave.fullsim.sweep/1",
        "name": "wall-check",
        "vehicle": "cone_x_tmotor",
        "law": "pure_pursuit",
        "scenarios": ["S2"],
        "seeds_per_case": 1,
        "random_cases": 0,
        "axes": {},
        "camera_timing": [None],
    }


def test_sweep_wall_scale_reaches_plants_without_changing_legacy_identity() -> None:
    """[X12] Provisional: sweep wall_scale is optional and retained in identity."""
    legacy_doc = _sweep_doc()
    legacy = sweep_plan_from_obj(legacy_doc)
    versions = {"skyweave2": "0.1.0", "arducopter": "4.7.0"}
    expected_id = hashlib.sha256(
        canonical_json(
            {
                "plan": legacy_doc,
                "seed": 7,
                "versions": versions,
                "git_revision": "revision-a",
            }
        )
    ).hexdigest()
    assert "wall_scale" not in legacy.to_obj()
    assert sweep_plan_id(legacy, 7, versions, "revision-a") == expected_id
    assert cases(legacy, seed=17)[0].plant_spec(seed=23).wall_scale is None

    scaled_doc = copy.deepcopy(legacy_doc)
    scaled_doc["wall_scale"] = 3.25
    scaled = sweep_plan_from_obj(scaled_doc)
    assert scaled.to_obj()["wall_scale"] == 3.25
    assert cases(scaled, seed=17)[0].plant_spec(seed=23).wall_scale == 3.25
    assert sweep_plan_id(scaled, 7, versions, "revision-a") != expected_id


@pytest.mark.parametrize(
    "value",
    (0.5, float("nan"), True),
    ids=("below-one", "nan", "boolean"),
)
def test_sweep_plan_refuses_invalid_wall_scale(value: Any) -> None:
    """[X12] Provisional: malformed sweep wall_scale is refused at load."""
    doc = _sweep_doc()
    doc["wall_scale"] = value
    with pytest.raises(ValueError, match="wall_scale"):
        sweep_plan_from_obj(doc)


def _suite(name: str, expect: str, **updates: Any) -> dict[str, Any]:
    suite: dict[str, Any] = {
        "name": name,
        "what": f"the {name} case",
        "scenarios": ["S2"],
        "seeds": 1,
        "expect": expect,
    }
    if expect == "hit":
        suite["min_hits"] = 1
    suite.update(updates)
    return suite


def _plan_doc(suites: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    return {
        "schema": "skyweave.fullsim.readiness/1",
        "name": "wall-and-fault-check",
        "vehicle": "cone_x_tmotor",
        "law": "pure_pursuit",
        "label": "Provisional",
        "source": "test planner",
        "not_covered": ["this is a Provisional test plan"],
        "suites": suites if suites is not None else [_suite("hit-calm", "hit")],
    }


def test_readiness_suite_wall_scale_reaches_plant_and_settings(
    tmp_path: Path,
) -> None:
    """[X16] Provisional: suite wall_scale reaches PlantSpec and readiness settings."""
    doc = _plan_doc([_suite("scaled", "hit", wall_scale=2.5)])
    plan = readiness_plan_from_obj(doc)
    suite = plan.suites[0]
    assert suite.settings()["wall_scale"] == 2.5
    assert suite.plant_spec(plan.vehicle, seed=23).wall_scale == 2.5
    report, out = _fly(plan, tmp_path)
    row = report["suites"][0]["runs"][0]
    plant_doc = json.loads(
        (
            out / "scaled" / row["scenario"] / str(row["seed"]) / "plant.json"
        ).read_text(encoding="utf-8")
    )
    assert report["suites"][0]["settings"]["wall_scale"] == 2.5
    assert plant_doc["wall_scale"] == 2.5


@pytest.mark.parametrize(
    "value",
    (0.5, float("nan"), True),
    ids=("below-one", "nan", "boolean"),
)
def test_readiness_plan_refuses_invalid_wall_scale(value: Any) -> None:
    """[X16] Provisional: malformed suite wall_scale is refused at load."""
    doc = _plan_doc([_suite("scaled", "hit", wall_scale=value)])
    with pytest.raises(ValueError, match="wall_scale"):
        readiness_plan_from_obj(doc)


def _write_yaml(path: Path, doc: dict[str, Any]) -> Path:
    path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return path


def _sitl_paths(tmp_path: Path) -> SitlPaths:
    return SitlPaths(
        binary=tmp_path / "not-started-arducopter",
        parm=tmp_path / "not-read-copter.parm",
    )


def _fake_readiness_runner(spec: RunSpec, plant: PlantSpec) -> SimpleNamespace:
    """A Provisional deterministic stand-in for a SITL-backed readiness run."""
    suite = spec.out_dir.parents[1].name
    suite_dir = spec.out_dir.parents[1]
    marker = suite_dir / SUITE_MARKER
    assert marker.is_file() and marker.stat().st_size == 0
    spec.out_dir.mkdir(parents=True, exist_ok=True)

    (spec.out_dir / "plant.json").write_text(
        json.dumps(
            {
                "vehicle": plant.vehicle,
                "model_id": "fake-model-id",
                "pictures": plant.pictures,
                "detector": plant.detector,
                "sensor_step": plant.sensor_step,
                "wall_scale": plant.wall_scale,
                "faults": [fault.to_text() for fault in plant.faults],
            },
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    (spec.out_dir / "pass.json").write_text(
        json.dumps(
            {
                "range_at_commit_m": 1.0,
                "along_at_commit_m": 0.2,
                "closest_run_m": 0.4,
                "closest_minus_commit_ms": -100,
            },
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    (spec.out_dir / "hit.json").write_text(
        json.dumps({"hit": True, "hit_in_pass": True}, sort_keys=True),
        encoding="utf-8",
    )
    (spec.out_dir / "detect.json").write_text(
        json.dumps(
            {
                "target_wholly_in_view": 10,
                "target_found": 10,
                "centre_error_px": {"median": 0.2, "max": 0.5},
            },
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    if plant.faults and suite != "fault-missing":
        writes: list[dict[str, Any]] = []
        for index, fault in enumerate(plant.faults):
            confirmed = None if suite == "fault-unconfirmed" else 1000 + index * 100
            writes.append(
                {
                    "fault_index": index,
                    "name": fault.name,
                    "value": fault.value,
                    "trigger_ms": 100,
                    "due_ms": 200,
                    "sent_ms": 250,
                    "confirmed_ms": confirmed,
                    "restore": False,
                    "attempts": 1,
                    "error": None,
                }
            )
            if fault.hold_ms is not None:
                restore_confirmed = (
                    None if suite == "fault-restore-unconfirmed" else confirmed + 50
                )
                writes.append(
                    {
                        "fault_index": index,
                        "name": fault.name,
                        "value": 0.0,
                        "trigger_ms": 100,
                        "due_ms": 200 + fault.hold_ms,
                        "sent_ms": 250 + fault.hold_ms,
                        "confirmed_ms": restore_confirmed,
                        "restore": True,
                        "attempts": 1,
                        "error": None,
                    }
                )
        if suite == "fault-empty":
            writes = []
        (spec.out_dir / "faults.json").write_text(
            json.dumps(
                {
                    "status": "Provisional",
                    "faults": [fault.to_text() for fault in plant.faults],
                    "writes": writes,
                    "fc_texts": [],
                },
                sort_keys=True,
            ),
            encoding="utf-8",
        )
    return SimpleNamespace(
        spec=spec,
        scorecard={
            "passed": True,
            "final_state": "COMPLETE",
            "metrics": {
                "commit_plane_miss": {
                    "miss_m": 0.25,
                    "closest_approach_m": 0.5,
                }
            },
        },
        end_reason=END_LANDED,
        replay_ok=True,
    )


def _fly(
    plan: Any,
    tmp_path: Path,
    *,
    out: Path | None = None,
) -> tuple[dict[str, Any], Path]:
    target = tmp_path / "out" if out is None else out
    report = run_readiness(
        plan,
        seed=17,
        out=target,
        jobs=1,
        speedup=2.0,
        sitl_paths=_sitl_paths(tmp_path),
        instance_base=20,
        runner=_fake_readiness_runner,
        in_process=True,
    )
    return report, target


def test_readiness_replaces_a_marked_suite_folder(tmp_path: Path) -> None:
    """[X16] Provisional: a marked suite folder is owned and safely replaced."""
    plan = readiness_plan_from_obj(_plan_doc())
    out = tmp_path / "out"
    suite_dir = out / "hit-calm"
    suite_dir.mkdir(parents=True)
    (suite_dir / SUITE_MARKER).write_bytes(b"")
    (suite_dir / "stale.txt").write_text("old", encoding="utf-8")

    report, _ = _fly(plan, tmp_path, out=out)

    assert report["suites"][0]["verdict"] == "pass"
    assert not (suite_dir / "stale.txt").exists()
    assert (suite_dir / SUITE_MARKER).is_file()
    assert (suite_dir / SUITE_MARKER).stat().st_size == 0


def test_readiness_uses_an_existing_empty_suite_folder(tmp_path: Path) -> None:
    """[X16] Provisional: an existing empty folder is adopted with its marker."""
    plan = readiness_plan_from_obj(_plan_doc())
    out = tmp_path / "out"
    suite_dir = out / "hit-calm"
    suite_dir.mkdir(parents=True)
    assert not any(suite_dir.iterdir())

    report, _ = _fly(plan, tmp_path, out=out)

    assert report["suites"][0]["verdict"] == "pass"
    assert (suite_dir / SUITE_MARKER).is_file()
    assert (suite_dir / SUITE_MARKER).stat().st_size == 0


def test_readiness_cli_refuses_an_unmarked_suite_folder_without_changes(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X16] Provisional: an unowned suite folder is refused before any flight."""
    out = tmp_path / "out"
    suite_dir = out / "hit-calm"
    suite_dir.mkdir(parents=True)
    keep = suite_dir / "keep.txt"
    keep.write_text("someone else's data", encoding="utf-8")
    plan_path = _write_yaml(tmp_path / "plan.yaml", _plan_doc())
    monkeypatch.setattr(sitl_module, "ensure_sitl", lambda: _sitl_paths(tmp_path))

    status = main(
        [
            "readiness",
            "--plan",
            str(plan_path),
            "--seed",
            "17",
            "--out",
            str(out),
        ]
    )

    assert status == 2
    assert SUITE_MARKER in capsys.readouterr().err
    assert keep.read_text(encoding="utf-8") == "someone else's data"
    assert not (suite_dir / SUITE_MARKER).exists()
    assert not (out / "readiness.json").exists()


def test_readiness_preflights_all_suite_folders_before_removing_any(
    tmp_path: Path,
) -> None:
    """[X16] Provisional: one unowned folder prevents deletion of other suites."""
    plan = readiness_plan_from_obj(
        _plan_doc([_suite("first", "hit"), _suite("second", "hit")])
    )
    out = tmp_path / "out"
    first = out / "first"
    first.mkdir(parents=True)
    (first / SUITE_MARKER).write_bytes(b"")
    stale = first / "stale.txt"
    stale.write_text("old", encoding="utf-8")
    second = out / "second"
    second.mkdir(parents=True)
    keep = second / "keep.txt"
    keep.write_text("keep", encoding="utf-8")

    with pytest.raises(ValueError, match=SUITE_MARKER):
        run_readiness(
            plan,
            seed=17,
            out=out,
            jobs=1,
            speedup=2.0,
            sitl_paths=_sitl_paths(tmp_path),
            instance_base=20,
            runner=_fake_readiness_runner,
        )

    assert stale.read_text(encoding="utf-8") == "old"
    assert keep.read_text(encoding="utf-8") == "keep"
    assert not (second / SUITE_MARKER).exists()
    assert not (out / "readiness.json").exists()


@pytest.mark.parametrize(
    "faults",
    (
        ["engaged+1000:SIM_NOT_A_PARAM=1"],
        "engaged+1000:SIM_GPS1_GLTCH_X=0.000072",
        [1],
    ),
    ids=("bad-text", "not-list", "not-string"),
)
def test_readiness_plan_refuses_invalid_faults_at_load(faults: Any) -> None:
    """[X16] Provisional: readiness fault texts are parsed while loading."""
    doc = _plan_doc([_suite("faulted", "hit", faults=faults)])
    with pytest.raises(ValueError, match="faults"):
        readiness_plan_from_obj(doc)


def test_readiness_faults_reach_every_run_and_are_confirmed_in_report(
    tmp_path: Path,
) -> None:
    """[X16] Provisional: suite faults reach every PlantSpec and report writes."""
    texts = [GLITCH, "commit:SIM_BARO_RND=1"]
    doc = _plan_doc(
        [
            _suite(
                "fault-confirmed",
                "hit",
                seeds=2,
                min_hits=2,
                faults=texts,
            )
        ]
    )
    plan = readiness_plan_from_obj(doc)
    assert [fault.to_text() for fault in plan.suites[0].faults] == texts
    assert plan.suites[0].settings()["faults"] == texts

    report, out = _fly(plan, tmp_path)
    suite = report["suites"][0]
    assert suite["settings"]["faults"] == texts
    assert suite["verdict"] == "pass"
    assert [row["faults_confirmed"] for row in suite["runs"]] == [True, True]
    for row in suite["runs"]:
        run_dir = out / suite["name"] / row["scenario"] / str(row["seed"])
        plant_doc = json.loads((run_dir / "plant.json").read_text(encoding="utf-8"))
        assert plant_doc["faults"] == texts


@pytest.mark.parametrize(
    ("expect", "suite_name"),
    (
        ("hit", "fault-missing"),
        ("hit", "fault-empty"),
        ("hit", "fault-unconfirmed"),
        ("safe", "fault-restore-unconfirmed"),
    ),
)
def test_readiness_hit_or_safe_fails_when_faults_are_not_confirmed(
    tmp_path: Path,
    expect: str,
    suite_name: str,
) -> None:
    """[X16] Provisional: a flight without confirmed fault writes proves nothing."""
    plan = readiness_plan_from_obj(
        _plan_doc([_suite(suite_name, expect, faults=[GLITCH])])
    )
    report, _ = _fly(plan, tmp_path)
    suite = report["suites"][0]
    assert suite["runs"][0]["faults_confirmed"] is False
    assert suite["verdict"] == "fail"
    assert report["ready_in_sim"] is False


def test_readiness_without_faults_reports_null_fault_confirmation(
    tmp_path: Path,
) -> None:
    """[X16] Provisional: runs with no configured faults have no confirmation."""
    plan = readiness_plan_from_obj(_plan_doc())
    report, _ = _fly(plan, tmp_path)
    assert report["suites"][0]["runs"][0]["faults_confirmed"] is None
    assert report["suites"][0]["settings"]["faults"] == []


class _PilotWire:
    """A byte transport standing in for SERIAL0."""

    def __init__(self) -> None:
        self.incoming = b""
        self.outgoing = mavlink2.MAVLink(None)
        self.requests: list[Any] = []

    def send(self, raw: bytes) -> None:
        self.requests.extend(self.outgoing.parse_buffer(raw))

    def recv(self) -> bytes:
        incoming, self.incoming = self.incoming, b""
        return incoming

    def text(self, text: str, ids: tuple[int, int]) -> None:
        fc = mavlink2.MAVLink(None, srcSystem=ids[0], srcComponent=ids[1])
        self.incoming += mavlink2.MAVLink_statustext_message(
            mavlink2.MAV_SEVERITY_INFO, text.encode("ascii")
        ).pack(fc)


def test_fault_fc_texts_begin_with_the_first_write_and_stop_at_200(
    probe_spec: RunSpec,
) -> None:
    """[X15] Provisional: faults.json keeps at most 200 post-write FC texts."""
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(
            external=True,
            faults=(parse_fault(GLITCH),),
            sitl_params={GPS_X: 0},
        ),
    )
    loop.fc_ids = (11, 12)
    wire = _PilotWire()
    loop.pilot = PilotLink(wire, *loop.fc_ids)
    loop.relay = SimpleNamespace(newest_boot_ms=None)
    loop._s0_boot = 90
    wire.text("before the first fault write", loop.fc_ids)
    wire.text("from another vehicle", (20, 12))
    loop._poll_pilot()
    assert loop.fc_texts == []

    scheduler = loop.fault_scheduler
    assert scheduler is not None
    scheduler.observe(MissionState.ENGAGED, 100)
    loop._pilot_periodic(1100)
    assert [msg.param_id for msg in wire.requests if msg.get_type() == "PARAM_SET"] == [
        GPS_X
    ]

    loop._s0_boot = 1110
    wire.text("GPS Glitch", loop.fc_ids)
    wire.text("foreign source", (20, 12))
    loop._poll_pilot()
    assert loop.fc_texts == [{"t_ms": 1110, "text": "GPS Glitch"}]

    loop._s0_boot = 1120
    for index in range(205):
        wire.text(f"text-{index:03d}", loop.fc_ids)
    loop._poll_pilot()
    assert len(loop.fc_texts) == 200
    assert loop.fc_texts[0] == {"t_ms": 1110, "text": "GPS Glitch"}
    assert loop.fc_texts[1] == {"t_ms": 1120, "text": "text-000"}
    assert loop.fc_texts[-1] == {"t_ms": 1120, "text": "text-198"}

    loop._write_faults()
    report = json.loads((probe_spec.out_dir / "faults.json").read_text(encoding="utf-8"))
    assert report["fc_texts"] == loop.fc_texts


def test_fault_pilot_poll_before_the_fc_link_exists_does_not_fail(
    probe_spec: RunSpec,
) -> None:
    """[X15] Provisional: the harness polls the pilot link while it waits for
    truth, before the FC link relay exists. Seen 2026-12-29: the slow GPS
    glitch flight ended at once with an AttributeError there."""
    loop = FullsimLoop(
        probe_spec,
        PlantSpec(
            external=True,
            faults=(parse_fault(GLITCH),),
            sitl_params={GPS_X: 0},
        ),
    )
    loop.fc_ids = (11, 12)
    wire = _PilotWire()
    loop.pilot = PilotLink(wire, *loop.fc_ids)
    loop.relay = None  # as ClosedLoop.run leaves it until truth has arrived
    wire.text("EKF3 IMU0 is using GPS", loop.fc_ids)
    loop._poll_pilot()
    assert loop.fc_texts == []
