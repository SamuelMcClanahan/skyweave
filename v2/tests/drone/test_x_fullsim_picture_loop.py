"""[X14] on the local reference loop, Provisional."""

from __future__ import annotations

import hashlib
import json
import math
import socket
import struct
import threading
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

import skyweave2.drone.fullsim.loop as loop_module
import skyweave2.drone.sitl as sitl_module
from skyweave2.drone.core import CompanionCore
from skyweave2.drone.fullsim.__main__ import main
from skyweave2.drone.fullsim.bridge import SimBridge
from skyweave2.drone.fullsim.json_backend import backend_port
from skyweave2.drone.fullsim.loop import FullsimLoop, PlantSpec, run_fullsim
from skyweave2.drone.fullsim.percepd_feed import RedBlobBackend
from skyweave2.drone.fullsim.picture_camera import DetectionFrame, PictureCamera
from skyweave2.drone.harness.batch import DEFAULT_SPEEDUP
from skyweave2.drone.harness.camera_sim import Pose, SyntheticCamera
from skyweave2.drone.harness.scenarios import DropoutWindow
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import RunResult, RunSpec
from skyweave2.drone.packets import DetectionPacket
from skyweave2.drone.percepd.detect import Detection
from skyweave2.drone.recording import Recorder, Stream, read_records
from skyweave2.drone.sitl import SitlPaths, free_instance


@pytest.fixture
def probe_spec(tmp_path: Path) -> RunSpec:
    return RunSpec(
        scenario="S2",
        seed=probe_seeds("S2", 1)[0],
        seed_set=SeedSet.PROBE,
        out_dir=tmp_path,
        sitl_paths=SitlPaths(binary=Path("arducopter"), parm=Path("copter.parm")),
    )


def test_x14_loop_rebuilds_camera_with_the_same_percepd(probe_spec: RunSpec) -> None:
    """[X14], [X12]: timing-window replacement preserves the backend and counters."""
    loop = FullsimLoop(probe_spec, PlantSpec(pictures="painted", sensor_step=False))
    loop._start_camera(100)
    first = loop.camera
    assert isinstance(first, PictureCamera)
    first.capture(0, Pose(pos_ned=(0, 0, 0)), loop.world.scene)
    loop.script.dropouts.append(DropoutWindow(start_ms=105, end_ms=130, kind="short"))
    loop._frame_k = 1
    loop._apply_dropouts()
    rebuilt = loop.camera
    assert isinstance(rebuilt, PictureCamera) and rebuilt is not first
    assert rebuilt.t0_ms == first.t0_ms == 100 and loop._frame_k == 1
    assert rebuilt.runtime is first.runtime is loop.picture_runtime
    assert rebuilt.runtime.percepd.grabbed == 1
    missed = rebuilt.capture(loop._frame_k, Pose(pos_ned=(0, 0, 0)), loop.world.scene)
    assert missed.packet.boxes == () and missed.packet.frame_seq == 1
    assert rebuilt.runtime.percepd.sent == 2
    loop._apply_dropouts()
    assert loop.camera is rebuilt


def test_x14_loop_delivers_the_painted_packet_to_the_companion(probe_spec: RunSpec) -> None:
    """[X14], [P1]: harness delivery records the red detector's packet in the core."""
    loop = FullsimLoop(probe_spec, PlantSpec(pictures="painted", sensor_step=False))
    gate = loop.picture_gate
    runtime = loop.picture_runtime
    assert gate is not None and runtime is not None and loop.target_bearing_deg is not None

    class GatedDetector(RedBlobBackend):
        def detect(self, frame: np.ndarray) -> list[Detection]:
            assert gate.locked()
            return super().detect(frame)

    runtime.percepd.backend = GatedDetector()
    path = probe_spec.out_dir / "recording.jsonl"
    recorder = Recorder(path)
    try:
        loop.core = CompanionCore(loop.config.with_tracker(0), recorder=recorder)
        loop._start_camera(100)
        altitude = float(loop.world.scene[0].position(100)[2])
        pose = Pose(pos_ned=(0, 0, altitude), yaw=math.radians(loop.target_bearing_deg))
        loop.truth.add(100, pose, (0.0, 0.0, 0.0))
        due = loop._next_frame()
        assert due is not None
        loop._deliver_frame(due[0])
    finally:
        recorder.close()
    (record,) = [record for record in read_records(path) if record.stream is Stream.DETECTION]
    assert not gate.locked()
    assert isinstance(record.packet, DetectionPacket)
    assert record.packet.t_cap == 100 and record.packet.frame_seq == 0
    (box,) = record.packet.boxes
    assert box.conf == 1.0
    assert runtime.report()["target_found"] == 1


@pytest.mark.parametrize(
    ("options", "message"),
    [
        ({"external": True, "pictures": "painted"}, "--external"),
        ({"pictures": "rendered"}, "pictures must be"),
        ({"detector": "unknown"}, "detector must be"),
        ({"pictures": "painted", "detector": "onnx"}, "--model PATH"),
        ({"sensor_step": 0}, "sensor_step must be a bool"),
    ],
)
def test_x14_plant_spec_refuses_invalid_picture_settings(options: dict, message: str) -> None:
    """[X14], [X12]: pictures and detector options are validated before SITL."""
    with pytest.raises(ValueError, match=message):
        PlantSpec(**options)


def test_x14_painted_bridge_waits_then_resumes_after_a_camera_error(probe_spec: RunSpec) -> None:
    """[X14], [X4]: only a new servo frame waits at the gate, with safe unwind."""
    loop = FullsimLoop(probe_spec, PlantSpec(pictures="painted"))
    assert loop.sim is not None and loop.picture_gate is not None
    gate = loop.picture_gate
    attempted = threading.Event()

    class ObservedGate:
        def __enter__(self) -> None:
            attempted.set()
            gate.acquire()

        def __exit__(self, *exc: object) -> None:
            gate.release()

    instance = free_instance(43, 50)
    address = (socket.gethostbyname("localhost"), backend_port(instance))
    bridge = SimBridge(loop.sim, instance=instance, step_gate=ObservedGate())
    stop = threading.Event()
    serving = threading.Thread(target=bridge.serve, args=(stop,), daemon=True)
    try:
        serving.start()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
            client.settimeout(1.0)
            client.connect(address)
            servo = struct.Struct("<HHI16H")
            first = servo.pack(18458, 1200, 0, *([1000] * 16))
            client.send(first)
            reply = client.recv(4096)
            attempted.clear()
            with pytest.raises(RuntimeError, match="camera error"), gate:
                client.send(first)
                assert client.recv(4096) == reply
                assert not attempted.is_set()
                pending = servo.pack(18458, 1200, 1, *([1000] * 16))
                client.send(pending)
                assert attempted.wait(timeout=1)
                assert loop.sim.steps == 1
                client.send(pending)
                raise RuntimeError("camera error")
            next_reply = client.recv(4096)
            assert next_reply != reply and client.recv(4096) == next_reply
            assert loop.sim.steps == 2 and bridge.counters.duplicates == 2
    finally:
        stop.set()
        serving.join(timeout=1)
        bridge.close()
    assert not serving.is_alive()


def test_x14_reports_pictures_and_leaves_the_default_plant_bytes_intact(
    probe_spec: RunSpec,
) -> None:
    """[X14], [X12]: reports describe the actual picture run and optional cost."""
    legacy = FullsimLoop(probe_spec, PlantSpec())
    legacy._start_camera(0)
    assert legacy.picture_gate is None and type(legacy.camera) is SyntheticCamera
    legacy._write_plant()
    legacy._write_detect()
    path = probe_spec.out_dir / "plant.json"
    # SHA-256 of this exact fixture's plant.json from the box-only loop.
    assert hashlib.sha256(path.read_bytes()).hexdigest() == (
        "4c990d6cdfa77f30c59be38b2ee0533c603331ce4316a44cadbde772e4720e58"
    )
    baseline = json.loads(path.read_text())
    detect_path = probe_spec.out_dir / "detect.json"
    assert not detect_path.exists()

    loop = FullsimLoop(probe_spec, PlantSpec(pictures="painted", sensor_step=False))
    loop._write_plant()
    assert json.loads(path.read_text()) == {
        **baseline,
        "pictures": "painted",
        "detector": "red",
        "sensor_step": False,
        "box_noise_applied": False,
    }
    runtime = loop.picture_runtime
    assert runtime is not None
    runtime.frames.extend(
        [
            DetectionFrame(True, True, 2.0, 0, 1.0, 0.0, 4.0),
            DetectionFrame(True, False, 6.0, 1, 2.0, 0.0, 5.0),
            DetectionFrame(True, False, None, 0, 3.0, 0.0, 6.0),
            DetectionFrame(False, False, None, 2, 4.0, 0.0, 7.0),
        ]
    )
    runtime.percepd.grabbed = 5
    runtime.percepd.processed = runtime.percepd.sent = 4
    runtime.percepd.detect_errors = 1
    loop._write_detect()
    assert json.loads(detect_path.read_text()) == {
        "status": "Provisional",
        "frames_delivered": 4,
        "target_wholly_in_view": 3,
        "target_found": 1,
        "centre_error_px": {"median": 4.0, "max": 6.0},
        "unmatched_boxes": 3,
        "percepd": {"grabbed": 5, "processed": 4, "sent": 4, "detect_errors": 1},
        "mean_wall_ms": {"paint": 2.5, "sensor": 0.0, "detect_pack": 5.5},
    }
    detect_path.unlink()
    detect_path.mkdir()  # an unwritable report path must leave a finished run intact
    loop._write_detect()
    assert detect_path.is_dir()


def test_x14_cli_forwards_the_picture_options_to_plant_spec(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """[X14], [X12]: the CLI builds a validated spec at the SITL boundary."""
    model = tmp_path / "model.onnx"

    def run_at_sitl_boundary(spec: RunSpec, plant: PlantSpec) -> RunResult:
        assert plant.pictures == "painted" and plant.detector == "onnx"
        assert plant.detector_model == model and not plant.sensor_step
        spec.out_dir.mkdir(parents=True)
        (spec.out_dir / "plant.json").write_text('{"pictures":"painted"}', encoding="utf-8")
        return RunResult(
            spec=spec,
            end_reason=END_LANDED,
            replay_ok=True,
            replay_mismatch=None,
            scorecard={"passed": True, "final_state": "landed", "checks": []},
            recording=spec.out_dir / "recording.jsonl",
            scorecard_path=spec.out_dir / "scorecard.json",
        )

    monkeypatch.setattr(sitl_module, "ensure_sitl", lambda: SitlPaths(binary=model, parm=model))
    monkeypatch.setattr(loop_module, "run_fullsim", run_at_sitl_boundary)
    args = [
        "loop",
        "--seed",
        str(probe_seeds("S2", 1)[0]),
        "--out",
        str(tmp_path),
        "--pictures",
        "painted",
        "--detector",
        "onnx",
        "--no-sensor-step",
    ]
    assert main(args) == 2
    assert "--detector onnx needs --model PATH" in capsys.readouterr().err
    assert main([*args, "--model", str(model)]) == 0
    assert json.loads(capsys.readouterr().out)["plant"]["pictures"] == "painted"


@pytest.mark.slow
@pytest.mark.sitl
def test_x14_s2_lands_and_replays_with_painted_pictures(
    probe_spec: RunSpec,
    sitl_paths: SitlPaths,
) -> None:
    """[X14], [X12], [P1]: S2 probe seed index 1 closes the loop through percepd."""
    spec = replace(
        probe_spec,
        seed=probe_seeds("S2", 2)[1],
        speedup=DEFAULT_SPEEDUP,
        instance=free_instance(),
        sitl_paths=sitl_paths,
    )
    result = run_fullsim(
        spec, PlantSpec(vehicle="cone_x_tmotor", pictures="painted", detector="red")
    )
    assert result.end_reason == END_LANDED
    assert result.replay_ok, result.replay_mismatch
    assert result.scorecard["passed"], result.scorecard["checks"]
    report = json.loads((spec.out_dir / "detect.json").read_text())
    assert report["target_wholly_in_view"] > 0
    assert report["target_found"] / report["target_wholly_in_view"] >= 0.95
