"""Provisional rendered pictures and the bridge hold ([X18], [X14], [X12], [X4])."""

from __future__ import annotations

import json
import socket
import struct
import threading
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from skyweave2.drone.camera import CameraModel
from skyweave2.drone.fullsim import picture_service
from skyweave2.drone.fullsim.__main__ import _parse_args
from skyweave2.drone.fullsim.bridge import SimBridge, Simulator
from skyweave2.drone.fullsim.frames import quat_to_rot
from skyweave2.drone.fullsim.isaac_world import picture_camera_transform, picture_object_transform
from skyweave2.drone.fullsim.json_backend import MAGIC_16, backend_port
from skyweave2.drone.fullsim.loop import RENDERED_WALL_SCALE, FullsimLoop, PlantSpec
from skyweave2.drone.fullsim.model import load_model
from skyweave2.drone.fullsim.percepd_feed import RedBlobBackend
from skyweave2.drone.fullsim.picture_camera import PictureCamera, PictureRuntime
from skyweave2.drone.fullsim.picture_painter import PaintedPictureMaker
from skyweave2.drone.fullsim.picture_service import (
    LOOPBACK,
    VERSION,
    PictureClient,
    PictureError,
    PictureObject,
    PicturePose,
    PictureServer,
    picture_port,
)
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.harness.camera_sim import CameraSimConfig, Pose
from skyweave2.drone.harness.scenarios import DropoutWindow
from skyweave2.drone.harness.seeds import SeedSet, probe_seeds
from skyweave2.drone.harness.sitl_loop import ClosedLoop, RunSpec
from skyweave2.drone.harness.targets import StaticBalloon
from skyweave2.drone.percepd.detect import Detection
from skyweave2.drone.sitl import SitlPaths, free_instance

SEED = probe_seeds("S2", 2)[1]
POSE = Pose(pos_ned=(0.0, 0.0, 0.0), roll=0.03, pitch=0.08, yaw=-0.05)
PICTURE_POSE = PicturePose(POSE.pos_ned, (POSE.roll, POSE.pitch, POSE.yaw))
BALLOON = StaticBalloon(anchor_ned=(14.0, 2.0, -4.0), width_m=0.8, height_m=1.1)
OBJECT = PictureObject(BALLOON.name, BALLOON.anchor_ned, BALLOON.width_m, BALLOON.height_m)


class ObservedPainter(PaintedPictureMaker):
    def __init__(self) -> None:
        super().__init__()
        self.calls: list[tuple[CameraModel, PicturePose, list[PictureObject]]] = []

    def make(
        self, camera: CameraModel, pose: PicturePose, objects: Sequence[PictureObject]
    ) -> np.ndarray:
        self.calls.append((camera, pose, list(objects)))
        return super().make(camera, pose, objects)


class ObservedDetector(RedBlobBackend):
    image: np.ndarray

    def detect(self, frame: np.ndarray) -> list[Detection]:
        self.image = frame[..., ::-1]
        return super().detect(frame)


@contextmanager
def serving(maker: PaintedPictureMaker, *, hold_timeout_s: float = 5) -> Iterator[SimBridge]:
    instance = free_instance(65, 76)
    model = load_model("cone_x_tmotor")
    sim = Simulator(model, ReferencePlant(model))
    server = PictureServer(
        maker,
        kind="painted",
        scene="painted-horizon",
        instance=instance,
        hold_timeout_s=hold_timeout_s,
    )
    bridge = SimBridge(sim, instance=instance, picture_service=server)
    stop = threading.Event()
    thread = threading.Thread(target=bridge.serve, args=(stop,), daemon=True)
    thread.start()
    try:
        yield bridge
    finally:
        stop.set()
        thread.join(timeout=2)
        bridge.close()
    assert not thread.is_alive()


def _raw_message(header: dict) -> bytes:
    data = json.dumps(header).encode()
    return struct.pack("!II", len(data), 0) + data


def test_x18_picture_round_trip_matches_local_bytes() -> None:
    maker = ObservedPainter()
    nominal = CameraModel(
        lens="custom", f_px=850, cx=975, cy=620, dist=(0.08, -0.02, 0.003, -0.002, 0.01)
    )
    config = CameraSimConfig(boresight_error_rad=(0.03, 0.04, -0.02), stamp_late_ms=19)
    local_detector = ObservedDetector()
    local = PictureCamera(
        config,
        nominal=nominal,
        seed=SEED,
        sensor_step=False,
        runtime=PictureRuntime(local_detector),
    )
    remote_detector = ObservedDetector()
    with serving(maker) as bridge:
        server = bridge.picture_service
        assert server is not None
        client = PictureClient(bridge.instance, local.true_cam)
        try:
            assert client.hello == {
                "version": VERSION,
                "type": "hello",
                "kind": "painted",
                "scene": "painted-horizon",
                "unhonoured": [],
                "status": "Provisional",
            }
            remote = PictureCamera(
                config,
                nominal=nominal,
                seed=SEED,
                sensor_step=False,
                runtime=PictureRuntime(remote_detector),
                picture_client=client,
            )
            for k, pose in enumerate((POSE, replace(POSE, pitch=-0.18), POSE)):
                expected = local.capture(k, pose, (BALLOON,))
                assert remote.capture(k, pose, (BALLOON,)) == expected
                assert np.array_equal(local_detector.image, remote_detector.image)
                assert server.held
                client.release()
                assert not server.held
            received_camera, received_pose, objects = maker.calls[0]
            assert received_camera.r_body_cam == local.true_cam.r_body_cam
            assert received_camera.dist == local.true_cam.dist
            assert received_pose == PICTURE_POSE
            assert objects == [OBJECT]
            assert asdict(server.counters) == {
                "frames": 3,
                "released": 3,
                "disconnected": 0,
                "timed_out": 0,
                "refused": 0,
            }
        finally:
            client.close()


def test_x18_truncated_and_wrong_version_requests_are_refused() -> None:
    with serving(PaintedPictureMaker()) as bridge:
        server = bridge.picture_service
        assert server is not None
        address = (LOOPBACK, picture_port(bridge.instance))
        hello = _raw_message({"version": VERSION, "type": "hello"})
        with socket.create_connection(address, timeout=2) as raw:
            raw.sendall(hello[:-1])
            raw.shutdown(socket.SHUT_WR)
            assert raw.recv(1) == b""
        with socket.create_connection(address, timeout=2) as raw:
            raw.sendall(_raw_message({"version": VERSION + 1, "type": "hello"}))
            reply = b"".join(iter(lambda: raw.recv(1024), b""))
            header_size, body_size = struct.unpack_from("!II", reply)
            assert len(reply) == 8 + header_size and body_size == 0
            assert json.loads(reply[8:]) == {
                "version": VERSION,
                "type": "error",
                "message": "unsupported picture protocol version",
            }
        client = PictureClient(bridge.instance, CameraModel())
        client.close()
        assert server.counters.refused == 2


def test_x18_wrong_picture_size_is_refused_without_leaving_a_hold() -> None:
    class WrongSize(PaintedPictureMaker):
        def make(
            self, camera: CameraModel, pose: PicturePose, objects: Sequence[PictureObject]
        ) -> np.ndarray:
            return np.zeros((camera.height - 1, camera.width, 3), dtype=np.uint8)

    with serving(WrongSize()) as bridge:
        server = bridge.picture_service
        assert server is not None
        client = PictureClient(bridge.instance, CameraModel())
        try:
            with pytest.raises(PictureError, match="wrong picture size"):
                client.frame(0, 0, PICTURE_POSE, [OBJECT])
            assert not server.held
            assert server.counters.refused == 1
        finally:
            client.close()


@pytest.mark.parametrize("end_hold", ["released", "disconnected", "timed_out"])
def test_x18_picture_hold_answers_duplicates_and_resumes(
    end_hold: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    now = 0.0
    monkeypatch.setattr(picture_service, "time", SimpleNamespace(monotonic=lambda: now))
    with serving(PaintedPictureMaker(), hold_timeout_s=1) as bridge:
        server = bridge.picture_service
        assert server is not None
        servo = struct.Struct("<HHI16H")
        first = servo.pack(MAGIC_16, 1200, 0, *([1000] * 16))
        second = servo.pack(MAGIC_16, 1200, 1, *([1000] * 16))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sitl:
            sitl.settimeout(3)
            sitl.connect((LOOPBACK, backend_port(bridge.instance)))
            sitl.send(first)
            reply = sitl.recv(4096)
            client = PictureClient(bridge.instance, CameraModel())
            try:
                client.frame(0, 0, PICTURE_POSE, [OBJECT])
                sitl.send(second)  # pending, with no retry needed after the hold
                sitl.send(first)
                assert sitl.recv(4096) == reply
                assert bridge.sim.steps == 1
                if end_hold == "released":
                    client.release()
                elif end_hold == "disconnected":
                    client.close()
                else:
                    now = 2.0
                assert sitl.recv(4096) != reply
                assert bridge.sim.steps == 2
                assert bridge.counters.duplicates == 1
                assert asdict(server.counters) == {
                    "frames": 1,
                    "refused": 0,
                    **{
                        reason: int(reason == end_hold)
                        for reason in ("released", "disconnected", "timed_out")
                    },
                }
            finally:
                client.close()


def test_x18_picture_camera_keeps_timing_misses_and_drops() -> None:
    maker = ObservedPainter()
    config = CameraSimConfig(dropout_windows_ms=((0, 16),), stamp_late_ms=19, clutter_per_frame=40)
    with serving(maker) as bridge:
        client = PictureClient(bridge.instance, CameraModel())
        try:
            runtime = PictureRuntime(RedBlobBackend())

            def camera(settings: CameraSimConfig) -> PictureCamera:
                return PictureCamera(settings, seed=SEED, runtime=runtime, picture_client=client)

            pictures = camera(config)
            blank = pictures.capture(0, POSE, (BALLOON,))
            client.release()
            assert not blank.dropped and blank.packet.boxes == () and blank.packet.t_cap == 19
            assert maker.calls[0][2] == []
            present = pictures.capture(1, POSE, (BALLOON,))
            client.release()
            (box,) = present.packet.boxes
            centre = present.truth.get(BALLOON.name).center_px
            assert centre is not None
            assert np.linalg.norm(np.asarray(box.center) - centre) <= 1.5
            assert maker.calls[1][2] == [OBJECT]
            missed = camera(replace(config, dropout_p=1)).capture(2, POSE, (BALLOON,))
            client.release()
            assert not missed.dropped and missed.packet.boxes == () and maker.calls[2][2] == []
            dropped = camera(replace(config, frame_drop_p=1)).capture(3, POSE, (BALLOON,))
            client.release()
            assert dropped.dropped and len(maker.calls) == 3
            assert runtime.percepd.grabbed == 3
        finally:
            client.close()


def test_x18_plant_spec_and_cli() -> None:
    with pytest.raises(ValueError, match="--external"):
        PlantSpec(pictures="rendered")
    with pytest.raises(ValueError, match="--external"):
        PlantSpec(pictures="painted", external=True)
    spec = PlantSpec(pictures="rendered", external=True)
    assert spec.effective_wall_scale == RENDERED_WALL_SCALE == 40.0
    assert replace(spec, wall_scale=51).effective_wall_scale == 51
    serve = _parse_args(
        [
            "serve",
            "--plant",
            "isaac",
            "--pictures",
            "--scene",
            "forest/sun_low",
            "--assets",
            "local-assets",
            "--seed",
            str(SEED),
        ]
    )
    assert serve.pictures is True and serve.scene == "forest/sun_low"
    assert serve.assets == "local-assets"
    loop = _parse_args(["loop", "--pictures", "rendered", "--external", "--seed", str(SEED)])
    assert loop.pictures == "rendered" and loop.external


@pytest.mark.parametrize("delivery_raises", [False, True])
def test_x18_loop_releases_and_records_hello(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    delivery_raises: bool,
) -> None:
    with serving(ObservedPainter()) as bridge:
        server = bridge.picture_service
        assert server is not None
        spec = RunSpec(
            scenario="S2",
            seed=SEED,
            seed_set=SeedSet.PROBE,
            instance=bridge.instance,
            out_dir=tmp_path,
            sitl_paths=SitlPaths(binary=Path("arducopter"), parm=Path("copter.parm")),
        )
        loop = FullsimLoop(spec, PlantSpec(external=True, pictures="rendered"))
        assert loop.picture_gate is None

        def deliver(harness: ClosedLoop, t: int) -> None:
            assert harness is loop and isinstance(loop.camera, PictureCamera)
            frame = loop.camera.capture(loop._frame_k, POSE, loop.world.scene)
            assert frame.truth.frame_seq == 0 and server.held
            if delivery_raises:
                raise RuntimeError("delivery failed")

        def run(harness: ClosedLoop) -> SimpleNamespace:
            assert harness is loop
            loop._start_camera(0)
            loop.script.dropouts.append(DropoutWindow(start_ms=0, end_ms=10, kind="short"))
            loop._apply_dropouts()
            assert loop.camera.picture_client is loop.picture_client
            if delivery_raises:
                with pytest.raises(RuntimeError, match="delivery failed"):
                    loop._deliver_frame(30)
            else:
                loop._deliver_frame(30)
            assert not server.held and server.counters.released == 1
            return SimpleNamespace()

        monkeypatch.setattr(ClosedLoop, "_deliver_frame", deliver)
        monkeypatch.setattr(ClosedLoop, "run", run)
        loop.run()
        plant = json.loads((tmp_path / "plant.json").read_text())
        assert plant["pictures"] == "rendered"
        assert plant["picture_service"] == {"type": "hello", "version": VERSION, **server.hello}


def test_x18_isaac_camera_and_ellipsoid_transforms() -> None:
    origin = np.array([5.0, -8.0, 0.2])
    pose = PicturePose((3.0, 4.0, -2.0), (0.0, 0.0, np.pi / 2))
    camera = CameraModel.named(mount="cone_up")
    position, orientation = picture_camera_transform(origin, camera, pose)
    assert position == pytest.approx([9.0, -5.0, 2.2])
    # With yaw east, body nose points east and body right points south.
    # Map each optical axis through the mount, body and world conversion.
    body_in_enu = np.diag([1.0, -1.0, -1.0])
    assert quat_to_rot(orientation) == pytest.approx(
        body_in_enu @ camera.rotation() @ np.diag([1.0, -1.0, -1.0]), abs=1e-12
    )
    centre, scale = picture_object_transform(origin, OBJECT)
    assert centre == pytest.approx([7.0, 6.0, 4.2])
    assert scale == pytest.approx([0.4, 0.4, 0.55])
