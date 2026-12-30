"""[X14], [X9], [C2] and [P1]. Painted camera and real percepd, Provisional."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from skyweave2.drone import packets
from skyweave2.drone.camera import CameraModel
from skyweave2.drone.fullsim.percepd_feed import RedBlobBackend
from skyweave2.drone.fullsim.picture_camera import SKY_RGB, PictureCamera, PictureRuntime
from skyweave2.drone.harness.camera_sim import CameraSimConfig, Pose, SyntheticCamera
from skyweave2.drone.harness.seeds import probe_seeds
from skyweave2.drone.harness.targets import StaticBalloon
from skyweave2.drone.percepd.detect import Detection

POSE = Pose(pos_ned=(0.0, 0.0, -6.0))
BALLOON = StaticBalloon(anchor_ned=(20.0, 0.0, -6.0), width_m=0.7, height_m=0.5)
SEED, OTHER_SEED = probe_seeds("S2", 2)


def camera(config: CameraSimConfig, *, nominal: CameraModel | None = None) -> PictureCamera:
    return PictureCamera(
        config,
        seed=SEED,
        runtime=PictureRuntime(RedBlobBackend()),
        sensor_step=False,
        nominal=nominal,
    )


class WireCapture(PictureRuntime):
    received: packets.DetectionPacket | None = None

    def send(self, packet: packets.DetectionPacket) -> bool:
        sent = super().send(packet)
        self.received = self.packet
        return sent


def test_x14_picture_packet_survives_wire_with_harness_time_and_truth() -> None:
    """[X14], [C2], [P1]: a wire packet keeps the true frame and late stamp."""
    config = CameraSimConfig(
        stamp_late_ms=4, stamp_jitter_ms=2, stamp_jitter_max_ms=5, latency_jitter_ms=1
    )
    box_camera = SyntheticCamera(config, seed=SEED, t0_ms=1_000)
    runtime = WireCapture(RedBlobBackend())
    pictures = PictureCamera(
        replace(config, center_sigma_px=100, size_sigma_frac=2),
        seed=SEED,
        runtime=runtime,
        sensor_step=False,
        t0_ms=1_000,
    )
    k = 9  # percepd has grabbed no frames before this one
    reference = box_camera.capture(k, POSE, (BALLOON,))
    result = pictures.capture(k, POSE, (BALLOON,))
    assert replace(result, packet=reference.packet) == reference
    assert result.packet.t_cap == reference.packet.t_cap > result.t_true_ms
    assert result.packet.frame_seq == k
    assert result.packet is runtime.received
    assert packets.decode(packets.PacketKind.DETECTION, packets.encode(result.packet)) == (
        result.packet
    )
    (box,) = result.packet.boxes
    (reference_box,) = reference.packet.boxes
    assert box.center == pytest.approx(reference.truth.get("balloon").center_px, abs=1.5)
    assert (box.w, box.h) == pytest.approx((reference_box.w, reference_box.h), abs=3)


def test_x14_lens_distortion_and_boresight_match_truth() -> None:
    """[X14], [C2]: paint at the true mount's distorted centre and size."""
    config = CameraSimConfig(boresight_error_rad=(0.02, 0.04, -0.09))
    nominal = CameraModel(dist=(-0.13, 0.03, 0.004, -0.003, 0.0))
    balloon = replace(BALLOON, anchor_ned=(20, 10, -4))
    frame = camera(config, nominal=nominal).capture(0, POSE, (balloon,))
    reference = SyntheticCamera(config, seed=SEED, nominal=nominal).capture(0, POSE, (balloon,))
    (box,) = frame.packet.boxes
    (reference_box,) = reference.packet.boxes
    assert frame.truth == reference.truth
    assert box.center == pytest.approx(frame.truth.get("balloon").center_px, abs=1.5)
    assert (box.w, box.h) == pytest.approx((reference_box.w, reference_box.h), abs=3)


def test_x14_two_objects_and_detector_dropout() -> None:
    """[X14], [P1]: decoys are painted, and detector misses still send a packet."""
    bird = replace(BALLOON, name="bird", anchor_ned=(20, 4, -6))
    pictures = camera(CameraSimConfig(dropout_windows_ms=((0, 16),), stamp_late_ms=17))
    missed = pictures.capture(0, POSE, (BALLOON, bird))
    assert not missed.dropped and missed.packet.t_cap == 17 and missed.packet.boxes == ()
    frame = pictures.capture(1, POSE, (BALLOON, bird))
    assert sorted(box.center[0] for box in frame.packet.boxes) == pytest.approx(
        [frame.truth.get(obj.name).center_px[0] for obj in (BALLOON, bird)], abs=1.5
    )
    assert pictures.runtime.report()["percepd"]["sent"] == 2
    random_miss = camera(CameraSimConfig(dropout_p=1)).capture(1, POSE, (BALLOON, bird))
    assert not random_miss.dropped and random_miss.packet.boxes == ()


def test_x14_frame_drops_leave_percepd_and_sequence_untouched() -> None:
    """[X14], [P1]: full-frame drops use harness timing with no grabbed picture."""
    config = CameraSimConfig(frame_drop_p=1, burst_per_s=20, latency_jitter_ms=5)
    runtime = PictureRuntime(RedBlobBackend())
    pictures = PictureCamera(config, seed=SEED, runtime=runtime)
    expected = SyntheticCamera(config, seed=SEED).capture(3, POSE, (BALLOON,))
    assert expected.dropped and pictures.capture(3, POSE, (BALLOON,)) == expected
    assert runtime.percepd.grabbed == 0 and not runtime.frames
    rebuilt = PictureCamera(
        replace(config, frame_drop_p=0, burst_per_s=0),
        seed=SEED,
        runtime=runtime,
        sensor_step=False,
    )
    assert rebuilt.capture(4, POSE, (BALLOON,)).packet.frame_seq == 4
    assert runtime.percepd.grabbed == 1


def test_x14_detector_error_leaves_a_gap_without_stopping_the_camera() -> None:
    """[X14], [P1]: a detector error skips the packet and later frames still arrive."""

    class FailOnce(RedBlobBackend):
        failed = False

        def detect(self, frame: np.ndarray) -> list[Detection]:
            if not self.failed:
                self.failed = True
                raise RuntimeError("detector failure")
            return super().detect(frame)

    runtime = PictureRuntime(FailOnce())
    pictures = PictureCamera(CameraSimConfig(), seed=SEED, runtime=runtime, sensor_step=False)
    failed = pictures.capture(0, POSE, (BALLOON,))
    assert failed.dropped and not failed.packet.boxes
    good = pictures.capture(1, POSE, (BALLOON,))
    assert not good.dropped and good.packet.frame_seq == 1 and len(good.packet.boxes) == 1
    assert runtime.report()["percepd"] == {
        "grabbed": 2,
        "processed": 1,
        "sent": 1,
        "detect_errors": 1,
    }


def test_x14_clutter_is_painted_and_percepd_applies_its_box_limit() -> None:
    """[X14], [P1]: harness clutter becomes red regions subject to max_boxes."""
    pictures = camera(CameraSimConfig(clutter_per_frame=60, dropout_windows_ms=((16, 32),)))
    frame = pictures.capture(0, POSE, (BALLOON,))
    assert len(frame.packet.boxes) == pictures.runtime.percepd.config.max_boxes == 20
    assert pictures.capture(1, POSE, (BALLOON,)).packet.boxes == ()


class PictureCapture(RedBlobBackend):
    image: np.ndarray

    def detect(self, frame: np.ndarray) -> list[Detection]:
        self.image = frame[..., ::-1]  # the RGB capture, as seen across the source boundary
        return super().detect(frame)


def test_x14_sensor_and_packets_are_frame_seeded() -> None:
    """[X14], [X9], [P1]: camera draws depend on the seed and frame index."""

    def sample(seed: int) -> tuple[bytes, np.ndarray]:
        backend = PictureCapture()
        pictures = PictureCamera(CameraSimConfig(), seed=seed, runtime=PictureRuntime(backend))
        frame = pictures.capture(5, POSE, (BALLOON,))
        return packets.encode(frame.packet), backend.image

    first, image = sample(SEED)
    second, repeated_image = sample(SEED)
    _, other_image = sample(OTHER_SEED)
    assert first == second and np.array_equal(image, repeated_image)
    assert not np.array_equal(image, other_image)


def test_x14_pitched_camera_sees_more_sky() -> None:
    """[X14]: the horizon moves with true vehicle attitude and camera boresight."""
    backend = PictureCapture()
    pictures = PictureCamera(
        CameraSimConfig(),
        seed=SEED,
        runtime=PictureRuntime(backend),
        sensor_step=False,
    )
    pictures.capture(0, POSE, ())
    assert backend.image[500, 950].tolist() == list(SKY_RGB)
    level = backend.image
    level_sky = np.count_nonzero(backend.image[..., 2] == SKY_RGB[2])
    pictures.capture(1, replace(POSE, pitch=0.2, roll=0.05), ())
    assert np.count_nonzero(backend.image[..., 2] == SKY_RGB[2]) > level_sky
    pictures.capture(2, POSE, ())
    assert np.array_equal(backend.image, level)
    tilted = PictureCamera(
        CameraSimConfig(boresight_error_rad=(0, 0.2, 0)),
        seed=SEED,
        runtime=PictureRuntime(backend),
        sensor_step=False,
    )
    tilted.capture(1, POSE, ())
    assert np.count_nonzero(backend.image[..., 2] == SKY_RGB[2]) > level_sky


def test_x14_red_blob_regions_are_separate_with_exact_edges() -> None:
    """[X14], [C2]: output follows pixel edges, area order, and the four-pixel floor."""
    image = np.zeros((12, 18, 3), dtype=np.uint8)
    image[1:3, 2:4, 2] = 230
    image[4:7, 10:15, 2] = 230
    image[7, 15, 2] = 230  # diagonal neighbour extends the larger region
    image[10, :3, 2] = 230
    backend = RedBlobBackend()
    assert backend.detect(image) == [
        Detection(x1=10, y1=4, x2=16, y2=8, conf=1, class_id=0),
        Detection(x1=2, y1=1, x2=4, y2=3, conf=1, class_id=0),
    ]
    assert backend.detect(image[9:]) == []
