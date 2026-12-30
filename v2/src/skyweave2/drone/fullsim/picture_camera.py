"""Provisional pictures through the real percepd pipeline ([X14], [X18])."""

from __future__ import annotations

import math
import time
from collections.abc import Sequence
from dataclasses import dataclass, replace
from statistics import mean, median
from typing import Any, cast

import numpy as np

from skyweave2.drone import packets
from skyweave2.drone.camera import CameraModel
from skyweave2.drone.fullsim.picture_painter import GROUND_RGB as GROUND_RGB
from skyweave2.drone.fullsim.picture_painter import SKY_RGB as SKY_RGB
from skyweave2.drone.fullsim.picture_painter import (
    Ellipse,
    PaintedPictureMaker,
    picture_rotation,
    project_ellipse,
)
from skyweave2.drone.fullsim.picture_service import PictureClient, PictureObject, PicturePose
from skyweave2.drone.fullsim.sensor import SensorModel
from skyweave2.drone.harness.camera_sim import CameraSimConfig, Frame, Pose, SyntheticCamera
from skyweave2.drone.harness.targets import Trajectory
from skyweave2.drone.percepd.detect import Backend
from skyweave2.drone.percepd.pipeline import Percepd, PipelineConfig
from skyweave2.drone.percepd.sources import EndOfSource
from skyweave2.drone.percepd.sources import Frame as SourceFrame

_DROPOUT_STREAM = 0x504943


class _PictureSource:
    """One pending [C1] capture on the harness clock, in percepd's BGR order."""

    def __init__(self) -> None:
        self.frame: SourceFrame | None = None
        self.t_cap = 0
        self.frame_seq = 0

    def open(self) -> None:
        """The simulation owns the source."""

    def close(self) -> None:
        """The simulation owns the source."""

    def clock(self) -> int:
        return self.t_cap

    def read(self) -> SourceFrame:
        frame, self.frame = self.frame, None
        if frame is None:
            raise EndOfSource
        return frame


@dataclass(frozen=True, slots=True)
class DetectionFrame:
    """The small amount of [X14] evidence retained for one delivered frame."""

    target_in_view: bool
    target_found: bool
    nearest_centre_error_px: float | None
    unmatched_boxes: int
    paint_ms: float
    sensor_ms: float
    detect_pack_ms: float


def detection_frame(
    packet: packets.DetectionPacket,
    true_cam: CameraModel,
    target: Ellipse | None,
    painted: Sequence[Ellipse],
    paint_ms: float,
    sensor_ms: float,
    detect_pack_ms: float,
) -> DetectionFrame:
    """One frame's [X14] evidence: the packet's boxes against the painted ellipses.

    ``target`` is the target's ellipse through the true camera (``None`` when it
    is behind the camera), and ``painted`` holds every ellipse in the picture.
    """
    width, height = true_cam.width, true_cam.height
    sx, sy = packets.FLIGHT_GRID_WIDTH / width, packets.FLIGHT_GRID_HEIGHT / height
    centres = [
        ((u + 0.5) / sx - 0.5, (v + 0.5) / sy - 0.5)
        for u, v in (box.center for box in packet.boxes)
    ]
    in_view = target is not None and target.wholly_in_view(width, height)
    error = None
    found = False
    if in_view and target is not None:
        error = min(
            (math.hypot((u - target.u) * sx, (v - target.v) * sy) for u, v in centres),
            default=None,
        )
        found = any(target is ellipse for ellipse in painted) and any(
            target.contains(u, v) for u, v in centres
        )
    return DetectionFrame(
        in_view,
        found,
        error,
        sum(not any(ellipse.contains(u, v) for ellipse in painted) for u, v in centres),
        paint_ms,
        sensor_ms,
        detect_pack_ms,
    )


class PictureRuntime:
    """One run's source, percepd, wire receiver and detection evidence."""

    def __init__(self, backend: Backend) -> None:
        self.source = _PictureSource()
        self.packet: packets.DetectionPacket | None = None
        self.percepd = Percepd(
            self.source,
            backend,
            self,
            self.source.clock,
            PipelineConfig(every_frame=True, stats_interval_ms=0),
        )
        self.frames: list[DetectionFrame] = []

    def send(self, packet: packets.DetectionPacket) -> bool:
        packet = replace(packet, frame_seq=self.source.frame_seq)
        self.packet = cast(
            packets.DetectionPacket,
            packets.decode(packets.PacketKind.DETECTION, packets.encode(packet)),
        )
        return True

    def detect(
        self,
        image: np.ndarray,
        t_cap: int,
        frame_seq: int,
    ) -> packets.DetectionPacket | None:
        self.source.t_cap = t_cap
        self.source.frame_seq = frame_seq
        # The synchronous pipeline can read a BGR view of this frame in place.
        self.source.frame = SourceFrame(image=image[..., ::-1], t_cap=t_cap)
        self.percepd.grab_step()
        self.percepd.process_step()
        packet, self.packet = self.packet, None
        return packet

    def report(self) -> dict[str, Any]:
        """Summarize coverage and nearest-box error on wholly visible frames."""
        frames = self.frames
        in_view = [frame for frame in frames if frame.target_in_view]
        errors = [
            frame.nearest_centre_error_px
            for frame in in_view
            if frame.nearest_centre_error_px is not None
        ]
        return {
            "status": "Provisional",
            "frames_delivered": len(frames),
            "target_wholly_in_view": len(in_view),
            "target_found": sum(frame.target_found for frame in in_view),
            "centre_error_px": {
                "median": median(errors) if errors else None,
                "max": max(errors, default=None),
            },
            "unmatched_boxes": sum(frame.unmatched_boxes for frame in frames),
            "percepd": {
                "grabbed": self.percepd.grabbed,
                "processed": self.percepd.processed,
                "sent": self.percepd.sent,
                "detect_errors": self.percepd.detect_errors,
            },
            "mean_wall_ms": {
                "paint": mean(frame.paint_ms for frame in frames) if frames else None,
                "sensor": mean(frame.sensor_ms for frame in frames) if frames else None,
                "detect_pack": mean(frame.detect_pack_ms for frame in frames) if frames else None,
            },
        }


class PictureCamera(SyntheticCamera):
    """Keep harness timing and truth, replacing its box errors with pixels ([X14]).

    The per-object dropout draws use this camera's own seeded stream. Percepd's
    contiguous grab counter cannot represent harness skips, so the wire sender
    replaces ``frame_seq`` with the harness index before encoding. A picture
    client leaves the frame held for its caller to release after delivery.
    Pixel-space synthetic clutter is painted only on the local route.
    """

    def __init__(
        self,
        config: CameraSimConfig,
        *,
        seed: int,
        runtime: PictureRuntime,
        target: str = "balloon",
        sensor_step: bool = True,
        nominal: CameraModel | None = None,
        t0_ms: int = 0,
        picture_client: PictureClient | None = None,
    ) -> None:
        super().__init__(
            replace(config, center_sigma_px=0.0, size_sigma_frac=0.0),
            seed=seed,
            nominal=nominal,
            t0_ms=t0_ms,
        )
        self.runtime = runtime
        self.target = target
        self.sensor = SensorModel() if sensor_step else None
        self.picture_client = picture_client
        self._painter = PaintedPictureMaker() if picture_client is None else None

    def _scene_objects(
        self,
        k: int,
        pose: PicturePose,
        r_ned_b: np.ndarray,
        scene: Sequence[Trajectory],
        t_true: int,
    ) -> tuple[Ellipse | None, list[Ellipse], list[PictureObject]]:
        cfg = self.config
        window = self.in_dropout_window(t_true)
        misses = (
            np.random.default_rng([self.seed, k, _DROPOUT_STREAM]).random(len(scene))
            < cfg.dropout_p
            if cfg.dropout_p > 0 and not window
            else np.zeros(len(scene), dtype=bool)
        )
        target = None
        visible = []
        show = []
        for obj, miss in zip(scene, misses, strict=True):
            if not obj.present(t_true):
                continue
            north, east, down = (float(value) for value in obj.position(t_true))
            shape = PictureObject(
                obj.name, (north, east, down), float(obj.width_m), float(obj.height_m)
            )
            ellipse = project_ellipse(self.true_cam, r_ned_b, pose.pos_ned, shape)
            if obj.name == self.target:
                target = ellipse
            if not window and not miss:
                show.append(shape)
                if ellipse is not None:
                    visible.append(ellipse)
        if self.picture_client is None and not window:
            visible.extend(Ellipse(*box.center, box.w, box.h) for box in self._clutter(k))
        return target, visible, show

    def _record(
        self,
        packet: packets.DetectionPacket,
        target: Ellipse | None,
        painted: list[Ellipse],
        paint_ms: float,
        sensor_ms: float,
        detect_pack_ms: float,
    ) -> None:
        self.runtime.frames.append(
            detection_frame(
                packet, self.true_cam, target, painted, paint_ms, sensor_ms, detect_pack_ms
            )
        )

    def capture(self, k: int, pose: Pose, scene: Sequence[Trajectory]) -> Frame:
        start = time.perf_counter()
        frame = super().capture(k, pose, scene)
        if frame.dropped:
            return frame
        t_true = frame.t_true_ms
        assert t_true is not None  # SyntheticCamera supplies the instant the picture shows.
        north, east, down = (float(value) for value in pose.pos_ned)
        picture_pose = PicturePose((north, east, down), (pose.roll, pose.pitch, pose.yaw))
        r_ned_b = picture_rotation(picture_pose)
        target, painted, show = self._scene_objects(k, picture_pose, r_ned_b, scene, t_true)
        if self.picture_client is not None:
            image = self.picture_client.frame(k, t_true, picture_pose, show)
        else:
            assert self._painter is not None
            image = self._painter.paint(self.true_cam, r_ned_b, painted)
        painted_at = time.perf_counter()
        if self.sensor is not None:
            image, _ = self.sensor.apply(image, seed=self.seed, frame=k)
        sensed_at = time.perf_counter()
        packet = self.runtime.detect(image, frame.packet.t_cap, frame.packet.frame_seq)
        packed_at = time.perf_counter()
        if packet is None:
            # Percepd skips frames on detector errors. Keep that gap on the wire.
            return replace(frame, dropped=True, packet=replace(frame.packet, boxes=()))
        self._record(
            packet,
            target,
            painted,
            (painted_at - start) * 1000,
            (sensed_at - painted_at) * 1000 if self.sensor is not None else 0.0,
            (packed_at - sensed_at) * 1000,
        )
        return replace(frame, packet=packet)
