"""Provisional painted pictures through the real percepd pipeline ([X14])."""

from __future__ import annotations

import math
import time
from collections.abc import Sequence
from dataclasses import dataclass, replace
from statistics import mean, median
from typing import Any, cast

import numpy as np

from skyweave2.drone import packets
from skyweave2.drone.camera import CameraModel, r_ned_body
from skyweave2.drone.fullsim.percepd_feed import BALLOON_RGB
from skyweave2.drone.fullsim.sensor import SensorModel
from skyweave2.drone.harness.camera_sim import CameraSimConfig, Frame, Pose, SyntheticCamera
from skyweave2.drone.harness.targets import Trajectory
from skyweave2.drone.percepd.detect import Backend
from skyweave2.drone.percepd.pipeline import Percepd, PipelineConfig
from skyweave2.drone.percepd.sources import EndOfSource
from skyweave2.drone.percepd.sources import Frame as SourceFrame

SKY_RGB = (100, 150, 200)
GROUND_RGB = (90, 110, 70)
_BACKGROUND_RGB = np.array((SKY_RGB, GROUND_RGB), dtype=np.uint8)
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


@dataclass(frozen=True)
class _Ellipse:
    u: float
    v: float
    w: float
    h: float

    def wholly_in_view(self, width: int, height: int) -> bool:
        return (
            -0.5 <= self.u - self.w / 2 <= self.u + self.w / 2 <= width - 0.5
            and -0.5 <= self.v - self.h / 2 <= self.v + self.h / 2 <= height - 0.5
        )

    def contains(self, u: float, v: float) -> bool:
        return math.hypot((u - self.u) / (self.w / 2), (v - self.v) / (self.h / 2)) <= 1

    def paint(self, image: np.ndarray) -> None:
        height, width = image.shape[:2]
        x0 = max(0, math.ceil(self.u - self.w / 2))
        x1 = min(width, math.floor(self.u + self.w / 2) + 1)
        y0 = max(0, math.ceil(self.v - self.h / 2))
        y1 = min(height, math.floor(self.v + self.h / 2) + 1)
        if x0 >= x1 or y0 >= y1:
            return
        y, x = np.ogrid[y0:y1, x0:x1]
        inside = ((x - self.u) / (self.w / 2)) ** 2 + ((y - self.v) / (self.h / 2)) ** 2 <= 1
        region = image[y0:y1, x0:x1]
        region[inside] = BALLOON_RGB


class PictureCamera(SyntheticCamera):
    """Keep harness timing and truth, replacing its box errors with pixels ([X14]).

    The per-object dropout draws use this camera's own seeded stream. Percepd's
    contiguous grab counter cannot represent harness skips, so the wire sender
    replaces ``frame_seq`` with the harness index before encoding.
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
        self._background = np.empty((self.true_cam.height, self.true_cam.width, 3), dtype=np.uint8)
        self._down: np.ndarray | None = None
        self._horizon_edges: np.ndarray | None = None

    def _paint_background(self, pose: Pose, t_true: int) -> np.ndarray:
        # The Provisional background is a pinhole horizon through the true mount.
        cam = self.true_cam
        down = r_ned_body(pose.attitude(t_true))[2] @ cam.rotation()
        if not np.array_equal(down, self._down):
            across = down[2] + down[0] * (np.arange(cam.width) - cam.cx) / cam.f_px
            down_rows = down[1] * (np.arange(cam.height) - cam.cy) / cam.f_px
            edges = across[[0, -1], None] + down_rows >= 0
            first, last = edges
            mixed = first != last
            if self._horizon_edges is None:
                lo, hi = 0, cam.height
            else:
                # Repaint mixed rows and any row whose solid colour changed.
                changed = np.flatnonzero(mixed | np.any(edges != self._horizon_edges, axis=0))
                if not changed.size:
                    self._down = down
                    return self._background.copy()
                lo, hi = int(changed[0]), int(changed[-1]) + 1
            mixed_rows = np.flatnonzero(mixed)
            image = self._background
            if mixed_rows.size:
                start, end = int(mixed_rows[0]), int(mixed_rows[-1]) + 1
                image[lo:start] = _BACKGROUND_RGB[int(first[lo])]
                image[end:hi] = _BACKGROUND_RGB[int(first[hi - 1])]
                is_ground = across + down_rows[start:end, None] >= 0
                image[start:end] = _BACKGROUND_RGB[is_ground.astype(np.uint8)]
            else:
                image[lo:hi] = _BACKGROUND_RGB[first[lo:hi].astype(np.uint8), None]
            self._horizon_edges = edges
            self._down = down
        return self._background.copy()

    def _scene_ellipses(
        self,
        k: int,
        frame: Frame,
        pose: Pose,
        scene: Sequence[Trajectory],
        t_true: int,
    ) -> tuple[_Ellipse | None, list[_Ellipse]]:
        cam = self.true_cam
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
        for obj, truth, miss in zip(scene, frame.truth.objects, misses, strict=True):
            if truth.center_px is None or truth.depth_m is None:
                continue
            u, v = truth.center_px
            w = cam.f_px * obj.width_m / truth.depth_m
            h = cam.f_px * obj.height_m / truth.depth_m
            if cam.distorted:
                projected = self.project(pose, obj.position(t_true), t_true)
                assert projected is not None  # The harness truth had a projected centre.
                _, _, w, h = cam.distort_box(*projected[0], w, h)
            if not (math.isfinite(w) and math.isfinite(h) and w / 2 > 0 and h / 2 > 0):
                continue
            ellipse = _Ellipse(u, v, w, h)
            if obj.name == self.target:
                target = ellipse
            if not window and not miss:
                visible.append(ellipse)
        if not window:
            visible.extend(_Ellipse(*box.center, box.w, box.h) for box in self._clutter(k))
        return target, visible

    def _record(
        self,
        packet: packets.DetectionPacket,
        target: _Ellipse | None,
        painted: list[_Ellipse],
        paint_ms: float,
        sensor_ms: float,
        detect_pack_ms: float,
    ) -> None:
        width, height = self.true_cam.width, self.true_cam.height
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
        self.runtime.frames.append(
            DetectionFrame(
                in_view,
                found,
                error,
                sum(not any(ellipse.contains(u, v) for ellipse in painted) for u, v in centres),
                paint_ms,
                sensor_ms,
                detect_pack_ms,
            )
        )

    def capture(self, k: int, pose: Pose, scene: Sequence[Trajectory]) -> Frame:
        start = time.perf_counter()
        frame = super().capture(k, pose, scene)
        if frame.dropped:
            return frame
        t_true = frame.t_true_ms
        assert t_true is not None  # SyntheticCamera supplies the instant the picture shows.
        target, painted = self._scene_ellipses(k, frame, pose, scene, t_true)
        image = self._paint_background(pose, t_true)
        for ellipse in painted:
            ellipse.paint(image)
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
