"""Simulator pictures through percepd to [P1], checked against [X11] truth."""

from __future__ import annotations

import math
import threading
from collections.abc import Iterable, Iterator, Sequence
from dataclasses import dataclass, replace
from statistics import median
from typing import TypedDict

import numpy as np

from skyweave2.drone.camera import CameraModel
from skyweave2.drone.fullsim.picture_painter import BALLOON_RGB as BALLOON_RGB
from skyweave2.drone.fullsim.world import FrameRecord, TruthBox, World, red_pixels
from skyweave2.drone.packets import FLIGHT_GRID_HEIGHT, FLIGHT_GRID_WIDTH, Box, DetectionPacket
from skyweave2.drone.percepd.detect import Backend, Detection
from skyweave2.drone.percepd.pipeline import Percepd, PipelineConfig
from skyweave2.drone.percepd.sources import EndOfSource, Frame, SourceError

# Provisional limits, as in the Isaac smoke check.
MIN_FOUND = 0.95
MAX_MEDIAN_PX = 3.0
MAX_WORST_PX = 10.0


def _capture_ms(frame: FrameRecord) -> int:
    # Recover exact millisecond boundaries that float multiplication rounded down.
    return math.floor(math.nextafter(frame.t_s * 1000, math.inf))


class FrameRecordSource:
    """A stream of rendered simulator frames on the simulator's clock."""

    def __init__(self, frames: Iterable[FrameRecord]) -> None:
        self._frames = iter(frames)
        self._t_cap = 0

    def open(self) -> None:
        """The stream is already open. Reopening continues from the last read."""

    def close(self) -> None:
        """The caller owns the stream."""

    def clock(self) -> int:
        return self._t_cap

    def read(self) -> Frame:
        record = next(self._frames, None)
        if record is None:
            raise EndOfSource
        self._t_cap = _capture_ms(record)
        if record.image is None:
            raise SourceError(f"simulator frame {record.index} has no picture")
        return Frame(image=np.ascontiguousarray(record.image[..., ::-1]), t_cap=self._t_cap)


class PacketListSender:
    """Keep the actual [P1] packets for the report and replay."""

    def __init__(self) -> None:
        self.packets: list[DetectionPacket] = []

    def send(self, packet: DetectionPacket) -> bool:
        self.packets.append(packet)
        return True


class RedBalloonBackend:
    """Provisional stand-in for the simulator's red balloon.

    The flight detector is separate and its licence is undecided.
    """

    def detect(self, frame: np.ndarray) -> list[Detection]:
        rows, cols = red_pixels(frame[..., ::-1])
        if rows.size < 4:
            return []
        # Detector edges count from the corner of the first pixel ([C2]).
        return [
            Detection(
                x1=float(cols.min()),
                y1=float(rows.min()),
                x2=float(cols.max() + 1),
                y2=float(rows.max() + 1),
                conf=1.0,
                class_id=0,
            )
        ]


class RedBlobBackend:
    """Provisional stand-in for red objects, separate from the flight detector."""

    def detect(self, frame: np.ndarray) -> list[Detection]:
        rows, cols = red_pixels(frame[..., ::-1])
        if rows.size < 4:
            return []

        # Label horizontal runs instead of walking individual pixels. Runs on adjacent
        # rows join when their spans touch, including at a diagonal (8-connectivity).
        splits = np.flatnonzero((rows[1:] != rows[:-1]) | (cols[1:] != cols[:-1] + 1)) + 1
        starts = np.r_[0, splits]
        ends = np.r_[splits - 1, rows.size - 1]
        runs = list(
            zip(rows[starts].tolist(), cols[starts].tolist(), cols[ends].tolist(), strict=True)
        )
        parents = list(range(len(runs)))

        def root(i: int) -> int:
            while parents[i] != i:
                parents[i] = parents[parents[i]]
                i = parents[i]
            return i

        previous = 0
        for i, (y, left, right) in enumerate(runs):
            while previous < i:
                py, _, pright = runs[previous]
                if py >= y - 1 and (py == y or pright >= left - 1):
                    break
                previous += 1
            for j in range(previous, i):
                py, pleft, _ = runs[j]
                if py == y or pleft > right + 1:
                    break
                parents[root(i)] = root(j)

        regions: dict[int, tuple[int, int, int, int, int]] = {}
        for i, (y, left, right) in enumerate(runs):
            label = root(i)
            count = right - left + 1
            if label in regions:
                x1, y1, x2, _, area = regions[label]
                regions[label] = min(x1, left), y1, max(x2, right), y, area + count
            else:
                regions[label] = left, y, right, y, count

        return [
            Detection(
                x1=float(x1),
                y1=float(y1),
                x2=float(x2 + 1),
                y2=float(y2 + 1),
                conf=1.0,
                class_id=0,
            )
            for x1, y1, x2, y2, area in sorted(regions.values(), key=lambda region: -region[4])
            if area >= 4
        ]


def paint_balloon(camera: CameraModel, truth: TruthBox | None) -> np.ndarray:
    """Paint the truth ellipse in RGB on a flat sky (Provisional colours)."""
    image = np.empty((camera.height, camera.width, 3), dtype=np.uint8)
    image[:] = (100, 150, 200)
    if truth is not None:
        u, v = truth.centre_px
        w, h = truth.size_px
        y, x = np.ogrid[: camera.height, : camera.width]
        inside = ((x - u) / (w / 2)) ** 2 + ((y - v) / (h / 2)) ** 2 <= 1
        image[inside] = BALLOON_RGB
    return image


def capture_frames(world: World, steps: int) -> Iterator[FrameRecord]:
    """Step the world with the motors at idle, yielding each camera frame."""
    pwm = [1000] * world.sim.model.n_motors
    for _ in range(steps):
        _, frame = world.step(pwm)
        if frame is not None:
            yield frame


@dataclass(frozen=True)
class BoxError:
    centre_px: float
    width_px: float  # detection minus truth
    height_px: float


@dataclass(frozen=True)
class FrameRow:
    index: int
    t_cap: int
    truth: TruthBox | None
    fully_in_view: bool
    boxes: tuple[Box, ...] | None = None  # None means no packet arrived
    error: BoxError | None = None


class Summary(TypedDict):
    frames: int
    frames_without_packet: int
    frames_fully_in_view: int
    frames_with_balloon_found: int
    centre_error_px_median: float | None
    centre_error_px_max: float | None


def _fully_in_view(truth: TruthBox, width: int, height: int) -> bool:
    u, v = truth.centre_px
    w, h = truth.size_px
    return (
        -0.5 <= u - w / 2 <= u + w / 2 <= width - 0.5
        and -0.5 <= v - h / 2 <= v + h / 2 <= height - 0.5
    )


def _best_error(
    truth: TruthBox | None, boxes: tuple[Box, ...], width: int, height: int
) -> BoxError | None:
    if truth is None or not boxes:
        return None
    u, v = truth.centre_px
    w, h = truth.size_px
    sx, sy = width / FLIGHT_GRID_WIDTH, height / FLIGHT_GRID_HEIGHT
    errors = []
    for box in boxes:
        # Undo the [C2] scale about the image corner for smaller bench pictures.
        dx = (box.x + box.w / 2 + 0.5) * sx - 0.5 - u
        dy = (box.y + box.h / 2 + 0.5) * sy - 0.5 - v
        errors.append(BoxError(math.hypot(dx, dy), box.w * sx - w, box.h * sy - h))
    return min(errors, key=lambda error: error.centre_px)


def run_frames(
    frames: Iterable[FrameRecord], backend: Backend
) -> tuple[list[FrameRow], list[DetectionPacket]]:
    """Process every picture in order and compare the nearest box with truth.

    Keep only metadata as the pictures pass through. A frame with no packet
    still gets a row, distinct from a packet reporting no detections.
    """
    rows: list[FrameRow] = []
    captures: list[tuple[int, int, int]] = []

    def pictures() -> Iterator[FrameRecord]:
        for frame in frames:
            truth = frame.truth
            h, w = (0, 0) if frame.image is None else frame.image.shape[:2]
            rows.append(
                FrameRow(
                    frame.index,
                    _capture_ms(frame),
                    truth,
                    frame.image is not None and truth is not None and _fully_in_view(truth, w, h),
                )
            )
            if frame.image is not None:
                captures.append((len(rows) - 1, w, h))
                yield frame

    source = FrameRecordSource(pictures())
    sender = PacketListSender()
    pipeline = Percepd(
        source,
        backend,
        sender,
        source.clock,
        PipelineConfig(every_frame=True, stats_interval_ms=0, backoff_min_s=0, backoff_max_s=0),
        timer=lambda: source.clock() / 1000,
    )
    pipeline.run(threading.Event())
    for packet in sender.packets:
        i, w, h = captures[packet.frame_seq]
        row = rows[i]
        rows[i] = replace(row, boxes=packet.boxes, error=_best_error(row.truth, packet.boxes, w, h))
    return rows, sender.packets


def summarize(rows: Sequence[FrameRow]) -> Summary:
    in_view = [row for row in rows if row.fully_in_view]
    errors = [row.error.centre_px for row in in_view if row.error is not None]
    return {
        "frames": len(rows),
        "frames_without_packet": sum(row.boxes is None for row in rows),
        "frames_fully_in_view": len(in_view),
        "frames_with_balloon_found": len(errors),
        "centre_error_px_median": median(errors) if errors else None,
        "centre_error_px_max": max(errors, default=None),
    }


def judge(rows: Sequence[FrameRow]) -> list[str]:
    """Check coverage and centre error on wholly visible truth boxes (Provisional)."""
    summary = summarize(rows)
    problems = []
    if missing := summary["frames_without_packet"]:
        problems.append(f"{missing} frames have no detection packet")
    visible = summary["frames_fully_in_view"]
    found = summary["frames_with_balloon_found"]
    if not visible:
        problems.append("the balloon is wholly in view in no frame")
    elif found < MIN_FOUND * visible:
        problems.append(f"the balloon was found in {found} of {visible} wholly visible frames")

    middle = summary["centre_error_px_median"]
    worst = summary["centre_error_px_max"]
    if middle is not None and middle > MAX_MEDIAN_PX:
        problems.append(f"box centre error: median {middle:.2f} px, limit {MAX_MEDIAN_PX:g}")
    if worst is not None and worst > MAX_WORST_PX:
        problems.append(f"box centre error: worst frame {worst:.2f} px, limit {MAX_WORST_PX:g}")
    return problems
