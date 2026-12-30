"""Provisional painted sky, ground and projected ellipses ([X14], [X18])."""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass

import numpy as np

from skyweave2.drone.camera import CameraModel, rot_x, rot_y, rot_z
from skyweave2.drone.fullsim.picture_service import PictureObject, PicturePose

SKY_RGB = (100, 150, 200)
GROUND_RGB = (90, 110, 70)
BALLOON_RGB = (230, 20, 20)
_BACKGROUND_RGB = np.array((SKY_RGB, GROUND_RGB), dtype=np.uint8)


@dataclass(frozen=True)
class Ellipse:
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


def picture_rotation(pose: PicturePose) -> np.ndarray:
    """The capture pose's body-to-NED rotation, as in [C3]."""
    roll, pitch, yaw = pose.attitude_rpy
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def project_ellipse(
    camera: CameraModel,
    r_ned_b: np.ndarray,
    pos_ned: Sequence[float],
    obj: PictureObject,
) -> Ellipse | None:
    rel = np.asarray(obj.pos_ned, dtype=float) - np.asarray(pos_ned, dtype=float)
    p_cam = camera.rotation().T @ (r_ned_b.T @ rel)
    depth = float(p_cam[2])
    if not depth > 0.0:
        return None
    u, v = camera.project_cam(p_cam)
    if not (math.isfinite(u) and math.isfinite(v)):
        return None
    w, h = camera.f_px * obj.width_m / depth, camera.f_px * obj.height_m / depth
    u, v, w, h = camera.distort_box(u, v, w, h)
    if not all(math.isfinite(value) for value in (u, v, w, h)) or min(w, h) / 2 <= 0:
        return None
    return Ellipse(u, v, w, h)


class PaintedPictureMaker:
    """Paint the Provisional horizon and the same ellipses as the local camera."""

    def __init__(self) -> None:
        self._background: np.ndarray | None = None
        self._down: np.ndarray | None = None
        self._horizon_edges: np.ndarray | None = None
        self._lens: tuple[int, int, float, float, float] | None = None

    def make(
        self, camera: CameraModel, pose: PicturePose, objects: Sequence[PictureObject]
    ) -> np.ndarray:
        r_ned_b = picture_rotation(pose)
        ellipses = (
            ellipse
            for obj in objects
            if (ellipse := project_ellipse(camera, r_ned_b, pose.pos_ned, obj)) is not None
        )
        return self.paint(camera, r_ned_b, ellipses)

    def paint(
        self, camera: CameraModel, r_ned_b: np.ndarray, ellipses: Iterable[Ellipse]
    ) -> np.ndarray:
        lens = (camera.width, camera.height, camera.f_px, camera.cx, camera.cy)
        if self._lens != lens:
            self._lens = lens
            self._background = np.empty((camera.height, camera.width, 3), dtype=np.uint8)
            self._down = self._horizon_edges = None
        image = self._paint_background(camera, r_ned_b)
        for ellipse in ellipses:
            ellipse.paint(image)
        return image

    def _paint_background(self, cam: CameraModel, r_ned_b: np.ndarray) -> np.ndarray:
        assert self._background is not None
        # The Provisional background is a pinhole horizon through the true mount.
        down = r_ned_b[2] @ cam.rotation()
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
