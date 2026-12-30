"""The vehicle, the balloon and the camera in one stepped world ([X11]).

One :meth:`World.step` is one physics step for everything:

1. The balloon gets its load for this step (``balloon.BalloonModel``), with
   the wind of the vehicle's last step, so both feel the same air.
2. The vehicle's force model and the engine step (``bridge.Simulator``). With
   PhysX the balloon moves in that same engine step.
3. Each 15th step is a camera frame (80 per second at 1200 steps per
   second). A frame holds the truth: where the balloon's centre and its box
   lie in the real lens's picture (the calibrated lens and its distortion,
   SIM-D19), and its distance. If a renderer is attached, it also holds the
   picture after the sensor step (``sensor.SensorModel``).

The engine is behind two small interfaces, so the same world runs with no GPU
(``rigid_body.ReferencePlant`` and :class:`ReferenceBalloonBody`) and with
PhysX (``isaac_plant``). Without a renderer a frame has no picture; all else
is the same.

The truth box follows the rule of ``harness.camera_sim``: the pinhole image
of a flat object of the balloon's size at the balloon's depth, then the
lens's distortion (V-D11).

``percepd_feed`` checks the pictures through a detector. The time-stamp
errors of SIM-F26 are still in ``harness.camera_sim`` for synthetic boxes.
The camera sits at the centre of mass unless
``camera_pos_b`` says otherwise; its place on the tower is not recorded.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from skyweave2.drone.camera import DIST_CAL_20261221, CameraModel
from skyweave2.drone.fullsim.balloon import BalloonModel, ReferenceBalloon
from skyweave2.drone.fullsim.bridge import Sample, Simulator
from skyweave2.drone.fullsim.frames import quat_to_rot
from skyweave2.drone.fullsim.sensor import SensorModel, frame_every_steps

SIM_LENS = "cal_20261221"
DEFAULT_MOUNT = "cone_up"


def sim_camera(mount: str = DEFAULT_MOUNT) -> CameraModel:
    """The simulator's camera: the measured lens with its distortion (SIM-D19)."""
    return CameraModel.named(mount, SIM_LENS, DIST_CAL_20261221)


class BalloonBody(Protocol):
    """A balloon in some engine."""

    model: BalloonModel

    def reset(self) -> None: ...

    def advance(self, wind_ned: np.ndarray, dt: float) -> None:
        """Called before the engine's step: give the balloon this step's load (an engine
        of its own also integrates here)."""
        ...

    def position_ned(self) -> np.ndarray:
        """After the engine's step: the centre, NED from the vehicle's start point."""
        ...


class ReferenceBalloonBody:
    """The balloon with no engine (``balloon.ReferenceBalloon``)."""

    def __init__(
        self,
        model: BalloonModel,
        *,
        pos_ned: tuple[float, float, float],
        air_density: float = 1.225,
    ) -> None:
        self.model = model
        self._body = ReferenceBalloon(model, pos_ned=pos_ned, air_density=air_density)

    def reset(self) -> None:
        self._body.reset()

    def advance(self, wind_ned: np.ndarray, dt: float) -> None:
        self._body.step(wind_ned, dt)

    def position_ned(self) -> np.ndarray:
        return self._body.pos_ned.copy()


@dataclass(frozen=True)
class TruthBox:
    """The balloon in one frame, through the real lens, with no detector error."""

    centre_px: tuple[float, float]  # raw (distorted) pixel
    size_px: tuple[float, float]  # raw width and height
    depth_m: float  # along the optical axis
    range_m: float  # straight-line distance
    in_view: bool  # the centre is inside the picture


@dataclass(frozen=True)
class FrameRecord:
    index: int  # frame number, from 0
    step: int  # physics step count at the frame
    t_s: float  # simulator time
    truth: TruthBox | None  # None: behind the camera, or past the lens model
    image: np.ndarray | None = None  # RGB (height, width, 3) uint8, after the sensor step
    gain: float | None = None
    raw_mean: float | None = None  # mean level of the render before the sensor step


def red_pixels(image: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Row and column indices of the red pixels in an RGB picture."""
    rgb = np.asarray(image)[..., :3].astype(np.int32)
    red, green, blue = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    return np.nonzero((red > 60) & (red > 2 * green) & (red > 2 * blue))


def red_centre(image: np.ndarray) -> tuple[float, float, int] | None:
    """Centre ``(u, v)`` and pixel count of the picture's red pixels, or None below four.

    The simulator's balloon is the only red thing in its scenes, so this finds it with
    no detector. A run compares it with :func:`truth_box`: the two come from separate
    paths (the renderer's camera, and the lens model), so a difference is an error in
    the camera's set-up or a late picture. A pixel index is the pixel's centre ([C2]).
    """
    rows, cols = red_pixels(image)
    if rows.size < 4:
        return None
    return float(cols.mean()), float(rows.mean()), int(rows.size)


def truth_box(
    camera: CameraModel,
    camera_ned: np.ndarray,
    r_nb: np.ndarray,
    target_ned: np.ndarray,
    diameter_m: float,
) -> TruthBox | None:
    """Where a ball at ``target_ned`` lies in the picture of a camera at ``camera_ned``
    on a body with attitude ``r_nb`` (body FRD to NED)."""
    rel = np.asarray(target_ned, dtype=float) - np.asarray(camera_ned, dtype=float)
    p_cam = camera.rotation().T @ (r_nb.T @ rel)
    depth = float(p_cam[2])
    if not depth > 0.0:
        return None
    u, v = camera.project_cam(p_cam)
    size = camera.f_px * diameter_m / depth
    u, v, w, h = camera.distort_box(u, v, size, size)
    if not all(math.isfinite(x) for x in (u, v, w, h)):
        return None
    inside = -0.5 <= u <= camera.width - 0.5 and -0.5 <= v <= camera.height - 0.5
    return TruthBox((u, v), (w, h), depth, float(np.linalg.norm(rel)), inside)


class World:
    """One vehicle, at most one balloon, one camera. No I/O.

    A renderer can capture the scene through ``render`` or paint the truth box
    through ``render_truth``. Both supply RGB pixels for the same sensor step.
    """

    def __init__(
        self,
        sim: Simulator,
        *,
        balloon: BalloonBody | None = None,
        camera: CameraModel | None = None,
        camera_pos_b: Sequence[float] = (0.0, 0.0, 0.0),
        render: Callable[[], np.ndarray] | None = None,
        render_truth: Callable[[TruthBox | None], np.ndarray] | None = None,
        sensor: SensorModel | None = None,
        seed: int = 0,
    ) -> None:
        self.sim = sim
        self.balloon = balloon
        self.camera = camera or sim_camera()
        self.camera_pos_b = np.asarray(camera_pos_b, dtype=float)
        self.render = render
        self.render_truth = render_truth
        self.sensor = sensor or SensorModel()
        self.seed = int(seed)
        self.frame_every = frame_every_steps(sim.physics_hz)
        self.reset()

    def reset(self) -> None:
        self.sim.reset()
        if self.balloon is not None:
            self.balloon.reset()
        self._wind = np.zeros(3)
        self.frames = 0

    def step(self, pwm: Sequence[int]) -> tuple[Sample, FrameRecord | None]:
        if self.balloon is not None:
            self.balloon.advance(self._wind, self.sim.dt)
        sample = self.sim.step(pwm)
        self._wind = sample.wind_ned
        if self.sim.steps % self.frame_every:
            return sample, None
        return sample, self._frame(sample)

    def _frame(self, sample: Sample) -> FrameRecord:
        index = self.frames
        self.frames += 1
        truth = None
        if self.balloon is not None:
            r_nb = quat_to_rot(sample.state.quat)
            camera_ned = sample.state.pos_ned + r_nb @ self.camera_pos_b
            truth = truth_box(
                self.camera,
                camera_ned,
                r_nb,
                self.balloon.position_ned(),
                self.balloon.model.diameter_m,
            )
        if self.render_truth is not None:
            picture = self.render_truth(truth)
        elif self.render is not None:
            picture = self.render()
        else:
            return FrameRecord(index, self.sim.steps, sample.t, truth)
        rgb = np.asarray(picture)[..., :3]  # a renderer may add an alpha channel
        image, gain = self.sensor.apply(rgb, seed=self.seed, frame=index)
        return FrameRecord(index, self.sim.steps, sample.t, truth, image, gain, float(rgb.mean()))
